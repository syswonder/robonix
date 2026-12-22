// SPDX-License-Identifier: MulanPSL-2.0
// `rbnx ask` — non-interactive sibling of `rbnx chat`. It discovers Liaison
// through Atlas and submits the same Task, but has no ratatui shell. It prints
// events to stdout and exits when the pilot stream closes.
//
// Use cases:
//   * scripted regression / smoke tests that need pilot in the loop
//     without a human typing into the TUI
//   * CI / agent-driven runs where stdout is the artifact
//   * quick one-shot prompts ("describe what's in front of the robot")
//
// Wire format is identical to chat: same Task message, same session
// semantics, same event stream. So if a prompt works in `rbnx ask`
// it will work in `rbnx chat`, and vice versa.

use anyhow::{Context, Result};
use robonix_atlas::client::{
    AtlasClient,
    channel::{Channel, ChannelContract},
};
use std::io::{self, Write};
use tokio_stream::StreamExt;
use uuid::Uuid;

use crate::pb::liaison::SystemLiaisonSubmit;
use crate::pb::pilot::rtdl_node_state::RtdlNodeStateEnum;
use crate::pb::pilot::{CapabilityCall, PilotEvent, Plan, SystemPilot, Task};

// PilotEvent.event_kind discriminants — must mirror service.rs / .msg.
const EVT_TEXT_CHUNK: u32 = 0;
const EVT_PLAN: u32 = 1;
const EVT_BATCH_RESULT: u32 = 2;
const EVT_STATUS: u32 = 3;
const EVT_FINAL_TEXT: u32 = 4;

const STATE_FAILED: u32 = 2;
const CONSUMER_ID: &str = "rbnx-cli/ask";

pub async fn execute(
    server: &str,
    prompt: &str,
    json: bool,
    session: Option<String>,
) -> Result<()> {
    let atlas_endpoint = super::canonical_endpoint(server);
    let login = super::auth::resolve(&atlas_endpoint, false).await?;
    let mut atlas = AtlasClient::connect(&atlas_endpoint)
        .await
        .with_context(|| format!("connect to atlas at '{server}'"))?;
    let session_id = session.unwrap_or_else(|| Uuid::new_v4().to_string());
    let task =
        super::chat::build_text_task(&session_id, &login.user_id, &login.session_token, prompt);
    let liaison =
        super::chat::liaison_provider(&mut atlas, !login.session_token.is_empty()).await?;
    if let Some(provider) = liaison {
        return super::with_channel::<SystemLiaisonSubmit, _, _>(
            &atlas,
            CONSUMER_ID,
            &provider,
            |channel| async move {
                run_on_channel(
                    channel,
                    task,
                    json,
                    &session_id,
                    &login.user_id,
                    &login.session_token,
                )
                .await
            },
        )
        .await;
    }
    anyhow::ensure!(
        login.session_token.is_empty(),
        "authenticated tasks require Liaison"
    );
    let providers = atlas
        .flatten_capabilities(SystemPilot::ID, "", SystemPilot::TRANSPORT)
        .await
        .context("locate Pilot via Atlas")?;
    let provider = providers.first().context("Pilot is unavailable")?;
    if providers.len() > 1 {
        robonix_scribe::warn!("multiple Pilot providers; using '{}'", provider.provider_id);
    }
    super::with_channel::<SystemPilot, _, _>(
        &atlas,
        CONSUMER_ID,
        &provider.provider_id,
        |channel| async move {
            run_on_channel(
                channel,
                task,
                json,
                &session_id,
                &login.user_id,
                &login.session_token,
            )
            .await
        },
    )
    .await
}

async fn run_on_channel<C>(
    channel: Channel<C>,
    task: Task,
    json: bool,
    session_id: &str,
    user_id: &str,
    session_token: &str,
) -> Result<()>
where
    C: ChannelContract<Input = Task, Output = super::chat::EventStream<PilotEvent>>,
{
    let mut stream = channel.call(task).await.context("SubmitTask RPC failed")?;
    if !json {
        eprintln!("[ask] submitted task on channel {}", channel.channel_id);
    }
    let mut notice_ids = Vec::new();
    let result = write_events(&mut stream, &mut io::stdout().lock(), json, &mut notice_ids).await;
    drop(stream);
    if !notice_ids.is_empty() {
        let task = super::chat::build_control_task(
            session_id,
            user_id,
            session_token,
            &serde_json::json!({"correction_notice_ack": notice_ids}).to_string(),
        );
        let ack = async {
            let mut stream = channel.call(task).await?;
            while let Some(event) = stream.next().await {
                event?;
            }
            Ok::<_, anyhow::Error>(())
        };
        match tokio::time::timeout(std::time::Duration::from_secs(5), ack).await {
            Ok(Ok(())) => {}
            Ok(Err(error)) => eprintln!("[ask] could not acknowledge correction notices: {error}"),
            Err(_) => eprintln!("[ask] correction notice acknowledgement timed out"),
        }
    }
    result
}

async fn write_events(
    stream: &mut (impl tokio_stream::Stream<Item = Result<PilotEvent>> + Unpin),
    out: &mut impl Write,
    json: bool,
    notice_ids: &mut Vec<String>,
) -> Result<()> {
    let mut last_was_chunk = false;
    let mut last_streamed_text = String::new();
    let mut had_failure = false;

    while let Some(event) = stream.next().await {
        let event = event.context("pilot stream error")?;
        if json {
            // One JSON object per event, line-delimited. Lets callers
            // pipe through `jq` without grappling with the TUI shape.
            let v = serde_json::json!({
                "event_kind": event.event_kind,
                "session_id": event.session_id,
                "text_chunk": event.text_chunk,
                "final_text": event.final_text,
                "plan": event.plan.as_ref().map(|p| serde_json::json!({
                    "round": p.round,
                    "root_index": p.root_index,
                    "calls": plan_calls(p).into_iter().map(|c| serde_json::json!({
                        "call_id": c.call_id,
                        "provider_id": c.provider_id,
                        "contract_id": c.contract_id,
                        "args_json": c.args_json,
                    })).collect::<Vec<_>>(),
                })),
                "batch_result": event.batch_result.as_ref().map(|b| serde_json::json!({
                    "round": b.round,
                    "any_failed": b.any_failed,
                    // One full per-node record (leaf and non-leaf); leaf nodes
                    // carry the capability call result, operator nodes the detail.
                    "results": b.results.iter().map(|r| serde_json::json!({
                        "node_index": r.node_index,
                        "node_kind": r.node_kind,
                        "state": r.state,
                        "op_id": r.op_id,
                        "description": r.description,
                        "operator_detail": r.operator_detail,
                        "leaf_result": r.leaf_result.as_ref().map(|lr| serde_json::json!({
                            "call_id": lr.call_id,
                            "contract_id": lr.contract_id,
                            "success": lr.success,
                            "output": lr.output,
                            "error": lr.error,
                        })),
                    })).collect::<Vec<_>>(),
                })),
                "status": event.status.as_ref().map(|s| serde_json::json!({
                    "state": s.state,
                    "message": s.message,
                })),
            });
            writeln!(out, "{v}")?;
            out.flush()?;
            if event.event_kind == EVT_FINAL_TEXT {
                notice_ids.extend(event.correction_notice_ids);
            }
            continue;
        }

        // Plain-text mode: stream agent text inline; surface tool
        // calls + results on their own lines so a human reading the
        // log can follow the loop without parsing JSON.
        match event.event_kind {
            EVT_TEXT_CHUNK => {
                let chunk = event.text_chunk;
                if chunk.is_empty() {
                    continue;
                }
                if !last_was_chunk {
                    last_streamed_text.clear();
                    write!(out, "\n[agent] ")?;
                }
                last_streamed_text.push_str(&chunk);
                write!(out, "{chunk}")?;
                out.flush()?;
                last_was_chunk = true;
            }
            EVT_PLAN => {
                if let Some(plan) = event.plan {
                    if last_was_chunk {
                        writeln!(out)?;
                        last_was_chunk = false;
                    }
                    let leaves: Vec<String> = plan_calls(&plan)
                        .into_iter()
                        .map(|c| {
                            c.contract_id
                                .rsplit_once('/')
                                .map(|(_, l)| l.to_string())
                                .unwrap_or_else(|| c.contract_id.clone())
                        })
                        .collect();
                    writeln!(out, "[plan r{}] {}", plan.round, leaves.join(", "))?;
                    out.flush()?;
                }
            }
            EVT_BATCH_RESULT => {
                if let Some(batch) = event.batch_result {
                    if last_was_chunk {
                        writeln!(out)?;
                        last_was_chunk = false;
                    }
                    for r in &batch.results {
                        let success = r.state == RtdlNodeStateEnum::Succeeded as u32;
                        // Leaf nodes carry a capability call result; non-leaf
                        // (sequence/parallel) nodes carry an operator detail.
                        let (label, body) = match r.leaf_result.as_ref() {
                            Some(lr) => (
                                lr.contract_id
                                    .rsplit_once('/')
                                    .map(|(_, l)| l.to_string())
                                    .unwrap_or_else(|| lr.contract_id.clone()),
                                if lr.success {
                                    lr.output.clone()
                                } else {
                                    lr.error.clone()
                                },
                            ),
                            None if !r.description.is_empty() => {
                                (r.description.clone(), r.operator_detail.clone())
                            }
                            None => (format!("node{}", r.node_index), r.operator_detail.clone()),
                        };
                        let summary = compact_one_line(&body, 200);
                        let mark = if success { "✓" } else { "✗" };
                        writeln!(out, "  [{mark} {label}] {summary}")?;
                    }
                    out.flush()?;
                }
            }
            EVT_STATUS => {
                if let Some(s) = event.status {
                    if last_was_chunk {
                        writeln!(out)?;
                        last_was_chunk = false;
                    }
                    if s.state == STATE_FAILED {
                        had_failure = true;
                        writeln!(out, "[status FAILED] {}", s.message)?;
                    } else if !s.message.is_empty() {
                        writeln!(out, "[status] {}", s.message)?;
                    }
                    out.flush()?;
                }
            }
            EVT_FINAL_TEXT => {
                let previous = last_streamed_text.trim_end();
                let text = event.final_text.trim_end();
                let remaining = if text == previous {
                    ""
                } else if !previous.is_empty()
                    && let Some(suffix) = text.strip_prefix(previous)
                    && suffix.starts_with("\n\n")
                {
                    suffix
                } else {
                    text
                };
                if last_was_chunk {
                    writeln!(out)?;
                    last_was_chunk = false;
                }
                if !remaining.is_empty() {
                    writeln!(out, "[agent] {}", remaining.trim_start_matches('\n'))?;
                }
                out.flush()?;
                notice_ids.extend(event.correction_notice_ids);
                last_streamed_text.clear();
            }
            _ => {}
        }
    }

    if last_was_chunk {
        writeln!(out)?;
    }
    if had_failure {
        anyhow::bail!("pilot reported FAILED status");
    }
    Ok(())
}

fn compact_one_line(s: &str, n: usize) -> String {
    let flat: String = s
        .chars()
        .map(|c| if c == '\n' || c == '\r' { ' ' } else { c })
        .collect();
    if flat.chars().count() > n {
        let mut out: String = flat.chars().take(n).collect();
        out.push('…');
        out
    } else {
        flat
    }
}

fn plan_calls(plan: &Plan) -> Vec<&CapabilityCall> {
    plan.nodes
        .iter()
        .filter_map(|node| node.call.as_ref())
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn ask_displays_candidate_notices_without_repeating_narration() {
        const NOTICE: &str = "Correction candidate living_room: /rules/living_room.yaml";
        for (chunks, answer, notice, expected) in [
            (&[][..], "Final answer", true, vec!["Final answer", NOTICE]),
            (
                &["Reading ", "the notes."][..],
                "Reading the notes.",
                true,
                vec!["Reading the notes.", NOTICE],
            ),
            (
                &["Reading the notes."][..],
                "Final answer",
                true,
                vec!["Reading the notes.", "Final answer", NOTICE],
            ),
            (
                &["Reading the notes."][..],
                "Reading the notes.",
                false,
                vec!["Reading the notes."],
            ),
        ] {
            let mut events: Vec<_> = chunks
                .iter()
                .map(|chunk| {
                    Ok(PilotEvent {
                        event_kind: EVT_TEXT_CHUNK,
                        text_chunk: (*chunk).into(),
                        ..Default::default()
                    })
                })
                .collect();
            if !chunks.is_empty() {
                events.push(Ok(PilotEvent {
                    event_kind: EVT_PLAN,
                    plan: Some(Plan::default()),
                    ..Default::default()
                }));
            }
            events.push(Ok(PilotEvent {
                event_kind: EVT_FINAL_TEXT,
                final_text: if notice {
                    format!("{answer}\n\n{NOTICE}")
                } else {
                    answer.into()
                },
                ..Default::default()
            }));
            let mut output = Vec::new();
            write_events(
                &mut tokio_stream::iter(events),
                &mut output,
                false,
                &mut Vec::new(),
            )
            .await
            .unwrap();
            let output = String::from_utf8(output).unwrap();
            let lines: Vec<_> = output
                .lines()
                .filter(|line| !line.is_empty() && !line.starts_with("[plan "))
                .map(|line| line.strip_prefix("[agent] ").unwrap_or(line))
                .collect();
            assert_eq!(lines, expected);
        }
    }
}
