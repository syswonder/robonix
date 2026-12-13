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
use robonix_atlas::client::{AtlasClient, channel::ChannelContract};
use std::io::{self, Write};
use tokio_stream::StreamExt;
use uuid::Uuid;

use crate::pb::liaison::SystemLiaisonSubmit;
use crate::pb::pilot::rtdl_node_state::RtdlNodeStateEnum;
use crate::pb::pilot::{CapabilityCall, PilotEvent, Plan, SystemPilot};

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
                let stream = channel
                    .call(task)
                    .await
                    .context("Liaison SubmitTask RPC failed")?;
                print_events(&channel.channel_id, stream, json).await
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
            let stream = channel
                .call(task)
                .await
                .context("Pilot SubmitTask RPC failed")?;
            print_events(&channel.channel_id, stream, json).await
        },
    )
    .await
}

async fn print_events(
    channel_id: &str,
    mut stream: super::chat::EventStream<PilotEvent>,
    json: bool,
) -> Result<()> {
    if !json {
        eprintln!("[ask] submitted task on channel {channel_id}");
    }

    let stdout = io::stdout();
    let mut out = stdout.lock();
    let mut last_was_chunk = false;
    let mut had_failure = false;

    while let Some(event) = stream.next().await {
        let event = event.context("pilot stream error")?;
        had_failure |= event
            .status
            .as_ref()
            .is_some_and(|s| s.state == STATE_FAILED);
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
                    "failure": s.failure.as_ref().map(|f| serde_json::json!({
                        "component": f.component,
                        "category": f.category,
                        "summary": f.summary,
                        "hint": f.hint,
                        "detail": f.detail,
                        "log_path": f.log_path,
                    })),
                })),
            });
            writeln!(out, "{v}")?;
            out.flush()?;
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
                    write!(out, "\n[agent] ")?;
                }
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
                        writeln!(out, "[status FAILED] {}", s.message)?;
                    } else if !s.message.is_empty() {
                        writeln!(out, "[status] {}", s.message)?;
                    }
                    out.flush()?;
                }
            }
            EVT_FINAL_TEXT => {
                // text_chunk events already streamed the full text.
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
