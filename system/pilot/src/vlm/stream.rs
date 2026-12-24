// SPDX-License-Identifier: MulanPSL-2.0
//! Shared SSE transport, retry budget, event parsing and usage helpers.

use super::*;
use anyhow::{Context, Result, bail};
use futures_util::stream::StreamExt;
use robonix_llm_metrics::{Call, Status, Usage};
use serde_json::Value;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

pub(super) const MAX_CONNECTION_RETRIES: usize = 3;

/// Counts retries across opening the request and reading its response.
pub(crate) struct ConnectionRetries<'a> {
    /// Retries already scheduled for the current planning step.
    pub used: usize,
    /// Send only safe, client-facing messages to the active session.
    pub report: &'a (dyn Fn(String) + Sync),
}

impl ConnectionRetries<'_> {
    pub(crate) async fn wait(&mut self, reason: &str, delay: Option<Duration>) -> bool {
        if self.used >= MAX_CONNECTION_RETRIES {
            return false;
        }
        let delay = delay.unwrap_or_else(|| backoff(self.used));
        self.used += 1;
        let message = format!(
            "{reason}. Retry {}/{MAX_CONNECTION_RETRIES} in {}s.",
            self.used,
            delay.as_secs()
        );
        robonix_scribe::warn!("[pilot/vlm] {message}");
        (self.report)(message);
        tokio::time::sleep(delay).await;
        true
    }
}

fn backoff(retry_index: usize) -> Duration {
    Duration::from_secs(1 << retry_index)
}

pub(super) fn open_retry_delay(
    status: reqwest::StatusCode,
    retry_after: Option<&str>,
    retry_index: usize,
) -> Option<Duration> {
    if retry_index >= MAX_CONNECTION_RETRIES
        || !(status == reqwest::StatusCode::TOO_MANY_REQUESTS || status.is_server_error())
    {
        return None;
    }
    let server_seconds = retry_after
        .and_then(|value| value.trim().parse::<u64>().ok())
        .map(|seconds| seconds.clamp(1, 10));
    Some(server_seconds.map_or_else(|| backoff(retry_index), Duration::from_secs))
}

/// Which structured-output field an adapter may drop when a provider rejects it.
#[derive(Clone, Copy)]
pub(super) enum SchemaFallback {
    /// No structured-output field to drop.
    None,
    /// Responses: `text.format`.
    ResponsesText,
    /// Gemini: `generationConfig.responseMimeType` / `responseSchema`.
    GeminiSchema,
}

/// Remove a rejected structured-output field; returns what remains in force.
pub(super) fn downgrade_schema(body: &mut Value, fallback: SchemaFallback) -> Option<&'static str> {
    match fallback {
        SchemaFallback::None => None,
        SchemaFallback::ResponsesText => body.as_object_mut()?.remove("text").map(|_| "none"),
        SchemaFallback::GeminiSchema => {
            let generation = body.get_mut("generationConfig")?.as_object_mut()?;
            let removed_schema = generation.remove("responseSchema").is_some();
            let removed_mime = generation.remove("responseMimeType").is_some();
            (removed_schema || removed_mime).then_some("none")
        }
    }
}

/// Events one SSE line produced in a protocol-neutral form.
#[derive(Default)]
pub(super) struct ParseStep {
    /// Items to forward to the planner.
    pub(super) items: Vec<VlmStreamItem>,
    /// The protocol marked the response complete.
    pub(super) done: bool,
}

/// Trailing events after the transport ends.
pub(super) struct ParseFinish {
    /// Items to forward before `Finish`, normally accumulated tool calls.
    pub(super) items: Vec<VlmStreamItem>,
    /// The protocol saw its completion event, not just an EOF.
    pub(super) complete: bool,
}

/// Decode one protocol's SSE stream into planner items.
pub(super) trait EventParser: Send {
    /// Parse one complete SSE line; `call` records provider usage.
    fn push_line(&mut self, line: &str, call: &mut Call) -> Result<ParseStep>;
    /// Emit trailing items after the transport ends.
    fn finish(&mut self) -> ParseFinish;
}

/// Extract the `data:` payload from an SSE line, ignoring comments and fields.
pub(super) fn sse_data(line: &str) -> Option<&str> {
    let line = line.trim();
    if line.is_empty() || line.starts_with(':') || line.starts_with("event:") {
        return None;
    }
    line.strip_prefix("data:").map(str::trim)
}

/// Read `response` and feed each SSE line to `parser`, forwarding items until
/// the planner drops the stream.
pub(super) fn pump_sse(
    response: reqwest::Response,
    http_status: u16,
    mut call: Call,
    mut parser: Box<dyn EventParser>,
    timed_out: Arc<AtomicBool>,
) -> VlmStream {
    let (tx, rx) = tokio::sync::mpsc::channel::<Result<VlmStreamItem>>(64);
    let stream_timed_out = Arc::clone(&timed_out);
    tokio::spawn(async move {
        let mut upstream = response.bytes_stream();
        let mut buf: Vec<u8> = Vec::new();
        let mut done = false;
        let abandoned = {
            let timed_out = Arc::clone(&timed_out);
            move || {
                if timed_out.load(Ordering::Acquire) {
                    Status::Timeout
                } else {
                    Status::Cancelled
                }
            }
        };
        while !done {
            let chunk = tokio::select! {
                () = tx.closed() => {
                    call.finish(abandoned(), Some(http_status));
                    return;
                }
                chunk = upstream.next() => chunk,
            };
            let Some(chunk) = chunk else {
                break;
            };
            match chunk {
                Ok(bytes) => {
                    buf.extend_from_slice(&bytes);
                    while let Some(pos) = buf.iter().position(|byte| *byte == b'\n') {
                        let line: Vec<u8> = buf.drain(..=pos).collect();
                        let Ok(line) = std::str::from_utf8(&line) else {
                            call.finish(Status::TransportError, Some(http_status));
                            let _ = tx
                                .send(Err(anyhow::anyhow!("VLM SSE line contains invalid UTF-8")))
                                .await;
                            return;
                        };
                        match parser.push_line(line, &mut call) {
                            Ok(step) => {
                                if send_items(&tx, step.items).await.is_err() {
                                    call.finish(abandoned(), Some(http_status));
                                    return;
                                }
                                if step.done {
                                    done = true;
                                    break;
                                }
                            }
                            Err(error) => {
                                call.finish(Status::TransportError, Some(http_status));
                                let _ = tx.send(Err(error)).await;
                                return;
                            }
                        }
                    }
                }
                Err(error) => {
                    call.finish(Status::TransportError, Some(http_status));
                    let _ = tx
                        .send(Err(anyhow::anyhow!(
                            "VLM stream chunk error: {}",
                            error.without_url()
                        )))
                        .await;
                    return;
                }
            }
        }
        if !done && !buf.is_empty() {
            match std::str::from_utf8(&buf) {
                Ok(line) => match parser.push_line(line, &mut call) {
                    Ok(step) => {
                        if send_items(&tx, step.items).await.is_err() {
                            call.finish(abandoned(), Some(http_status));
                            return;
                        }
                        done = step.done;
                    }
                    Err(error) => {
                        call.finish(Status::TransportError, Some(http_status));
                        let _ = tx.send(Err(error)).await;
                        return;
                    }
                },
                Err(_) => {
                    call.finish(Status::TransportError, Some(http_status));
                    let _ = tx
                        .send(Err(anyhow::anyhow!("VLM SSE line contains invalid UTF-8")))
                        .await;
                    return;
                }
            }
        }
        let finish = parser.finish();
        let complete = done || finish.complete;
        if !complete {
            call.finish(Status::TransportError, Some(http_status));
            let _ = tx
                .send(Err(anyhow::anyhow!(
                    "VLM stream ended without a finish marker"
                )))
                .await;
            return;
        }
        if let Err(error) = validate_tool_calls(&finish.items) {
            call.finish(Status::TransportError, Some(http_status));
            let _ = tx.send(Err(error)).await;
            return;
        }
        if send_items(&tx, finish.items).await.is_err() {
            call.finish(abandoned(), Some(http_status));
            return;
        }
        call.finish(Status::Ok, Some(http_status));
        let _ = tx.send(Ok(VlmStreamItem::Finish)).await;
    });
    VlmStream {
        items: tokio_stream::wrappers::ReceiverStream::new(rx),
        timed_out: stream_timed_out,
    }
}

/// Forward items; `Err(())` means the planner stopped reading.
async fn send_items(
    tx: &tokio::sync::mpsc::Sender<Result<VlmStreamItem>>,
    items: Vec<VlmStreamItem>,
) -> std::result::Result<(), ()> {
    for item in items {
        if tx.send(Ok(item)).await.is_err() {
            return Err(());
        }
    }
    Ok(())
}

#[derive(Default)]
pub(super) struct AccumulatedToolCall {
    pub(super) id: String,
    pub(super) name: String,
    pub(super) arguments: String,
}

/// The chunk's usage when it reports both prompt and completion counts.
pub(super) fn parse_usage(value: &Value) -> Option<VlmUsage> {
    let usage = Usage::from_response(value);
    Some(VlmUsage {
        prompt_tokens: usage.input_tokens?,
        completion_tokens: usage.output_tokens?,
        cached_tokens: usage.cached_input_tokens,
        model: usage.provider_model,
    })
}

/// Reject tool calls whose arguments are not a complete JSON object.
fn validate_tool_calls(items: &[VlmStreamItem]) -> Result<()> {
    for item in items {
        let VlmStreamItem::ToolCall(call) = item else {
            continue;
        };
        if call.function.name.is_empty() {
            bail!("tool call {:?} has no function name", call.id);
        }
        let arguments: Value =
            serde_json::from_str(&call.function.arguments).with_context(|| {
                format!(
                    "tool call {:?} returned incomplete or invalid JSON arguments",
                    call.function.name
                )
            })?;
        if !arguments.is_object() {
            bail!(
                "tool call {:?} arguments are not a JSON object",
                call.function.name
            );
        }
    }
    Ok(())
}

impl VlmClient {
    /// Open an SSE stream with the shared retry budget, and drop a rejected
    /// structured-output field once. Returns the response, the open call
    /// record, its status and the timeout flag the stream sets when the caller
    /// gives up.
    #[allow(clippy::too_many_arguments)]
    pub(super) async fn open_stream(
        &self,
        url: &str,
        headers: Vec<(String, String)>,
        mut body: Value,
        operation: &str,
        open_timeout: Option<Duration>,
        retries: &mut ConnectionRetries<'_>,
        fallback: SchemaFallback,
    ) -> Result<(reqwest::Response, Call, u16, Arc<AtomicBool>)> {
        // Optional fields go on the first rejection; the structured-output
        // field can need one step down.
        let mut compatibility_fallbacks = 0_u8;
        let mut call = Call::start(
            self.metrics_dir.as_deref(),
            "pilot",
            operation,
            &self.api_base,
            &self.model,
            true,
        );
        let (response, http_status) = loop {
            let mut request = self.inner.post(url);
            for (name, value) in &headers {
                request = request.header(name.as_str(), value.as_str());
            }
            let send = request
                .header(reqwest::header::ACCEPT, "text/event-stream")
                .header(reqwest::header::CONTENT_TYPE, "application/json")
                .json(&body)
                .send();
            let sent = match open_timeout {
                Some(limit) => match tokio::time::timeout(limit, send).await {
                    Ok(result) => result,
                    Err(_) => {
                        call.finish(Status::Timeout, None);
                        if !retries
                            .wait("The model did not respond in time", None)
                            .await
                        {
                            bail!(
                                "open VLM stream: no response within {:.1}s",
                                limit.as_secs_f64()
                            );
                        }
                        call.retry();
                        continue;
                    }
                },
                None => send.await,
            };
            let response = match sent {
                Ok(response) => response,
                Err(error) => {
                    call.finish(Status::TransportError, None);
                    let error = error.without_url();
                    if error.is_builder()
                        || !retries.wait("Could not connect to the model", None).await
                    {
                        return Err(error).context("open VLM stream");
                    }
                    call.retry();
                    continue;
                }
            };
            let status = response.status();
            if status.is_success() {
                // Until the stream ends, dropping it means the caller gave up.
                call.finish(Status::Cancelled, Some(status.as_u16()));
                break (response, status.as_u16());
            }
            call.finish(Status::HttpError, Some(status.as_u16()));
            let retry_after = response
                .headers()
                .get(reqwest::header::RETRY_AFTER)
                .and_then(|value| value.to_str().ok())
                .map(str::to_string);
            // Only compatibility errors need a response body. A stalled
            // error page must not delay rate limiting or authentication errors.
            let text = if matches!(status.as_u16(), 400 | 422) && compatibility_fallbacks < 2 {
                tokio::time::timeout(
                    open_timeout.unwrap_or(Duration::from_secs(30)),
                    response.text(),
                )
                .await
                .ok()
                .and_then(Result::ok)
                .unwrap_or_default()
            } else {
                String::new()
            };
            if matches!(status.as_u16(), 400 | 422)
                && compatibility_fallbacks < 2
                && let Some(now) = downgrade_schema(&mut body, fallback)
            {
                robonix_scribe::warn!(
                    "[pilot/vlm] upstream rejected the structured-output field with HTTP \
                     {status}; retrying without it ({now}). Upstream said: {text}"
                );
                compatibility_fallbacks += 1;
                call.retry();
                continue;
            }
            if let Some(delay) = open_retry_delay(status, retry_after.as_deref(), retries.used) {
                retries
                    .wait(
                        &format!("The model service returned HTTP {status}"),
                        Some(delay),
                    )
                    .await;
                call.retry();
                continue;
            }
            return Err(anyhow::anyhow!("open VLM stream").context(status));
        };
        Ok((
            response,
            call,
            http_status,
            Arc::new(AtomicBool::new(false)),
        ))
    }
}
