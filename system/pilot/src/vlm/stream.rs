// SPDX-License-Identifier: MulanPSL-2.0
//! Shared SSE transport, event parsing and usage helpers.

use super::*;
use anyhow::{Context, Result, bail};
use futures_util::stream::StreamExt;
use robonix_llm_metrics::{Call, Status, Usage};
use serde_json::Value;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

pub(super) const MAX_OPEN_RETRIES: usize = 3;

pub(super) fn open_retry_delay(
    status: reqwest::StatusCode,
    retry_after: Option<&str>,
    retry_index: usize,
) -> Option<Duration> {
    if retry_index >= MAX_OPEN_RETRIES
        || !(status == reqwest::StatusCode::TOO_MANY_REQUESTS || status.is_server_error())
    {
        return None;
    }
    let server_seconds = retry_after
        .and_then(|value| value.trim().parse::<u64>().ok())
        .map(|seconds| seconds.clamp(1, 10));
    let seconds = server_seconds.unwrap_or_else(|| 1_u64 << retry_index.min(3));
    Some(Duration::from_secs(seconds))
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
                        .send(Err(anyhow::anyhow!("VLM stream chunk error: {error}")))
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
        if send_items(&tx, finish.items).await.is_err() {
            call.finish(abandoned(), Some(http_status));
            return;
        }
        call.finish(
            if done || finish.complete {
                Status::Ok
            } else {
                Status::TransportError
            },
            Some(http_status),
        );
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

impl VlmClient {
    /// Open an SSE stream with retries, and drop a rejected structured-output
    /// field once. Returns the response, the open call record, its status and
    /// the timeout flag the stream sets when the caller gives up.
    pub(super) async fn open_stream(
        &self,
        url: &str,
        headers: Vec<(String, String)>,
        mut body: Value,
        operation: &str,
        open_timeout: Option<Duration>,
        fallback: SchemaFallback,
    ) -> Result<(reqwest::Response, Call, u16, Arc<AtomicBool>)> {
        let mut retry_index = 0;
        let mut fallback_used = false;
        let mut call = Call::start(
            self.metrics_dir.as_deref(),
            "pilot",
            operation,
            &self.api_base,
            &self.model,
            true,
        );
        let opened = async {
            loop {
                let mut request = self.inner.post(url);
                for (name, value) in &headers {
                    request = request.header(name.as_str(), value.as_str());
                }
                let sent = request
                    .header(reqwest::header::ACCEPT, "text/event-stream")
                    .header(reqwest::header::CONTENT_TYPE, "application/json")
                    .json(&body)
                    .send()
                    .await;
                let response = match sent {
                    Ok(response) => response,
                    Err(error) => {
                        call.finish(Status::TransportError, None);
                        return Err(error).context("open VLM stream");
                    }
                };
                let status = response.status();
                if status.is_success() {
                    // Until the stream ends, dropping it means the caller gave up.
                    call.finish(Status::Cancelled, Some(status.as_u16()));
                    return Ok((response, status.as_u16()));
                }
                call.finish(Status::HttpError, Some(status.as_u16()));
                let retry_after = response
                    .headers()
                    .get(reqwest::header::RETRY_AFTER)
                    .and_then(|value| value.to_str().ok())
                    .map(str::to_string);
                let text = response.text().await.unwrap_or_default();
                if !fallback_used
                    && matches!(status.as_u16(), 400 | 422)
                    && let Some(now) = downgrade_schema(&mut body, fallback)
                {
                    robonix_scribe::warn!(
                        "[pilot/vlm] upstream rejected the structured-output field with HTTP \
                         {status}; retrying without it ({now}). Upstream said: {text}"
                    );
                    fallback_used = true;
                    call.retry();
                    continue;
                }
                if let Some(delay) = open_retry_delay(status, retry_after.as_deref(), retry_index) {
                    robonix_scribe::warn!(
                        "[pilot/vlm] open stream HTTP {status}; retry {}/{} in {:.1}s",
                        retry_index + 1,
                        MAX_OPEN_RETRIES,
                        delay.as_secs_f64()
                    );
                    tokio::time::sleep(delay).await;
                    retry_index += 1;
                    call.retry();
                    continue;
                }
                bail!("open VLM stream: HTTP {status}: {text}");
            }
        };
        let (response, http_status) = match open_timeout {
            Some(limit) => match tokio::time::timeout(limit, opened).await {
                Ok(result) => result?,
                Err(_) => {
                    // Keep a 429 seen before a long Retry-After wait.
                    let last = call.http_status();
                    call.finish(Status::Timeout, last);
                    bail!(
                        "open VLM stream: no response within {:.1}s",
                        limit.as_secs_f64()
                    );
                }
            },
            None => opened.await?,
        };
        Ok((
            response,
            call,
            http_status,
            Arc::new(AtomicBool::new(false)),
        ))
    }
}
