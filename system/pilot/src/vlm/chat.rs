// SPDX-License-Identifier: MulanPSL-2.0
//! OpenAI Chat Completions request, stream and compatibility helpers.

use super::schema::rtdl_envelope_schema;
use super::stream::{AccumulatedToolCall, ConnectionRetries, open_retry_delay, parse_usage};
use super::*;
use anyhow::{Context, Result, bail};
use async_openai::types::chat::{
    ChatCompletionMessageToolCall, ChatCompletionMessageToolCalls,
    ChatCompletionRequestAssistantMessageArgs, ChatCompletionRequestMessage,
    ChatCompletionRequestMessageContentPartImage, ChatCompletionRequestMessageContentPartText,
    ChatCompletionRequestSystemMessageArgs, ChatCompletionRequestToolMessageArgs,
    ChatCompletionRequestUserMessageArgs, ChatCompletionRequestUserMessageContent,
    ChatCompletionRequestUserMessageContentPart, ChatCompletionStreamOptions, ChatCompletionTool,
    ChatCompletionTools, CreateChatCompletionRequestArgs, FunctionCall, FunctionObject,
    FunctionObjectArgs, ImageDetail, ImageUrl, ResponseFormat, ResponseFormatJsonSchema,
};
use futures_util::stream::StreamExt;
use robonix_llm_metrics::{Call, Status};
use serde_json::Value;
use std::collections::BTreeMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

/// Compatibility fallback is only safe when a client-error response names an
/// optional field that Pilot added. Unrelated 4xx responses must retain their
/// original diagnosis instead of being retried with a misleading warning.
pub(super) fn rejects_optional_request_fields(status: reqwest::StatusCode, body: &str) -> bool {
    if status != reqwest::StatusCode::BAD_REQUEST
        && status != reqwest::StatusCode::UNPROCESSABLE_ENTITY
    {
        return false;
    }
    let body = body.to_ascii_lowercase();
    [
        "stream_options",
        "include_usage",
        "prompt_cache_key",
        "prompt_cache_options",
        // Some providers report the Pydantic model name (`PromptCacheOptions`)
        // instead of the JSON key; accept that spelling too.
        "promptcacheoptions",
        "response_format",
        "json_schema",
    ]
    .iter()
    .any(|field| body.contains(field))
}

/// Step a rejected `response_format` down one rung: `json_schema` to
/// `json_object`, then `json_object` to none.
///
/// A provider that does not implement schema-guided output usually still
/// implements `json_object`, and the planner's reply should stay parseable as
/// JSON while it can. Some implement neither in the form sent: Anthropic's
/// OpenAI-compatible endpoint takes only a strict schema, which an RTDL `do`
/// node's open `args` cannot be, and no `json_object`. Without a format the
/// prompt still asks for the envelope and Pilot's parser admits it. Returns
/// the format now in force, or `None` when there was nothing left to drop.
pub(super) fn downgrade_response_format(body: &mut Value) -> Option<&'static str> {
    let obj = body.as_object_mut()?;
    match obj
        .get("response_format")?
        .get("type")
        .and_then(Value::as_str)
    {
        Some("json_schema") => {
            obj.insert(
                "response_format".to_string(),
                serde_json::json!({"type": "json_object"}),
            );
            Some("json_object")
        }
        _ => {
            obj.remove("response_format");
            Some("none")
        }
    }
}

/// Claude caches a prompt only up to an explicit `cache_control` breakpoint.
/// Mark the system prompt and the two newest messages: the newest is the
/// per-round context, which is not kept in history, so the one before it is
/// the prefix the next round shares.
pub(super) fn add_claude_cache_breakpoints(model: &str, body: &mut Value) {
    let model = model.to_ascii_lowercase();
    if !(model.starts_with("anthropic/") || model.contains("claude")) {
        return;
    }
    let Some(messages) = body.get_mut("messages").and_then(Value::as_array_mut) else {
        return;
    };
    let newest = messages.len().saturating_sub(2);
    for (index, message) in messages.iter_mut().enumerate() {
        let system = index == 0 && message.get("role").and_then(Value::as_str) == Some("system");
        let Some(content) = message
            .get_mut("content")
            .filter(|_| system || index >= newest)
        else {
            continue;
        };
        if let Some(text) = content.as_str() {
            *content = serde_json::json!([{"type": "text", "text": text}]);
        }
        if let Some(part) = content.as_array_mut().and_then(|parts| {
            parts
                .iter_mut()
                .rev()
                .find(|p| p.get("type").and_then(Value::as_str) == Some("text"))
        }) {
            part["cache_control"] = serde_json::json!({"type": "ephemeral"});
        }
    }
}

/// The `response_format` a reply shape needs, if any.
///
/// Prose carries none: the chat API rejects `json_object` unless the messages
/// themselves mention JSON, so attaching it to a summarisation prompt turns
/// every such request into a 400.
pub(super) fn response_format_for(shape: ReplyShape) -> Option<ResponseFormat> {
    match shape {
        ReplyShape::Text => None,
        ReplyShape::RtdlEnvelope => Some(ResponseFormat::JsonSchema {
            json_schema: ResponseFormatJsonSchema {
                description: None,
                name: "rtdl_envelope".to_string(),
                schema: Some(rtdl_envelope_schema()),
                strict: Some(false),
            },
        }),
        ReplyShape::RtdlJsonObject => Some(ResponseFormat::JsonObject),
    }
}

impl VlmClient {
    #[allow(clippy::too_many_arguments)]
    pub(super) async fn chat_stream_openai_chat(
        &self,
        messages: &[Message],
        tools: &[ToolDef],
        prompt_cache_key: Option<&str>,
        reply_shape: ReplyShape,
        operation: &str,
        open_timeout: Option<Duration>,
        retries: &mut ConnectionRetries<'_>,
    ) -> Result<VlmStream> {
        let oai_messages = build_openai_messages(messages)?;
        let oai_tools = build_openai_tools(tools)?;

        let mut req_builder = CreateChatCompletionRequestArgs::default();
        req_builder
            .model(&self.model)
            .messages(oai_messages)
            .stream(true)
            .stream_options(ChatCompletionStreamOptions {
                include_usage: Some(true),
                include_obfuscation: None,
            });
        if let Some(format) = response_format_for(reply_shape) {
            req_builder.response_format(format);
        }
        if !oai_tools.is_empty() {
            req_builder.tools(oai_tools);
        }
        if let Some(prompt_cache_key) = prompt_cache_key {
            req_builder.prompt_cache_key(prompt_cache_key);
        }
        let request = req_builder
            .build()
            .context("build chat completion request")?;
        let mut request_body = serde_json::to_value(request)
            .context("serialize chat completion request for transport")?;
        // GPT-5.6 understands these OpenAI cache controls. Keep the stable
        // system prefix alive through the interactive task; compatibility
        // fallback below removes this optional field if a proxy rejects it.
        if let Some(body) = request_body.as_object_mut() {
            if let Some(effort) = &self.reasoning_effort {
                body.insert(
                    "reasoning_effort".to_string(),
                    Value::String(effort.clone()),
                );
            }
            body.insert(
                "prompt_cache_options".to_string(),
                // 1h is accepted by both OpenAI and Aliyun DashScope; the
                // compatibility fallback below drops the field entirely for
                // providers that do not implement this extension.
                serde_json::json!({"mode": "implicit", "ttl": "1h"}),
            );
        }
        add_claude_cache_breakpoints(&self.model, &mut request_body);

        let url = format!("{}/chat/completions", self.api_base);
        // Optional fields go on the first rejection; the response format can
        // need a second step (see downgrade_response_format).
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
            let mut request = self.inner.post(&url);
            if !self.api_key.is_empty() {
                request = request.bearer_auth(&self.api_key);
            }
            let send = request
                .header(reqwest::header::ACCEPT, "text/event-stream")
                .header(reqwest::header::CONTENT_TYPE, "application/json")
                .json(&request_body)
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
                                "open VLM chat stream: no response within {:.1}s",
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
                        return Err(error).context("open VLM chat stream");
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
            // MiniMax may reject the schema without naming response_format.
            let format_refused = text
                .to_ascii_lowercase()
                .contains("mismatch type string with value array")
                && request_body.get("response_format").is_some();
            if format_refused || rejects_optional_request_fields(status, &text) {
                // Drop an optional field only when the error names it: removing
                // the cache key with a refused format would forgo prompt
                // caching, and stream_options the usage report, on every
                // later request of the stream.
                let lowered = text.to_ascii_lowercase();
                let names_format =
                    lowered.contains("response_format") || lowered.contains("json_schema");
                let downgraded = if format_refused || names_format {
                    downgrade_response_format(&mut request_body)
                } else {
                    None
                };
                let mut dropped: Vec<&str> = Vec::new();
                if let Some(body) = request_body.as_object_mut() {
                    for (field, named) in [
                        ("stream_options", "stream_options"),
                        ("stream_options", "include_usage"),
                        ("prompt_cache_key", "prompt_cache_key"),
                        ("prompt_cache_options", "prompt_cache_options"),
                        ("prompt_cache_options", "promptcacheoptions"),
                    ] {
                        if lowered.contains(named) && body.remove(field).is_some() {
                            dropped.push(field);
                        }
                    }
                }
                if dropped.is_empty() && downgraded.is_none() {
                    return Err(anyhow::anyhow!("open VLM chat stream").context(status));
                }
                // Name what changed rather than "retrying without them": a
                // downgrade is not a removal, and a run that later reads as
                // schema-guided needs this line to say it was not.
                if let Some(now) = downgraded {
                    robonix_scribe::warn!(
                        "[pilot/vlm] upstream rejected response_format with HTTP {status}; \
                         response_format is now {now} for the rest of this stream. RTDL shape \
                         is no longer schema-guided; admission still runs in Pilot."
                    );
                }
                if !dropped.is_empty() {
                    robonix_scribe::warn!(
                        "[pilot/vlm] upstream rejected optional request fields with HTTP {status}; \
                         retrying without {}",
                        dropped.join(", ")
                    );
                }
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
            return Err(anyhow::anyhow!("open VLM chat stream").context(status));
        };
        let mut upstream = response.bytes_stream();
        let timed_out = Arc::new(AtomicBool::new(false));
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

        // Walk the upstream chunk-by-chunk, accumulating tool-call deltas by
        // index until the upstream finishes; then emit one ToolCall per index
        // and a final Finish event. Use mpsc + spawn so the caller keeps
        // reading while this task polls the upstream.
        let (tx, rx) = tokio::sync::mpsc::channel::<Result<VlmStreamItem>>(64);
        tokio::spawn(async move {
            let mut tc_acc: BTreeMap<u32, AccumulatedToolCall> = BTreeMap::new();
            // Stays empty unless the upstream names a finish reason.
            let mut finish = String::new();
            // HTTP chunks may end inside a UTF-8 character. Decode only after
            // a complete SSE line arrives (or the transport reaches EOF).
            let mut buf = Vec::new();
            let mut done = false;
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
                            match process_stream_line(
                                &line,
                                &mut tc_acc,
                                &mut finish,
                                &tx,
                                &mut call,
                            )
                            .await
                            {
                                Ok(Some(StreamEnd::Complete)) => {
                                    done = true;
                                    break;
                                }
                                Ok(Some(StreamEnd::Abandoned)) => {
                                    call.finish(abandoned(), Some(http_status));
                                    return;
                                }
                                Ok(None) => {}
                                Err(e) => {
                                    call.finish(Status::TransportError, Some(http_status));
                                    let _ = tx.send(Err(e)).await;
                                    return;
                                }
                            }
                        }
                    }
                    Err(e) => {
                        call.finish(Status::TransportError, Some(http_status));
                        let _ = tx
                            .send(Err(anyhow::anyhow!(
                                "VLM stream chunk error: {}",
                                e.without_url()
                            )))
                            .await;
                        return;
                    }
                }
            }
            if !done && !buf.is_empty() {
                match process_stream_line(&buf, &mut tc_acc, &mut finish, &tx, &mut call).await {
                    Ok(Some(StreamEnd::Abandoned)) => {
                        call.finish(abandoned(), Some(http_status));
                        return;
                    }
                    Ok(Some(StreamEnd::Complete)) => done = true,
                    Ok(None) => {}
                    Err(e) => {
                        call.finish(Status::TransportError, Some(http_status));
                        let _ = tx.send(Err(e)).await;
                        return;
                    }
                }
            }
            // A reply that ends without [DONE] or a finish reason was cut off;
            // it is still passed on, but not counted as a complete answer. A
            // consumer that stops reading the remaining items does not make a
            // complete reply cancelled.
            let complete = done || !finish.is_empty();
            call.finish(
                if complete {
                    Status::Ok
                } else {
                    Status::TransportError
                },
                Some(http_status),
            );

            for (_, tc) in tc_acc {
                if tc.id.is_empty() && tc.name.is_empty() {
                    continue;
                }
                let item = VlmStreamItem::ToolCall(ToolCall {
                    id: tc.id,
                    kind: "function".to_string(),
                    function: FnCall {
                        name: tc.name,
                        arguments: tc.arguments,
                    },
                });
                if tx.send(Ok(item)).await.is_err() {
                    return;
                }
            }
            let end = if complete {
                VlmStreamItem::Finish
            } else {
                VlmStreamItem::CutOff
            };
            let _ = tx.send(Ok(end)).await;
        });

        Ok(VlmStream {
            items: tokio_stream::wrappers::ReceiverStream::new(rx),
            timed_out,
        })
    }
}

/// How the stream walk ended, as far as the record is concerned.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum StreamEnd {
    /// The upstream finished the reply; the record can be `ok`.
    Complete,
    /// The consumer stopped reading, so the reply was abandoned.
    Abandoned,
}

/// Decode a complete SSE line, rejecting invalid UTF-8, and forward visible
/// output plus activity. Provider reasoning is never copied into assistant text.
pub(super) async fn process_stream_line(
    line: &[u8],
    tc_acc: &mut BTreeMap<u32, AccumulatedToolCall>,
    finish: &mut String,
    tx: &tokio::sync::mpsc::Sender<Result<VlmStreamItem>>,
    call: &mut Call,
) -> Result<Option<StreamEnd>> {
    let line = std::str::from_utf8(line)
        .context("VLM SSE line contains invalid UTF-8")?
        .trim();
    if line.is_empty() || line.starts_with(':') {
        return Ok(None);
    }
    let Some(data) = line.strip_prefix("data:") else {
        return Ok(None);
    };
    let data = data.trim();
    if data == "[DONE]" {
        return Ok(Some(StreamEnd::Complete));
    }

    let v: Value = serde_json::from_str(data).context("deserialize VLM stream chunk")?;
    call.observe(&v);
    if let Some(usage) = parse_usage(&v)
        && tx.send(Ok(VlmStreamItem::Usage(usage))).await.is_err()
    {
        return Ok(Some(StreamEnd::Abandoned));
    }
    let Some(choice) = v
        .get("choices")
        .and_then(Value::as_array)
        .and_then(|choices| choices.first())
    else {
        return Ok(None);
    };

    if let Some(content) = choice
        .get("delta")
        .and_then(|delta| delta.get("content"))
        .and_then(Value::as_str)
        && !content.is_empty()
        && tx
            .send(Ok(VlmStreamItem::TextDelta(content.to_string())))
            .await
            .is_err()
    {
        return Ok(Some(StreamEnd::Abandoned));
    }
    // A thinking model streams this for as long as it reasons, with no
    // `content` in sight. Forward it so the planner's idle timer measures the
    // stream rather than the answer. `reasoning_content` is what DeepSeek-style
    // endpoints emit and what GLM, Kimi and Qwen follow; `reasoning` is the
    // spelling of gateways that pass OpenRouter's field through.
    if let Some(reasoning) = choice
        .get("delta")
        .and_then(|delta| {
            delta
                .get("reasoning_content")
                .or_else(|| delta.get("reasoning"))
        })
        .and_then(Value::as_str)
        && !reasoning.is_empty()
        && tx
            .send(Ok(VlmStreamItem::ReasoningDelta(reasoning.to_string())))
            .await
            .is_err()
    {
        return Ok(Some(StreamEnd::Abandoned));
    }
    if let Some(tc_chunks) = choice
        .get("delta")
        .and_then(|delta| delta.get("tool_calls"))
        .and_then(Value::as_array)
    {
        for tc in tc_chunks {
            let index = tc.get("index").and_then(Value::as_u64).unwrap_or(0) as u32;
            let entry = tc_acc.entry(index).or_default();
            if let Some(id) = tc.get("id").and_then(Value::as_str) {
                entry.id = id.to_string();
            }
            if let Some(func) = tc.get("function") {
                if let Some(name) = func.get("name").and_then(Value::as_str) {
                    entry.name.push_str(name);
                }
                if let Some(args) = func.get("arguments").and_then(Value::as_str) {
                    entry.arguments.push_str(args);
                }
            }
        }
    }
    if let Some(fr) = choice.get("finish_reason").and_then(Value::as_str) {
        *finish = fr.to_string();
    }
    Ok(None)
}

fn build_openai_messages(messages: &[Message]) -> Result<Vec<ChatCompletionRequestMessage>> {
    let mut out = Vec::with_capacity(messages.len());
    for m in messages {
        let msg = match m.role.as_str() {
            "system" => ChatCompletionRequestSystemMessageArgs::default()
                .content(m.content.clone().unwrap_or_default())
                .build()?
                .into(),
            "user" => {
                if let Some(image) = &m.image_base64 {
                    let text = m.content.clone().unwrap_or_default();
                    let mut parts: Vec<ChatCompletionRequestUserMessageContentPart> = Vec::new();
                    if !text.is_empty() {
                        parts.push(ChatCompletionRequestUserMessageContentPart::Text(
                            ChatCompletionRequestMessageContentPartText { text },
                        ));
                    }
                    let media_type =
                        crate::history::image_media_type(image).unwrap_or("image/jpeg");
                    let url = format!("data:{media_type};base64,{image}");
                    parts.push(ChatCompletionRequestUserMessageContentPart::ImageUrl(
                        ChatCompletionRequestMessageContentPartImage {
                            image_url: ImageUrl {
                                url,
                                detail: Some(ImageDetail::Auto),
                            },
                        },
                    ));
                    ChatCompletionRequestUserMessageArgs::default()
                        .content(ChatCompletionRequestUserMessageContent::Array(parts))
                        .build()?
                        .into()
                } else {
                    ChatCompletionRequestUserMessageArgs::default()
                        .content(m.content.clone().unwrap_or_default())
                        .build()?
                        .into()
                }
            }
            "assistant" => {
                let mut b = ChatCompletionRequestAssistantMessageArgs::default();
                if let Some(c) = &m.content
                    && !c.is_empty()
                {
                    b.content(c.clone());
                }
                if let Some(tcs) = &m.tool_calls {
                    let oai_tcs: Vec<ChatCompletionMessageToolCalls> = tcs
                        .iter()
                        .map(|tc| {
                            ChatCompletionMessageToolCalls::Function(
                                ChatCompletionMessageToolCall {
                                    id: tc.id.clone(),
                                    function: FunctionCall {
                                        name: tc.function.name.clone(),
                                        arguments: tc.function.arguments.clone(),
                                    },
                                },
                            )
                        })
                        .collect();
                    b.tool_calls(oai_tcs);
                }
                b.build()?.into()
            }
            "tool" => {
                let id = m.tool_call_id.clone().unwrap_or_default();
                ChatCompletionRequestToolMessageArgs::default()
                    .tool_call_id(id)
                    .content(m.content.clone().unwrap_or_default())
                    .build()?
                    .into()
            }
            other => anyhow::bail!("unknown message role '{other}'"),
        };
        out.push(msg);
    }
    Ok(out)
}

fn build_openai_tools(tools: &[ToolDef]) -> Result<Vec<ChatCompletionTools>> {
    tools
        .iter()
        .map(|t| -> Result<ChatCompletionTools> {
            let func: FunctionObject = FunctionObjectArgs::default()
                .name(&t.function.name)
                .description(&t.function.description)
                .parameters(t.function.parameters.clone())
                .build()?;
            Ok(ChatCompletionTools::Function(ChatCompletionTool {
                function: func,
            }))
        })
        .collect()
}
