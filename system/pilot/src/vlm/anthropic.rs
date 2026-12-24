// SPDX-License-Identifier: MulanPSL-2.0
//! Anthropic Messages request, stream and event parsing.

use super::schema::rtdl_envelope_schema;
use super::stream::{
    AccumulatedToolCall, ConnectionRetries, EventParser, ParseFinish, ParseStep, SchemaFallback,
    pump_sse, sse_data,
};
use super::*;
use anyhow::{Context, Result, bail};
use robonix_llm_metrics::Call;
use serde_json::Value;
use std::collections::BTreeMap;
use std::time::Duration;

/// Anthropic's Messages API requires an output cap; Pilot's planner request
/// does not set one, so use a limit that leaves room for a full RTDL tree.
const ANTHROPIC_MAX_TOKENS: u32 = 8192;

/// Anthropic requires this header on every Messages request.
const ANTHROPIC_VERSION: &str = "2023-06-01";

impl VlmClient {
    #[allow(clippy::too_many_arguments)]
    pub(super) async fn chat_stream_anthropic(
        &self,
        messages: &[Message],
        tools: &[ToolDef],
        _prompt_cache_key: Option<&str>,
        reply_shape: ReplyShape,
        operation: &str,
        open_timeout: Option<Duration>,
        retries: &mut ConnectionRetries<'_>,
    ) -> Result<VlmStream> {
        let (system, messages) = build_anthropic_messages(messages)?;
        let system = match (system, json_instruction(reply_shape)) {
            (None, None) => None,
            (Some(system), None) => Some(system),
            (None, Some(instruction)) => Some(instruction),
            (Some(system), Some(instruction)) => Some(format!("{system}\n\n{instruction}")),
        };
        let mut body = serde_json::json!({
            "model": self.model,
            "max_tokens": ANTHROPIC_MAX_TOKENS,
            "messages": messages,
            "stream": true,
        });
        if let Some(system) = system {
            body["system"] = Value::String(system);
        }
        if !tools.is_empty() {
            body["tools"] = Value::Array(build_anthropic_tools(tools));
        }
        let url = format!("{}/messages", self.api_base);
        let (response, call, status, timed_out) = self
            .open_stream(
                &url,
                self.anthropic_headers(),
                body,
                operation,
                open_timeout,
                retries,
                SchemaFallback::None,
            )
            .await?;
        Ok(pump_sse(
            response,
            status,
            call,
            Box::new(AnthropicParser::default()),
            timed_out,
        ))
    }
    fn anthropic_headers(&self) -> Vec<(String, String)> {
        let mut headers = vec![(
            "anthropic-version".to_string(),
            ANTHROPIC_VERSION.to_string(),
        )];
        if !self.api_key.is_empty() {
            headers.push(("x-api-key".to_string(), self.api_key.clone()));
        }
        headers
    }
}

/// Convert index-keyed accumulated function calls into planner items.
fn take_indexed_tool_calls(calls: &mut BTreeMap<u64, AccumulatedToolCall>) -> Vec<VlmStreamItem> {
    std::mem::take(calls)
        .into_values()
        .filter(|call| !(call.id.is_empty() && call.name.is_empty()))
        .map(|call| {
            VlmStreamItem::ToolCall(ToolCall {
                id: call.id,
                kind: "function".to_string(),
                function: FnCall {
                    name: call.name,
                    arguments: call.arguments,
                },
            })
        })
        .collect()
}

/// Anthropic Messages stream events.
#[derive(Default)]
pub(super) struct AnthropicParser {
    /// Tool-use blocks by content-block index.
    calls: BTreeMap<u64, AccumulatedToolCall>,
    /// Input tokens reported by `message_start`.
    input_tokens: Option<u64>,
    /// Output tokens reported by `message_delta`.
    output_tokens: Option<u64>,
    /// Cache-read input tokens reported by `message_start`.
    cached_tokens: Option<u64>,
    /// Model named by `message_start`.
    model: Option<String>,
    /// Usage was already forwarded.
    usage_sent: bool,
    /// `message_stop` arrived.
    complete: bool,
}

impl AnthropicParser {
    fn usage(&self) -> Option<VlmUsage> {
        Some(VlmUsage {
            // Anthropic reports cache reads outside input_tokens; a context
            // estimate needs both.
            prompt_tokens: self.input_tokens? + self.cached_tokens.unwrap_or(0),
            completion_tokens: self.output_tokens?,
            cached_tokens: self.cached_tokens,
            model: self.model.clone(),
        })
    }
}

impl EventParser for AnthropicParser {
    fn push_line(&mut self, line: &str, call: &mut Call) -> Result<ParseStep> {
        let Some(data) = sse_data(line) else {
            return Ok(ParseStep::default());
        };
        let value: Value = serde_json::from_str(data)
            .with_context(|| format!("deserialize Anthropic stream chunk: {data}"))?;
        call.observe(&value);
        let mut items = Vec::new();
        let mut done = false;
        match value
            .get("type")
            .and_then(Value::as_str)
            .unwrap_or_default()
        {
            "message_start" => {
                if let Some(message) = value.get("message") {
                    self.model = message
                        .get("model")
                        .and_then(Value::as_str)
                        .map(str::to_owned);
                    if let Some(usage) = message.get("usage") {
                        self.input_tokens = usage.get("input_tokens").and_then(Value::as_u64);
                        self.cached_tokens =
                            usage.get("cache_read_input_tokens").and_then(Value::as_u64);
                    }
                }
            }
            "content_block_start" => {
                if let Some(block) = value.get("content_block")
                    && block.get("type").and_then(Value::as_str) == Some("tool_use")
                {
                    let index = value.get("index").and_then(Value::as_u64).unwrap_or(0);
                    self.calls.insert(
                        index,
                        AccumulatedToolCall {
                            id: block
                                .get("id")
                                .and_then(Value::as_str)
                                .unwrap_or_default()
                                .to_string(),
                            name: block
                                .get("name")
                                .and_then(Value::as_str)
                                .unwrap_or_default()
                                .to_string(),
                            arguments: String::new(),
                        },
                    );
                }
            }
            "content_block_delta" => {
                let index = value.get("index").and_then(Value::as_u64).unwrap_or(0);
                if let Some(delta) = value.get("delta") {
                    match delta.get("type").and_then(Value::as_str) {
                        Some("text_delta") => {
                            if let Some(text) = delta.get("text").and_then(Value::as_str)
                                && !text.is_empty()
                            {
                                items.push(VlmStreamItem::TextDelta(text.to_string()));
                            }
                        }
                        Some("thinking_delta") => {
                            if let Some(text) = delta.get("thinking").and_then(Value::as_str)
                                && !text.is_empty()
                            {
                                items.push(VlmStreamItem::ReasoningDelta(text.to_string()));
                            }
                        }
                        Some("input_json_delta") => {
                            if let Some(partial) = delta.get("partial_json").and_then(Value::as_str)
                            {
                                self.calls
                                    .entry(index)
                                    .or_default()
                                    .arguments
                                    .push_str(partial);
                            }
                        }
                        _ => {}
                    }
                }
            }
            "message_delta" => {
                if let Some(usage) = value.get("usage") {
                    self.output_tokens = usage.get("output_tokens").and_then(Value::as_u64);
                }
                if !self.usage_sent
                    && let Some(usage) = self.usage()
                {
                    items.push(VlmStreamItem::Usage(usage));
                    self.usage_sent = true;
                }
            }
            "message_stop" => {
                self.complete = true;
                done = true;
                if !self.usage_sent
                    && let Some(usage) = self.usage()
                {
                    items.push(VlmStreamItem::Usage(usage));
                    self.usage_sent = true;
                }
            }
            "error" => {
                let message = value
                    .pointer("/error/message")
                    .and_then(Value::as_str)
                    .unwrap_or("provider error");
                return Err(anyhow::anyhow!("VLM stream error: {message}"));
            }
            // `ping` and unknown events carry no planner-visible content.
            _ => {}
        }
        Ok(ParseStep { items, done })
    }

    fn finish(&mut self) -> ParseFinish {
        let mut items = take_indexed_tool_calls(&mut self.calls);
        if !self.usage_sent
            && let Some(usage) = self.usage()
        {
            items.push(VlmStreamItem::Usage(usage));
        }
        ParseFinish {
            items,
            complete: self.complete,
        }
    }
}

/// Add a message to an Anthropic conversation, merging adjacent same-role
/// turns; the API expects alternating roles.
fn push_anthropic_message(out: &mut Vec<Value>, role: &str, blocks: Vec<Value>) {
    if blocks.is_empty() {
        return;
    }
    if let Some(last) = out.last_mut()
        && last.get("role").and_then(Value::as_str) == Some(role)
        && let Some(content) = last.get_mut("content").and_then(Value::as_array_mut)
    {
        content.extend(blocks);
        return;
    }
    out.push(serde_json::json!({"role": role, "content": blocks}));
}

/// Convert Pilot's history into `(system, messages)` for Anthropic.
pub(super) fn build_anthropic_messages(
    messages: &[Message],
) -> Result<(Option<String>, Vec<Value>)> {
    let mut system = Vec::new();
    let mut out = Vec::new();
    for message in messages {
        match message.role.as_str() {
            "system" => {
                if let Some(content) = &message.content
                    && !content.is_empty()
                {
                    system.push(content.clone());
                }
            }
            "user" => {
                let mut blocks = Vec::new();
                if let Some(text) = &message.content
                    && !text.is_empty()
                {
                    blocks.push(serde_json::json!({"type": "text", "text": text}));
                }
                if let Some(image) = &message.image_base64 {
                    let media_type =
                        crate::history::image_media_type(image).unwrap_or("image/jpeg");
                    blocks.push(serde_json::json!({
                        "type": "image",
                        "source": {
                            "type": "base64",
                            "media_type": media_type,
                            "data": image,
                        },
                    }));
                }
                push_anthropic_message(&mut out, "user", blocks);
            }
            "assistant" => {
                let mut blocks = Vec::new();
                if let Some(text) = &message.content
                    && !text.is_empty()
                {
                    blocks.push(serde_json::json!({"type": "text", "text": text}));
                }
                for call in message.tool_calls.iter().flatten() {
                    let input = if call.function.arguments.trim().is_empty() {
                        serde_json::json!({})
                    } else {
                        serde_json::from_str::<Value>(&call.function.arguments).with_context(
                            || format!("tool call {} arguments are not JSON", call.id),
                        )?
                    };
                    blocks.push(serde_json::json!({
                        "type": "tool_use",
                        "id": call.id,
                        "name": call.function.name,
                        "input": input,
                    }));
                }
                push_anthropic_message(&mut out, "assistant", blocks);
            }
            "tool" => {
                let block = serde_json::json!({
                    "type": "tool_result",
                    "tool_use_id": message.tool_call_id.clone().unwrap_or_default(),
                    "content": message.content.clone().unwrap_or_default(),
                });
                push_anthropic_message(&mut out, "user", vec![block]);
            }
            other => bail!("unknown message role '{other}'"),
        }
    }
    let system = (!system.is_empty()).then(|| system.join("\n\n"));
    Ok((system, out))
}

/// Tool declarations for Anthropic: `input_schema` instead of `parameters`.
fn build_anthropic_tools(tools: &[ToolDef]) -> Vec<Value> {
    tools
        .iter()
        .map(|tool| {
            serde_json::json!({
                "name": tool.function.name,
                "description": tool.function.description,
                "input_schema": tool.function.parameters,
            })
        })
        .collect()
}

/// Anthropic has no response_format; describe the shape in the system prompt.
fn json_instruction(shape: ReplyShape) -> Option<String> {
    match shape {
        ReplyShape::Text => None,
        ReplyShape::RtdlJsonObject => Some("Return only a JSON object.".to_string()),
        ReplyShape::RtdlEnvelope => Some(format!(
            "Return only a JSON object matching this schema:\n{}",
            rtdl_envelope_schema()
        )),
    }
}
