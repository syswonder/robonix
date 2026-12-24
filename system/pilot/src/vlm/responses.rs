// SPDX-License-Identifier: MulanPSL-2.0
//! OpenAI Responses request, stream and event parsing.

use super::schema::rtdl_envelope_schema;
use super::stream::{
    AccumulatedToolCall, ConnectionRetries, EventParser, ParseFinish, ParseStep, SchemaFallback,
    parse_usage, pump_sse, sse_data,
};
use super::*;
use anyhow::{Context, Result, bail};
use robonix_llm_metrics::Call;
use serde_json::Value;
use std::collections::BTreeMap;
use std::time::Duration;

impl VlmClient {
    #[allow(clippy::too_many_arguments)]
    pub(super) async fn chat_stream_openai_responses(
        &self,
        messages: &[Message],
        tools: &[ToolDef],
        prompt_cache_key: Option<&str>,
        reply_shape: ReplyShape,
        operation: &str,
        open_timeout: Option<Duration>,
        retries: &mut ConnectionRetries<'_>,
    ) -> Result<VlmStream> {
        let (instructions, input) = build_responses_input(messages)?;
        let mut body = serde_json::json!({
            "model": self.model,
            "input": input,
            "store": false,
            "stream": true,
        });
        if let Some(instructions) = instructions {
            body["instructions"] = Value::String(instructions);
        }
        if !tools.is_empty() {
            body["tools"] = Value::Array(build_responses_tools(tools));
        }
        if let Some(format) = responses_text_format(reply_shape) {
            body["text"] = format;
        }
        if let Some(effort) = &self.reasoning_effort {
            body["reasoning"] = serde_json::json!({"effort": effort});
        }
        if let Some(key) = prompt_cache_key {
            body["prompt_cache_key"] = Value::String(key.to_string());
        }
        let url = format!("{}/responses", self.api_base);
        let (response, call, status, timed_out) = self
            .open_stream(
                &url,
                self.bearer_headers(),
                body,
                operation,
                open_timeout,
                retries,
                SchemaFallback::ResponsesText,
            )
            .await?;
        Ok(pump_sse(
            response,
            status,
            call,
            Box::new(ResponsesParser::default()),
            timed_out,
        ))
    }
    fn bearer_headers(&self) -> Vec<(String, String)> {
        if self.api_key.is_empty() {
            Vec::new()
        } else {
            vec![(
                "Authorization".to_string(),
                format!("Bearer {}", self.api_key),
            )]
        }
    }
}

/// Convert accumulated function calls into planner items.
fn take_tool_calls(calls: &mut BTreeMap<String, AccumulatedToolCall>) -> Vec<VlmStreamItem> {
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

/// OpenAI Responses stream events.
#[derive(Default)]
pub(super) struct ResponsesParser {
    /// Function calls by Responses output-item id.
    calls: BTreeMap<String, AccumulatedToolCall>,
    /// `response.completed` or `response.incomplete` arrived.
    complete: bool,
}

impl EventParser for ResponsesParser {
    fn push_line(&mut self, line: &str, call: &mut Call) -> Result<ParseStep> {
        let Some(data) = sse_data(line) else {
            return Ok(ParseStep::default());
        };
        if data == "[DONE]" {
            self.complete = true;
            return Ok(ParseStep {
                items: Vec::new(),
                done: true,
            });
        }
        let value: Value = serde_json::from_str(data)
            .with_context(|| format!("deserialize Responses stream chunk: {data}"))?;
        call.observe(&value);
        let mut items = Vec::new();
        let mut done = false;
        match value
            .get("type")
            .and_then(Value::as_str)
            .unwrap_or_default()
        {
            "response.output_text.delta" => {
                if let Some(delta) = value.get("delta").and_then(Value::as_str)
                    && !delta.is_empty()
                {
                    items.push(VlmStreamItem::TextDelta(delta.to_string()));
                }
            }
            "response.reasoning_summary_text.delta" | "response.reasoning_text.delta" => {
                if let Some(delta) = value.get("delta").and_then(Value::as_str)
                    && !delta.is_empty()
                {
                    items.push(VlmStreamItem::ReasoningDelta(delta.to_string()));
                }
            }
            "response.output_item.added" | "response.output_item.done" => {
                if let Some(item) = value.get("item")
                    && item.get("type").and_then(Value::as_str) == Some("function_call")
                {
                    let item_id = item
                        .get("id")
                        .and_then(Value::as_str)
                        .or_else(|| item.get("call_id").and_then(Value::as_str))
                        .unwrap_or_default();
                    let entry = self.calls.entry(item_id.to_string()).or_default();
                    entry.id = item
                        .get("call_id")
                        .and_then(Value::as_str)
                        .unwrap_or_default()
                        .to_string();
                    entry.name = item
                        .get("name")
                        .and_then(Value::as_str)
                        .unwrap_or_default()
                        .to_string();
                    if let Some(arguments) = item.get("arguments").and_then(Value::as_str) {
                        entry.arguments = arguments.to_string();
                    }
                }
            }
            "response.function_call_arguments.delta" => {
                if let (Some(item_id), Some(delta)) = (
                    value.get("item_id").and_then(Value::as_str),
                    value.get("delta").and_then(Value::as_str),
                ) {
                    self.calls
                        .entry(item_id.to_string())
                        .or_default()
                        .arguments
                        .push_str(delta);
                }
            }
            "response.function_call_arguments.done" => {
                if let (Some(item_id), Some(arguments)) = (
                    value.get("item_id").and_then(Value::as_str),
                    value.get("arguments").and_then(Value::as_str),
                ) {
                    self.calls.entry(item_id.to_string()).or_default().arguments =
                        arguments.to_string();
                }
            }
            "response.completed" => {
                self.complete = true;
                done = true;
            }
            "response.incomplete" => {
                let reason = value
                    .pointer("/response/incomplete_details/reason")
                    .and_then(Value::as_str)
                    .unwrap_or("unknown");
                return Err(anyhow::anyhow!("VLM response incomplete: {reason}"));
            }
            "response.failed" => {
                let message = value
                    .pointer("/response/error/message")
                    .and_then(Value::as_str)
                    .unwrap_or("response failed");
                return Err(anyhow::anyhow!("VLM response failed: {message}"));
            }
            "error" => {
                let message = value
                    .pointer("/error/message")
                    .and_then(Value::as_str)
                    .unwrap_or("provider error");
                return Err(anyhow::anyhow!("VLM stream error: {message}"));
            }
            _ => {}
        }
        if let Some(usage) = parse_usage(&value) {
            items.push(VlmStreamItem::Usage(usage));
        }
        Ok(ParseStep { items, done })
    }

    fn finish(&mut self) -> ParseFinish {
        ParseFinish {
            items: take_tool_calls(&mut self.calls),
            complete: self.complete,
        }
    }
}

/// Convert Pilot's history into `(instructions, input items)` for Responses.
pub(super) fn build_responses_input(messages: &[Message]) -> Result<(Option<String>, Vec<Value>)> {
    let mut instructions = Vec::new();
    let mut input = Vec::new();
    for message in messages {
        match message.role.as_str() {
            "system" => {
                if let Some(content) = &message.content
                    && !content.is_empty()
                {
                    instructions.push(content.clone());
                }
            }
            "user" => {
                let mut content = Vec::new();
                if let Some(text) = &message.content
                    && !text.is_empty()
                {
                    content.push(serde_json::json!({"type": "input_text", "text": text}));
                }
                if let Some(image) = &message.image_base64 {
                    let media_type =
                        crate::history::image_media_type(image).unwrap_or("image/jpeg");
                    content.push(serde_json::json!({
                        "type": "input_image",
                        "image_url": format!("data:{media_type};base64,{image}"),
                    }));
                }
                input.push(serde_json::json!({"role": "user", "content": content}));
            }
            "assistant" => {
                if let Some(content) = &message.content
                    && !content.is_empty()
                {
                    // Responses accepts a string for an assistant input
                    // message; `output_text` belongs to output items.
                    input.push(serde_json::json!({
                        "role": "assistant",
                        "content": content,
                    }));
                }
                for call in message.tool_calls.iter().flatten() {
                    input.push(serde_json::json!({
                        "type": "function_call",
                        "call_id": call.id,
                        "name": call.function.name,
                        "arguments": call.function.arguments,
                    }));
                }
            }
            "tool" => {
                input.push(serde_json::json!({
                    "type": "function_call_output",
                    "call_id": message.tool_call_id.clone().unwrap_or_default(),
                    "output": message.content.clone().unwrap_or_default(),
                }));
            }
            other => bail!("unknown message role '{other}'"),
        }
    }
    let instructions = (!instructions.is_empty()).then(|| instructions.join("\n\n"));
    Ok((instructions, input))
}

/// Tool declarations for Responses: flat function tools.
fn build_responses_tools(tools: &[ToolDef]) -> Vec<Value> {
    tools
        .iter()
        .map(|tool| {
            serde_json::json!({
                "type": "function",
                "name": tool.function.name,
                "description": tool.function.description,
                "parameters": tool.function.parameters,
            })
        })
        .collect()
}

/// Responses' `text.format` for a reply shape.
fn responses_text_format(shape: ReplyShape) -> Option<Value> {
    match shape {
        ReplyShape::Text => None,
        ReplyShape::RtdlEnvelope => Some(serde_json::json!({
            "format": {
                "type": "json_schema",
                "name": "rtdl_envelope",
                "schema": rtdl_envelope_schema(),
                "strict": false,
            },
        })),
        ReplyShape::RtdlJsonObject => Some(serde_json::json!({
            "format": {"type": "json_object"},
        })),
    }
}
