// SPDX-License-Identifier: MulanPSL-2.0
//! Gemini generateContent request, stream and event parsing.

use super::schema::rtdl_envelope_schema;
use super::stream::{
    ConnectionRetries, EventParser, ParseFinish, ParseStep, SchemaFallback, parse_usage, pump_sse,
    sse_data,
};
use super::*;
use anyhow::{Context, Result, bail};
use robonix_llm_metrics::Call;
use serde_json::Value;
use std::collections::BTreeMap;
use std::time::Duration;
use uuid::Uuid;

impl VlmClient {
    #[allow(clippy::too_many_arguments)]
    pub(super) async fn chat_stream_gemini(
        &self,
        messages: &[Message],
        tools: &[ToolDef],
        _prompt_cache_key: Option<&str>,
        reply_shape: ReplyShape,
        operation: &str,
        open_timeout: Option<Duration>,
        retries: &mut ConnectionRetries<'_>,
    ) -> Result<VlmStream> {
        let (system, contents) = build_gemini_contents(messages)?;
        let mut body = serde_json::json!({"contents": contents});
        if let Some(system) = system {
            body["systemInstruction"] = serde_json::json!({"parts": [{"text": system}]});
        }
        if !tools.is_empty() {
            body["tools"] = serde_json::json!([{
                "functionDeclarations": build_gemini_tools(tools),
            }]);
        }
        if let Some(generation) = gemini_generation_config(reply_shape) {
            body["generationConfig"] = generation;
        }
        let model = self.model.trim_start_matches("models/");
        let url = format!(
            "{}/models/{model}:streamGenerateContent?alt=sse",
            self.api_base
        );
        let (response, call, status, timed_out) = self
            .open_stream(
                &url,
                self.gemini_headers(),
                body,
                operation,
                open_timeout,
                retries,
                SchemaFallback::GeminiSchema,
            )
            .await?;
        Ok(pump_sse(
            response,
            status,
            call,
            Box::new(GeminiParser::default()),
            timed_out,
        ))
    }
    fn gemini_headers(&self) -> Vec<(String, String)> {
        if self.api_key.is_empty() {
            Vec::new()
        } else {
            vec![("x-goog-api-key".to_string(), self.api_key.clone())]
        }
    }
}

/// Gemini generateContent stream chunks.
#[derive(Default)]
pub(super) struct GeminiParser {
    /// Function calls are complete in one chunk, so no accumulation is needed.
    calls: Vec<VlmStreamItem>,
    /// The last chunk named a finish reason.
    complete: bool,
}

impl EventParser for GeminiParser {
    fn push_line(&mut self, line: &str, call: &mut Call) -> Result<ParseStep> {
        let Some(data) = sse_data(line) else {
            return Ok(ParseStep::default());
        };
        let value: Value = serde_json::from_str(data)
            .with_context(|| format!("deserialize Gemini stream chunk: {data}"))?;
        call.observe(&value);
        if let Some(reason) = value
            .pointer("/promptFeedback/blockReason")
            .and_then(Value::as_str)
        {
            return Err(anyhow::anyhow!("VLM request blocked: {reason}"));
        }
        let mut items = Vec::new();
        let mut done = false;
        if let Some(parts) = value
            .pointer("/candidates/0/content/parts")
            .and_then(Value::as_array)
        {
            for part in parts {
                if part.get("thought").and_then(Value::as_bool) == Some(true) {
                    if let Some(text) = part.get("text").and_then(Value::as_str)
                        && !text.is_empty()
                    {
                        items.push(VlmStreamItem::ReasoningDelta(text.to_string()));
                    }
                    continue;
                }
                if let Some(text) = part.get("text").and_then(Value::as_str)
                    && !text.is_empty()
                {
                    items.push(VlmStreamItem::TextDelta(text.to_string()));
                }
                if let Some(call) = part.get("functionCall") {
                    let name = call.get("name").and_then(Value::as_str).unwrap_or_default();
                    let arguments = call
                        .get("args")
                        .map_or_else(|| "{}".to_string(), Value::to_string);
                    self.calls.push(VlmStreamItem::ToolCall(ToolCall {
                        id: Uuid::new_v4().to_string(),
                        kind: "function".to_string(),
                        function: FnCall {
                            name: name.to_string(),
                            arguments,
                        },
                    }));
                }
            }
        }
        if let Some(usage) = parse_usage(&value) {
            items.push(VlmStreamItem::Usage(usage));
        }
        if value
            .pointer("/candidates/0/finishReason")
            .and_then(Value::as_str)
            .is_some()
        {
            self.complete = true;
            done = true;
        }
        Ok(ParseStep { items, done })
    }

    fn finish(&mut self) -> ParseFinish {
        ParseFinish {
            items: std::mem::take(&mut self.calls),
            complete: self.complete,
        }
    }
}

/// Add a turn to a Gemini conversation, merging adjacent same-role turns.
fn push_gemini_content(out: &mut Vec<Value>, role: &str, parts: Vec<Value>) {
    if parts.is_empty() {
        return;
    }
    if let Some(last) = out.last_mut()
        && last.get("role").and_then(Value::as_str) == Some(role)
        && let Some(existing) = last.get_mut("parts").and_then(Value::as_array_mut)
    {
        existing.extend(parts);
        return;
    }
    out.push(serde_json::json!({"role": role, "parts": parts}));
}

/// Convert Pilot's history into `(system, contents)` for Gemini.
pub(super) fn build_gemini_contents(messages: &[Message]) -> Result<(Option<String>, Vec<Value>)> {
    let mut names: BTreeMap<String, String> = BTreeMap::new();
    for message in messages {
        if message.role == "assistant" {
            for call in message.tool_calls.iter().flatten() {
                names.insert(call.id.clone(), call.function.name.clone());
            }
        }
    }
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
                let mut parts = Vec::new();
                if let Some(text) = &message.content
                    && !text.is_empty()
                {
                    parts.push(serde_json::json!({"text": text}));
                }
                if let Some(image) = &message.image_base64 {
                    let media_type =
                        crate::history::image_media_type(image).unwrap_or("image/jpeg");
                    parts.push(serde_json::json!({
                        "inlineData": {"mimeType": media_type, "data": image},
                    }));
                }
                push_gemini_content(&mut out, "user", parts);
            }
            "assistant" => {
                let mut parts = Vec::new();
                if let Some(text) = &message.content
                    && !text.is_empty()
                {
                    parts.push(serde_json::json!({"text": text}));
                }
                for call in message.tool_calls.iter().flatten() {
                    let args = if call.function.arguments.trim().is_empty() {
                        serde_json::json!({})
                    } else {
                        serde_json::from_str::<Value>(&call.function.arguments).with_context(
                            || format!("tool call {} arguments are not JSON", call.id),
                        )?
                    };
                    parts.push(serde_json::json!({
                        "functionCall": {"name": call.function.name, "args": args},
                    }));
                }
                push_gemini_content(&mut out, "model", parts);
            }
            "tool" => {
                let id = message.tool_call_id.clone().unwrap_or_default();
                let name = names
                    .get(&id)
                    .with_context(|| format!("tool result references unknown tool call {id}"))?;
                let content = message.content.clone().unwrap_or_default();
                let response = serde_json::from_str::<Value>(&content)
                    .unwrap_or_else(|_| serde_json::json!({"content": content}));
                let block = serde_json::json!({
                    "functionResponse": {"name": name, "response": response},
                });
                push_gemini_content(&mut out, "user", vec![block]);
            }
            other => bail!("unknown message role '{other}'"),
        }
    }
    let system = (!system.is_empty()).then(|| system.join("\n\n"));
    Ok((system, out))
}

/// Tool declarations for Gemini: one `functionDeclarations` list.
fn build_gemini_tools(tools: &[ToolDef]) -> Vec<Value> {
    tools
        .iter()
        .map(|tool| {
            serde_json::json!({
                "name": tool.function.name,
                "description": tool.function.description,
                "parameters": sanitize_gemini_schema(tool.function.parameters.clone()),
            })
        })
        .collect()
}

/// Gemini's responseSchema rejects several standard JSON Schema keywords.
fn sanitize_gemini_schema(value: Value) -> Value {
    match value {
        Value::Object(map) => Value::Object(
            map.into_iter()
                .filter(|(key, _)| {
                    !matches!(
                        key.as_str(),
                        "$schema"
                            | "additionalProperties"
                            | "strict"
                            | "title"
                            | "default"
                            | "examples"
                    )
                })
                .map(|(key, value)| (key, sanitize_gemini_schema(value)))
                .collect(),
        ),
        Value::Array(values) => {
            Value::Array(values.into_iter().map(sanitize_gemini_schema).collect())
        }
        other => other,
    }
}

/// Gemini's generationConfig for a reply shape.
fn gemini_generation_config(shape: ReplyShape) -> Option<Value> {
    match shape {
        ReplyShape::Text => None,
        ReplyShape::RtdlJsonObject => Some(serde_json::json!({
            "responseMimeType": "application/json",
        })),
        ReplyShape::RtdlEnvelope => Some(serde_json::json!({
            "responseMimeType": "application/json",
            "responseSchema": sanitize_gemini_schema(rtdl_envelope_schema()),
        })),
    }
}
