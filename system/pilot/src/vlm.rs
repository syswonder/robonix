// SPDX-License-Identifier: MulanPSL-2.0
// Author: wheatfox <wheatfox17@icloud.com>
//
// Embedded OpenAI-compatible chat-completions client.
// TODO: maybe we will support Google/Anthropic/etc. in the future :D
use crate::config::VlmConfig;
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
use futures_util::stream::{Stream, StreamExt};
use robonix_llm_metrics::{Call, Status, Usage};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::collections::BTreeMap;
use std::path::PathBuf;
use std::pin::Pin;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::task::{Context as TaskContext, Poll};
use std::time::Duration;
use uuid::Uuid;

mod diagnostics;

const MAX_CONNECTION_RETRIES: usize = 4;
const MAX_STREAM_RETRIES: usize = 5;

/// Keep separate retry budgets for opening and streaming a planning step.
pub(crate) struct ConnectionRetries<'a> {
    /// Retries already scheduled for the current planning step.
    pub used: usize,
    pub stream_used: usize,
    /// Send only safe, client-facing messages to the active session.
    pub report: &'a (dyn Fn(String) + Sync),
}

impl ConnectionRetries<'_> {
    pub(crate) async fn wait(&mut self, reason: &str, delay: Option<Duration>) -> bool {
        Self::schedule(
            &mut self.used,
            MAX_CONNECTION_RETRIES,
            self.report,
            reason,
            delay,
        )
        .await
    }

    pub(crate) async fn reconnect(&mut self, reason: &str) -> bool {
        Self::schedule(
            &mut self.stream_used,
            MAX_STREAM_RETRIES,
            self.report,
            reason,
            None,
        )
        .await
    }

    async fn schedule(
        used: &mut usize,
        limit: usize,
        report: &(dyn Fn(String) + Sync),
        reason: &str,
        delay: Option<Duration>,
    ) -> bool {
        if *used >= limit {
            return false;
        }
        // Spread concurrent robots over a short window without retrying before
        // a provider's Retry-After. Never change the minimum wait.
        let delay = delay.unwrap_or_else(|| backoff(*used))
            + Duration::from_millis((Uuid::new_v4().as_u128() % 500) as u64);
        *used += 1;
        let message = format!("{reason}. Retry {used}/{limit} in {}s.", delay.as_secs());
        robonix_scribe::warn!("[pilot/vlm] {message}");
        report(message);
        tokio::time::sleep(delay).await;
        true
    }
}

/// Compatibility fallback is only safe when a client-error response names an
/// optional field that Pilot added. Unrelated 4xx responses must retain their
/// original diagnosis instead of being retried with a misleading warning.
/// Typed error returned when an upstream model rejects a request because
/// the prompt exceeds its context window. Pilot catches this and runs
/// emergency compaction before retrying instead of aborting the turn.
#[derive(Debug, Clone)]
pub struct ContextLengthExceededError {
    pub detail: String,
}

impl std::fmt::Display for ContextLengthExceededError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "VLM context length exceeded: {}", self.detail)
    }
}

impl std::error::Error for ContextLengthExceededError {}

pub(crate) fn is_context_length_error(status: reqwest::StatusCode, body: &str) -> bool {
    if !matches!(status.as_u16(), 400 | 413 | 422) {
        return false;
    }
    let lower = body.to_ascii_lowercase();
    [
        "context_length_exceeded",
        "maximum context length",
        "context window",
        "too many tokens",
        "prompt is too long",
        "input is too long",
        "exceeds the maximum",
        "token limit",
        "reduce the length of the messages",
    ]
    .iter()
    .any(|needle| lower.contains(needle))
}

fn rejects_optional_request_fields(status: reqwest::StatusCode, body: &str) -> bool {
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
        "reasoning_effort",
        "temperature",
        "max_tokens",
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
fn downgrade_response_format(body: &mut Value) -> Option<&'static str> {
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

fn open_retry_delay(
    status: reqwest::StatusCode,
    retry_after: Option<&str>,
    retry_index: usize,
) -> Option<Duration> {
    if retry_index >= MAX_CONNECTION_RETRIES
        || !(matches!(
            status.as_u16(),
            408 | 429 | 500 | 502 | 503 | 504 | 520..=524 | 529
        ))
    {
        return None;
    }
    let server_seconds = retry_after
        .and_then(|value| value.trim().parse::<u64>().ok())
        .map(|seconds| seconds.max(1));
    if server_seconds.is_some_and(|seconds| seconds > 300) {
        return None;
    }
    Some(server_seconds.map_or_else(|| backoff(retry_index), Duration::from_secs))
}

fn backoff(retry_index: usize) -> Duration {
    Duration::from_secs(1 << retry_index)
}

/// HTTP client for a link that can stall: a dead connection must fail early
/// enough to retry on a new one before the request's own time limit.
fn http_client() -> reqwest::Client {
    reqwest::Client::builder()
        .connect_timeout(Duration::from_secs(10))
        .http2_keep_alive_interval(Duration::from_secs(5))
        .http2_keep_alive_timeout(Duration::from_secs(20))
        .build()
        .expect("build the VLM HTTP client")
}

/// One message in an OpenAI Chat Completions conversation.
/// Spec: https://platform.openai.com/docs/api-reference/chat/create#chat/create-messages
///
/// One struct, four roles (`system` / `user` / `assistant` / `tool`); each
/// role uses a different subset of the optional fields. `skip_serializing_if`
/// on every Option prunes irrelevant fields at serialization, so the wire
/// JSON for each role only carries what OpenAI expects:
///
///   system    → role + content
///   user      → role + content (+ optional `name` for multi-user)
///   assistant → role + content (may be null when only tool_calls are emitted)
///                              + optional tool_calls[]
///   tool      → role + content + tool_call_id (must match an id in the
///                                              preceding assistant.tool_calls)
///
/// We use a flat struct with optional fields rather than a tagged enum because
/// the planner does a lot of generic Vec<Message> manipulation (trim, sanitize,
/// sliding-window slicing) that's awkward to express through `match` on every
/// access. Type-safety for "tool messages must have tool_call_id" is delegated
/// to runtime checks (`history::sanitize_for_vlm`) and the OpenAI server's
/// own validation.
///
/// `image_base64` is a robonix-side simplification, NOT part of the OpenAI
/// wire format. Callers set it on a `user` message; `build_openai_messages`
/// in this file repackages content + image into OpenAI's multimodal `content`
/// array (`[{type:"text",...}, {type:"image_url",...}]`) at request time.
#[derive(Serialize, Deserialize, Clone)]
pub struct Message {
    /// "system" / "user" / "assistant" / "tool". Determines which other
    /// fields are meaningful; OpenAI rejects mismatched combinations.
    pub role: String,

    /// Optional sender name. Used by `user`/`assistant` for multi-user
    /// disambiguation; rare in practice. Robonix doesn't set it today.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub name: Option<String>,

    /// Message text. Always present except on `assistant` messages whose
    /// only output is tool calls (then None / null on the wire).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub content: Option<String>,

    /// Tool calls the LLM decided to make. Present only on `assistant`
    /// messages. Each entry carries id + function.{name, arguments};
    /// the corresponding `tool` message links back via `tool_call_id`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tool_calls: Option<Vec<ToolCall>>,

    /// Correlates a `tool` result back to the `assistant.tool_calls[].id`
    /// that produced it. Required on `tool` messages; absent on others.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tool_call_id: Option<String>,

    /// Inline image attached to a `user` message (base64-encoded JPEG
    /// bytes). Robonix-only field; rewritten into OpenAI's multimodal
    /// content array at serialize time by `build_openai_messages`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub image_base64: Option<String>,
}

#[derive(Serialize, Deserialize, Clone)]
pub struct ToolCall {
    pub id: String,
    #[serde(rename = "type")]
    pub kind: String,
    pub function: FnCall,
}

#[derive(Serialize, Deserialize, Clone)]
pub struct FnCall {
    pub name: String,
    pub arguments: String,
}

#[derive(Serialize, Clone)]
pub struct ToolDef {
    #[serde(rename = "type")]
    kind: String,
    function: FnDef,
}

#[derive(Serialize, Clone)]
struct FnDef {
    name: String,
    description: String,
    parameters: Value,
}

impl Message {
    pub fn system(content: &str) -> Self {
        Self {
            role: "system".into(),
            name: None,
            content: Some(content.into()),
            tool_calls: None,
            tool_call_id: None,
            image_base64: None,
        }
    }
    pub fn user(content: &str) -> Self {
        Self {
            role: "user".into(),
            name: None,
            content: Some(content.into()),
            tool_calls: None,
            tool_call_id: None,
            image_base64: None,
        }
    }
    pub fn user_with_image(content: &str, image_base64: String) -> Self {
        Self {
            role: "user".into(),
            name: None,
            content: Some(content.into()),
            tool_calls: None,
            tool_call_id: None,
            image_base64: Some(image_base64),
        }
    }
    pub fn assistant(content: &str) -> Self {
        Self {
            role: "assistant".into(),
            name: None,
            content: Some(content.into()),
            tool_calls: None,
            tool_call_id: None,
            image_base64: None,
        }
    }
    pub fn tool_result(id: &str, content: &str) -> Self {
        Self {
            role: "tool".into(),
            name: None,
            content: Some(content.into()),
            tool_calls: None,
            tool_call_id: Some(id.into()),
            image_base64: None,
        }
    }
}

/// Item yielded by the chat completion stream. `planner.rs` matches on this
/// enum to drive token streaming, tool dispatch, and finish handling.
pub enum VlmStreamItem {
    TextDelta(String),
    /// A reasoning model's thinking, streamed before any answer. Carried so
    /// the planner can see that the stream is alive: the bytes themselves are
    /// never added to the reply and never sent back to the provider, which is
    /// what the OpenAI-compatible `reasoning_content` convention expects.
    ReasoningDelta(String),
    ToolCall(ToolCall),
    /// Provider-reported usage for the complete streamed request. OpenAI sends
    /// it in a final choice-less chunk when `include_usage` is supported.
    Usage(VlmUsage),
    /// An SSE heartbeat carries no model output.
    KeepAlive,
    /// Only expose known finish reasons to logs.
    Finish(&'static str),
    /// The connection ended without a finish marker, so the reply may be partial.
    CutOff,
    /// The upstream terminated with `finish_reason == "length"` (output token budget exhausted).
    LengthTruncated,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct VlmUsage {
    pub prompt_tokens: u64,
    pub completion_tokens: u64,
    pub cached_tokens: Option<u64>,
    /// The model that answered, as the response names it. Behind a relay this
    /// is the model actually used, which the configured name does not say.
    pub model: Option<String>,
}

/// A context-window limit discovered for the configured deployment.
///
/// OpenAI-compatible `/models` metadata is optional and proxies frequently do
/// not expose it. Callers must distinguish an explicit deployment declaration
/// from a metadata probe and from an unknown limit; treating a guessed number
/// as a provider guarantee would make compaction unsafe.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ContextWindowInfo {
    pub tokens: Option<usize>,
    pub source: &'static str,
    /// Provider model id selected by an exact or canonical list match.
    pub matched_model_id: Option<String>,
}

fn context_window_from_metadata(value: &Value) -> Option<usize> {
    let tokens_at = |candidate: &Value| {
        [
            "context_window",
            "context_length",
            "max_context_length",
            "input_token_limit",
        ]
        .iter()
        .find_map(|field| candidate.get(*field).and_then(Value::as_u64))
        .and_then(|tokens| usize::try_from(tokens).ok())
        .filter(|tokens| *tokens > 0)
    };
    tokens_at(value).or_else(|| {
        ["data", "model", "capabilities"]
            .iter()
            .filter_map(|field| value.get(*field))
            .find_map(tokens_at)
    })
}

#[derive(Debug, PartialEq, Eq)]
struct ModelListContextMatch {
    tokens: usize,
    matched_model_id: String,
    canonical: bool,
}

/// Middleboxes commonly namespace a provider model (`openai/gpt-5.6-terra`)
/// while deployment configuration names only the model (`gpt-5.6-terra`).
/// Canonicalization removes one namespace and normalizes separators; it never
/// removes dates/version suffixes, which could hide a capacity change.
fn canonical_model_name(model: &str) -> String {
    model
        .trim()
        .rsplit(['/', ':'])
        .next()
        .unwrap_or_default()
        .to_ascii_lowercase()
        .replace('_', "-")
}

fn context_window_match_from_model_list(
    value: &Value,
    model: &str,
) -> Option<ModelListContextMatch> {
    let models = value.get("data")?.as_array()?;
    let match_entry = |candidate: &Value, canonical: bool| {
        Some(ModelListContextMatch {
            tokens: context_window_from_metadata(candidate)?,
            matched_model_id: candidate.get("id")?.as_str()?.to_string(),
            canonical,
        })
    };
    if let Some(exact) = models
        .iter()
        .find(|candidate| candidate.get("id").and_then(Value::as_str) == Some(model))
        .and_then(|candidate| match_entry(candidate, false))
    {
        return Some(exact);
    }
    let canonical = canonical_model_name(model);
    let mut matches = models.iter().filter_map(|candidate| {
        (candidate
            .get("id")
            .and_then(Value::as_str)
            .is_some_and(|id| canonical_model_name(id) == canonical))
        .then(|| match_entry(candidate, true))
        .flatten()
    });
    let first = matches.next()?;
    matches.next().is_none().then_some(first)
}

/// Direct HTTP client for an OpenAI-compatible chat-completions endpoint.
/// Cheap to clone — `async_openai::Client` wraps a `reqwest::Client` (an
/// `Arc<...>` internally). No mutex needed when sharing across tasks.
#[derive(Clone)]
pub struct VlmClient {
    inner: reqwest::Client,
    api_base: String,
    api_key: String,
    model: String,
    /// Optional reasoning effort forwarded to the configured model API.
    reasoning_effort: Option<String>,
    /// Optional sampling temperature override.
    temperature: Option<f32>,
    /// Optional completion token cap override.
    max_tokens: Option<u32>,
    configured_context_window_tokens: Option<usize>,
    /// One routing key for the lifetime of this Pilot process. A per-task key
    /// would defeat reuse between independent tasks with the same standing
    /// prompt. It is opaque and is not derived from a user/session id.
    prompt_cache_key: String,
    /// Where each request's usage record goes; `None` records nothing.
    metrics_dir: Option<PathBuf>,
}

/// Items of one streamed completion, as returned by [`VlmClient::chat_stream`].
///
/// Dropping it abandons the request. [`VlmStream::mark_timed_out`] first
/// tells the usage record that the caller gave up because the stream went
/// idle, which is otherwise indistinguishable from a cancellation.
pub struct VlmStream {
    monitor: Arc<diagnostics::Monitor>,
    /// Items forwarded by the task reading the upstream reply.
    items: tokio_stream::wrappers::ReceiverStream<Result<VlmStreamItem>>,
    /// Set by the caller before dropping a stream it timed out.
    timed_out: Arc<AtomicBool>,
}

impl VlmStream {
    pub(crate) fn snapshot(&self, text: &str) -> diagnostics::Snapshot {
        self.monitor.snapshot(text)
    }

    /// Record the request as `timeout` rather than `cancelled` once dropped.
    pub fn mark_timed_out(&self) {
        self.timed_out.store(true, Ordering::Release);
    }
}

impl Stream for VlmStream {
    type Item = Result<VlmStreamItem>;

    fn poll_next(mut self: Pin<&mut Self>, cx: &mut TaskContext<'_>) -> Poll<Option<Self::Item>> {
        Pin::new(&mut self.items).poll_next(cx)
    }
}

/// What the caller wants back from one completion.
///
/// A request for `JsonObject` is not free: the OpenAI chat API rejects it
/// unless the messages themselves mention JSON, so a prompt that asks for
/// prose must not carry it. Making the shape explicit per call keeps a
/// summarisation request from inheriting the planner's structured-output mode.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ReplyShape {
    /// Free text. The caller reads the content as prose.
    Text,
    /// The RTDL envelope, described to the provider as a JSON schema so the
    /// shape is carried by the request rather than only by prose in the prompt.
    RtdlEnvelope,
    /// The RTDL envelope asked for as any JSON object, for a provider that
    /// returned empty or malformed JSON.
    RtdlJsonObject,
}

/// The RTDL envelope as a JSON schema.
///
/// Deliberately not `strict`. Strict structured output requires every object in
/// the schema to close with `additionalProperties: false`, and an RTDL `do`
/// node's `args` is open by construction: its keys come from the called
/// capability's own contract, which differs per capability. Closing it would
/// mean flattening `args` into a JSON string, which is the opaque-blob shape
/// that costs a contract its type surface. The schema therefore guides the
/// model; admission stays with Pilot's own validator, which resolves every call
/// against the catalog before a plan is dispatched.
fn rtdl_envelope_schema() -> Value {
    let node = serde_json::json!({
        "type": "object",
        "properties": {
            "op": {"type": "string", "enum": ["sequence", "parallel", "do", "if", "repeat", "while"]},
            "op_id": {"type": "integer"},
            "description": {"type": "string"},
            "cap": {"type": "string"},
            "args": {"type": "object"},
            "bind": {"type": "string", "minLength": 1},
            "condition": {"type": ["object", "boolean"]},
            "then": {"$ref": "#/$defs/node"},
            "else": {"$ref": "#/$defs/node"},
            "body": {"$ref": "#/$defs/node"},
            "count": {"type": "integer", "minimum": 0, "maximum": 10000},
            "max_iterations": {"type": "integer", "minimum": 1, "maximum": 10000},
            "children": {"type": "array", "items": {"$ref": "#/$defs/node"}},
        },
        "required": ["op", "op_id", "description"],
    });
    // A plan-control meta op replaces the whole tree rather than sitting inside
    // one, and carries none of a node's fields. Leaving it out of the schema
    // would tell the model that cancelling a running plan is malformed.
    //
    // One alternative per op, requiring exactly the fields `parse_meta_plan_op`
    // requires: a schema that asks for less than the parser wants steers a
    // guided model into rejected rounds.
    //
    // `anyOf`, not `oneOf`. Each alternative pins `op` to a one-value enum, so
    // at most one can match and the two keywords accept the same set — but
    // `anyOf` is the one structured-output backends implement (the outer `rtdl`
    // alternative already uses it). On vLLM `oneOf` only worked because
    // xgrammar reads it as `anyOf`. Adding an alternative that does not pin
    // `op` would break the equivalence, and with it this reasoning.
    //
    // An identifier is the same identifier whether JSON spells it 1 or "1", and
    // the parser stringifies either form.
    let identifier = || serde_json::json!({"type": ["string", "integer"]});
    let meta = serde_json::json!({
        "anyOf": [
            {
                "type": "object",
                "properties": {
                    "op": {"type": "string", "enum": ["cancel_plan"]},
                    "plan_id": identifier(),
                    "wait_ms": {"type": "integer"},
                },
                "required": ["op", "plan_id"],
            },
            {
                "type": "object",
                "properties": {
                    "op": {"type": "string", "enum": ["cancel_all"]},
                    "wait_ms": {"type": "integer"},
                },
                "required": ["op"],
            },
        ],
    });
    // Properties in the order a reply should give them, which `preserve_order`
    // keeps on the wire: what dispatch needs (`message_updates`,
    // `rtdl_parent_task_id`) before `rtdl`, so a streaming planner knows a tree's
    // task when the tree starts,
    // and `task_updates`, which need to know what was dispatched, after it.
    // No goal is copied from the user: Pilot keeps the user's words, and
    // `goal` is the model's own statement, so it has no length cap to match.
    let task_ref = || serde_json::json!({"type": ["string", "integer"]});
    serde_json::json!({
        "type": "object",
        "properties": {
            "content": {"type": "string"},
            "message_updates": {
                "type": "array",
                "items": {
                    "type": "object",
                    "properties": {"message_id": identifier(), "parent_task_id": task_ref()},
                    "required": ["message_id", "parent_task_id"],
                },
            },
            "rtdl_parent_task_id": {"type": ["string", "integer", "null"]},
            "rtdl_description": {"type": "string"},
            "rtdl": {"anyOf": [{"$ref": "#/$defs/node"}, {"$ref": "#/$defs/meta"}]},
            "task_updates": {
                "type": "array",
                "items": {
                    "type": "object",
                    "properties": {
                        "task_id": task_ref(),
                        "goal": {"type": "string"},
                        "success_criterion": {"type": "string"},
                        "status": {"type": "string", "enum": ["in_progress", "done", "failed", "superseded"]},
                        "status_reason": {"type": "string"},
                    },
                    "required": ["task_id"],
                },
            },
        },
        "required": ["content", "message_updates", "rtdl_parent_task_id", "rtdl_description", "rtdl", "task_updates"],
        "$defs": {"node": node, "meta": meta},
    })
}

/// Claude caches a prompt only up to an explicit `cache_control` breakpoint.
/// Mark the system prompt and the two newest messages: the newest is the
/// per-round context, which is not kept in history, so the one before it is
/// the prefix the next round shares.
fn add_claude_cache_breakpoints(model: &str, body: &mut Value) {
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
fn response_format_for(shape: ReplyShape) -> Option<ResponseFormat> {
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
    pub fn new(cfg: &VlmConfig) -> Self {
        Self {
            inner: http_client(),
            api_base: cfg.upstream.trim_end_matches('/').to_string(),
            api_key: cfg.api_key.clone(),
            model: cfg.model.clone(),
            reasoning_effort: cfg.reasoning_effort.clone(),
            temperature: None,
            max_tokens: None,
            configured_context_window_tokens: cfg.context_window_tokens,
            prompt_cache_key: Uuid::new_v4().simple().to_string(),
            metrics_dir: robonix_llm_metrics::directory_from_env(),
        }
    }

    /// Stable cache-routing key for this running Pilot deployment. It spans
    /// task/session boundaries so unchanged prefixes keep a consistent route
    /// until a restart or provider cache expiry.
    pub fn prompt_cache_key(&self) -> &str {
        &self.prompt_cache_key
    }

    /// Return the configured model identifier sent to the upstream API.
    pub fn model(&self) -> &str {
        &self.model
    }

    pub(crate) fn queue_deadline(&self, now: tokio::time::Instant) -> Option<tokio::time::Instant> {
        reqwest::Url::parse(&self.api_base)
            .is_ok_and(|url| url.scheme() == "https" && url.host_str() == Some("api.deepseek.com"))
            .then(|| now + Duration::from_secs(600))
    }

    /// Return the configured reasoning effort, if any.
    pub fn reasoning_effort(&self) -> Option<&str> {
        self.reasoning_effort.as_deref()
    }

    /// Return the configured temperature override, if any.
    pub fn temperature(&self) -> Option<f32> {
        self.temperature
    }

    /// Return the configured max_tokens override, if any.
    pub fn max_tokens(&self) -> Option<u32> {
        self.max_tokens
    }

    /// Clone this client with an overridden per-turn reasoning effort.
    pub fn with_reasoning_effort(&self, reasoning_effort: Option<String>) -> Self {
        let mut next = self.clone();
        next.reasoning_effort = reasoning_effort.filter(|s| !s.trim().is_empty());
        next
    }

    /// Clone this client with optional runtime overrides.
    pub fn with_overrides(
        &self,
        reasoning_effort: Option<Option<String>>,
        temperature: Option<Option<f32>>,
        max_tokens: Option<Option<u32>>,
    ) -> Self {
        let mut next = self.clone();
        if let Some(effort) = reasoning_effort {
            next.reasoning_effort = effort.filter(|s| !s.trim().is_empty());
        }
        if let Some(temp) = temperature {
            next.temperature = temp.filter(|v| v.is_finite() && (0.0..=2.0).contains(v));
        }
        if let Some(limit) = max_tokens {
            next.max_tokens = limit.filter(|&v| (256..=131_072).contains(&v));
        }
        next
    }

    /// Resolve the usable context-window limit at process start.
    ///
    /// A deployment setting is authoritative. Then prefer provider metadata,
    /// then an extension on the provider's model list. Unknown starts without
    /// pre-emptive compaction rather than compacting against a guess.
    pub async fn context_window_info(&self) -> ContextWindowInfo {
        if let Some(tokens) = self.configured_context_window_tokens {
            return ContextWindowInfo {
                tokens: Some(tokens),
                source: "deployment_config",
                matched_model_id: None,
            };
        }

        let Ok(list_url) = reqwest::Url::parse(&format!("{}/models", self.api_base)) else {
            return ContextWindowInfo {
                tokens: None,
                source: "unavailable",
                matched_model_id: None,
            };
        };
        let mut detail_url = list_url.clone();
        let detail_url_ok = match detail_url.path_segments_mut() {
            Ok(mut segments) => {
                segments.push(&self.model);
                true
            }
            Err(_) => false,
        };
        if detail_url_ok
            && let Some(tokens) = self
                .get_model_metadata(detail_url)
                .await
                .as_ref()
                .and_then(context_window_from_metadata)
        {
            return ContextWindowInfo {
                tokens: Some(tokens),
                source: "provider_model_metadata",
                matched_model_id: None,
            };
        }
        if let Some(matched) = self
            .get_model_metadata(list_url)
            .await
            .as_ref()
            .and_then(|value| context_window_match_from_model_list(value, &self.model))
        {
            return ContextWindowInfo {
                tokens: Some(matched.tokens),
                source: if matched.canonical {
                    "provider_model_list_canonical_metadata"
                } else {
                    "provider_model_list_metadata"
                },
                matched_model_id: Some(matched.matched_model_id),
            };
        }
        ContextWindowInfo {
            tokens: None,
            source: "unavailable",
            matched_model_id: None,
        }
    }

    async fn get_model_metadata(&self, url: reqwest::Url) -> Option<Value> {
        let mut request = self.inner.get(url);
        if !self.api_key.is_empty() {
            request = request.bearer_auth(&self.api_key);
        }
        match request.send().await {
            Ok(response) if response.status().is_success() => response.json::<Value>().await.ok(),
            Ok(_) | Err(_) => None,
        }
    }

    /// Open a streaming chat completion. Yields:
    ///   - `TextDelta` for every assistant content chunk
    ///   - `ToolCall` once per accumulated function call (after the upstream
    ///     finishes streaming all argument deltas)
    ///   - one final Finish or CutOff
    ///
    /// `open_timeout` bounds each opening attempt.
    /// Opening failures and interrupted replies share the same retry count.
    #[allow(clippy::too_many_arguments)]
    pub async fn chat_stream(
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
            if let Some(temp) = self.temperature
                && let Some(num) = serde_json::Number::from_f64(f64::from(temp))
            {
                body.insert("temperature".to_string(), Value::Number(num));
            }
            if let Some(limit) = self.max_tokens {
                body.insert("max_tokens".to_string(), Value::Number(limit.into()));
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
            let category = match status.as_u16() {
                429 => "rate_limit",
                503 | 529 => "service_unavailable",
                408 | 504 => "request_timeout",
                500..=599 => "upstream_http",
                401 | 403 => "credentials",
                _ => "request_rejected",
            };
            robonix_scribe::warn!(
                "[pilot/vlm] cause={category} http_status={}",
                status.as_u16()
            );
            let retry_after = response
                .headers()
                .get(reqwest::header::RETRY_AFTER)
                .and_then(|value| value.to_str().ok())
                .map(str::to_string);
            // Only client/context errors need a response body. A stalled
            // error page must not delay rate limiting or authentication errors.
            let text = if matches!(status.as_u16(), 400 | 413 | 422) && compatibility_fallbacks < 3
            {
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
            if is_context_length_error(status, &text) {
                let snippet: String = text.trim().chars().take(240).collect();
                return Err(ContextLengthExceededError { detail: snippet }.into());
            }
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
                        ("reasoning_effort", "reasoning_effort"),
                        ("temperature", "temperature"),
                        ("max_tokens", "max_tokens"),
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
                        &match status.as_u16() {
                            429 => {
                                "The model service is rate limiting requests (HTTP 429)".to_string()
                            }
                            503 | 529 => format!(
                                "The model service is unavailable or overloaded (HTTP {status})"
                            ),
                            _ => format!("The model service returned HTTP {status}"),
                        },
                        Some(delay),
                    )
                    .await;
                call.retry();
                continue;
            }
            return Err(anyhow::anyhow!("open VLM chat stream").context(status));
        };
        let monitor = Arc::new(diagnostics::Monitor::default());
        let reader = monitor.clone();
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
                                &reader,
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
                                    reader.fail("event");
                                    call.finish(Status::TransportError, Some(http_status));
                                    let _ = tx.send(Err(e)).await;
                                    return;
                                }
                            }
                        }
                    }
                    Err(e) => {
                        reader.fail("transport");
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
            if !done {
                reader.eof();
            }
            if !done && !buf.is_empty() {
                match process_stream_line(&buf, &reader, &mut tc_acc, &mut finish, &tx, &mut call)
                    .await
                {
                    Ok(Some(StreamEnd::Abandoned)) => {
                        call.finish(abandoned(), Some(http_status));
                        return;
                    }
                    Ok(Some(StreamEnd::Complete)) => done = true,
                    Ok(None) => {}
                    Err(e) => {
                        reader.fail("event");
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
            let end = if !complete {
                VlmStreamItem::CutOff
            } else if finish == "length" {
                VlmStreamItem::LengthTruncated
            } else {
                VlmStreamItem::Finish(match finish.as_str() {
                    "stop" => "stop",
                    "tool_calls" => "tool_calls",
                    "content_filter" => "content_filter",
                    "" => "done_without_reason",
                    _ => "other",
                })
            };
            let _ = tx.send(Ok(end)).await;
        });

        Ok(VlmStream {
            monitor,
            items: tokio_stream::wrappers::ReceiverStream::new(rx),
            timed_out,
        })
    }
}

/// How the stream walk ended, as far as the record is concerned.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum StreamEnd {
    /// The upstream finished the reply; the record can be `ok`.
    Complete,
    /// The consumer stopped reading, so the reply was abandoned.
    Abandoned,
}

#[derive(Default)]
struct AccumulatedToolCall {
    id: String,
    name: String,
    arguments: String,
}

/// Decode a complete SSE line, rejecting invalid UTF-8, and forward visible
/// output plus activity. Provider reasoning is never copied into assistant text.
async fn process_stream_line(
    line: &[u8],
    monitor: &diagnostics::Monitor,
    tc_acc: &mut BTreeMap<u32, AccumulatedToolCall>,
    finish: &mut String,
    tx: &tokio::sync::mpsc::Sender<Result<VlmStreamItem>>,
    call: &mut Call,
) -> Result<Option<StreamEnd>> {
    let line = std::str::from_utf8(line)
        .context("VLM SSE line contains invalid UTF-8")?
        .trim();
    if line == ": keep-alive" {
        monitor.heartbeat();
    }
    if line == ": keep-alive" && tx.send(Ok(VlmStreamItem::KeepAlive)).await.is_err() {
        return Ok(Some(StreamEnd::Abandoned));
    }
    if line.is_empty() || line.starts_with(':') {
        return Ok(None);
    }
    let Some(data) = line.strip_prefix("data:") else {
        return Ok(None);
    };
    let data = data.trim();
    if data == "[DONE]" {
        monitor.done();
        return Ok(Some(StreamEnd::Complete));
    }

    let v: Value = serde_json::from_str(data).context("deserialize VLM stream chunk")?;
    monitor.event(&v);
    if v.get("error").is_some_and(|error| !error.is_null()) {
        anyhow::bail!("VLM provider returned an error in the event stream");
    }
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
        anyhow::ensure!(fr != "error", "VLM provider ended the stream with an error");
        *finish = fr.to_string();
    }
    Ok(None)
}

/// The chunk's usage when it reports both prompt and completion counts.
fn parse_usage(value: &Value) -> Option<VlmUsage> {
    let usage = Usage::from_response(value);
    Some(VlmUsage {
        prompt_tokens: usage.input_tokens?,
        completion_tokens: usage.output_tokens?,
        cached_tokens: usage.cached_input_tokens,
        model: usage.provider_model,
    })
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

#[cfg(test)]
mod tests {
    #[test]
    fn claude_breakpoints_mark_the_system_prompt_and_the_two_newest_messages() {
        let mut body = serde_json::json!({"messages": [
            {"role": "system", "content": "sys"},
            {"role": "user", "content": "old"},
            {"role": "assistant", "content": "plan"},
            {"role": "user", "content": [{"type": "text", "text": "board"}, {"type": "image_url", "image_url": {"url": "x"}}]}
        ]});
        let other = body.clone();
        super::add_claude_cache_breakpoints("anthropic/claude-sonnet-5.5", &mut body);
        let m = &body["messages"];
        assert_eq!(m[0]["content"][0]["cache_control"]["type"], "ephemeral");
        assert_eq!(m[1]["content"], "old");
        assert_eq!(m[2]["content"][0]["cache_control"]["type"], "ephemeral");
        assert_eq!(m[3]["content"][0]["cache_control"]["type"], "ephemeral");
        assert!(m[3]["content"][1].get("cache_control").is_none());
        let mut body = other.clone();
        super::add_claude_cache_breakpoints("openai/gpt-6.1-sol", &mut body);
        assert_eq!(body, other);
    }

    use super::{
        AccumulatedToolCall, MAX_CONNECTION_RETRIES, ReplyShape, ResponseFormat, VlmClient,
        VlmStreamItem, VlmUsage, context_window_from_metadata,
        context_window_match_from_model_list, downgrade_response_format, is_context_length_error,
        open_retry_delay, parse_usage, process_stream_line, rejects_optional_request_fields,
        response_format_for,
    };
    use robonix_llm_metrics::Call;
    use robonix_pilot::config::VlmConfig;
    use serde_json::json;
    use std::collections::BTreeMap;
    use std::time::Duration;

    #[test]
    fn reads_context_window_from_common_provider_metadata_shapes() {
        assert_eq!(
            context_window_from_metadata(&json!({"context_window": 131_072})),
            Some(131_072)
        );
        assert_eq!(
            context_window_from_metadata(&json!({"data": {"context_length": 32_768}})),
            Some(32_768)
        );
        assert_eq!(
            context_window_from_metadata(&json!({"object": "list", "data": []})),
            None
        );
    }

    #[test]
    fn reads_only_the_selected_model_from_a_provider_model_list() {
        let metadata = json!({"data": [
            {"id": "small", "context_window": 8_192},
            {"id": "planner", "capabilities": {"context_length": 131_072}}
        ]});
        assert_eq!(
            context_window_match_from_model_list(&metadata, "planner")
                .map(|matched| matched.tokens),
            Some(131_072)
        );
        assert_eq!(
            context_window_match_from_model_list(&metadata, "absent"),
            None
        );
    }

    #[test]
    fn uniquely_matches_a_namespaced_provider_model_by_canonical_name() {
        let metadata = json!({"data": [
            {"id": "openai/gpt-5.6-terra", "context_length": 1_050_000}
        ]});
        assert_eq!(
            context_window_match_from_model_list(&metadata, "gpt-5.6-terra"),
            Some(super::ModelListContextMatch {
                tokens: 1_050_000,
                matched_model_id: "openai/gpt-5.6-terra".to_string(),
                canonical: true,
            })
        );
    }

    #[test]
    fn does_not_guess_when_canonical_model_names_are_ambiguous() {
        let metadata = json!({"data": [
            {"id": "provider-a/planner", "context_length": 128_000},
            {"id": "provider-b/planner", "context_length": 64_000}
        ]});
        assert_eq!(
            context_window_match_from_model_list(&metadata, "planner"),
            None
        );
    }

    #[test]
    fn transient_open_errors_use_bounded_backoff() {
        assert_eq!(
            open_retry_delay(reqwest::StatusCode::REQUEST_TIMEOUT, None, 1),
            Some(Duration::from_secs(2))
        );
        assert_eq!(
            open_retry_delay(reqwest::StatusCode::TOO_MANY_REQUESTS, Some("90"), 0),
            Some(Duration::from_secs(90))
        );
        assert_eq!(
            open_retry_delay(reqwest::StatusCode::SERVICE_UNAVAILABLE, Some("3600"), 0),
            None
        );
        assert_eq!(
            open_retry_delay(reqwest::StatusCode::UNAUTHORIZED, None, 0),
            None
        );

        assert_eq!(
            open_retry_delay(reqwest::StatusCode::TOO_MANY_REQUESTS, None, 0),
            Some(Duration::from_secs(1))
        );
        assert_eq!(
            open_retry_delay(reqwest::StatusCode::SERVICE_UNAVAILABLE, Some("7"), 1),
            Some(Duration::from_secs(7))
        );
        assert_eq!(
            open_retry_delay(reqwest::StatusCode::BAD_REQUEST, None, 0),
            None
        );
        assert_eq!(
            open_retry_delay(
                reqwest::StatusCode::TOO_MANY_REQUESTS,
                None,
                MAX_CONNECTION_RETRIES
            ),
            None
        );
    }

    #[test]
    fn usage_includes_provider_prompt_cache_tokens() {
        let usage = parse_usage(&json!({
            "choices": [],
            "usage": {
                "prompt_tokens": 1200,
                "completion_tokens": 80,
                "total_tokens": 1280,
                "prompt_tokens_details": {"cached_tokens": 900}
            }
        }));
        assert_eq!(
            usage,
            Some(VlmUsage {
                prompt_tokens: 1200,
                completion_tokens: 80,
                cached_tokens: Some(900),
                model: None,
            })
        );
    }

    #[test]
    fn prose_replies_carry_no_response_format() {
        // The chat API rejects json_object unless the messages themselves
        // mention JSON, so the compaction prompt, which asks for prose, must
        // not carry it.
        assert!(response_format_for(ReplyShape::Text).is_none());
    }

    #[test]
    fn a_planning_reply_carries_the_rtdl_schema() {
        let Some(ResponseFormat::JsonSchema { json_schema }) =
            response_format_for(ReplyShape::RtdlEnvelope)
        else {
            panic!("planning replies must carry a schema");
        };
        assert_eq!(json_schema.name, "rtdl_envelope");
        // Strict would require every object to close, and an RTDL `do` node's
        // `args` is open by construction: its keys come from the called
        // capability's contract.
        assert_eq!(json_schema.strict, Some(false));
        let schema = json_schema.schema.expect("schema body");
        let node = &schema["$defs"]["node"];
        assert_eq!(node["properties"]["op"]["enum"][0], "sequence");
        assert_eq!(
            node["properties"]["children"]["items"]["$ref"],
            "#/$defs/node"
        );
        // A plan-control meta op replaces the whole tree and carries none of a
        // node's fields; leaving it out would describe cancelling a running
        // plan as malformed.
        let meta = &schema["$defs"]["meta"];
        let ops = meta["anyOf"].as_array().expect("one schema per meta op");
        assert_eq!(ops.len(), 2);
        let required = |name: &str| -> Vec<&str> {
            ops.iter()
                .find(|op| op["properties"]["op"]["enum"][0] == name)
                .unwrap_or_else(|| panic!("no schema for {name}"))["required"]
                .as_array()
                .expect("required list")
                .iter()
                .map(|field| field.as_str().expect("field name"))
                .collect()
        };
        assert_eq!(required("cancel_plan"), ["op", "plan_id"]);
        assert_eq!(required("cancel_all"), ["op"]);
        let alternatives = schema["properties"]["rtdl"]["anyOf"]
            .as_array()
            .expect("rtdl accepts a node or a meta op");
        assert_eq!(alternatives.len(), 2);
    }

    #[test]
    fn a_rejected_response_format_steps_down_to_json_object_then_none() {
        // Dropping the format outright would let one rejection turn every later
        // planning reply into prose.
        assert!(rejects_optional_request_fields(
            reqwest::StatusCode::BAD_REQUEST,
            "Invalid schema for response_format 'rtdl_envelope'"
        ));
        let mut body = serde_json::json!({
            "response_format": {"type": "json_schema", "json_schema": {"name": "rtdl_envelope"}}
        });
        assert_eq!(downgrade_response_format(&mut body), Some("json_object"));
        assert_eq!(body["response_format"]["type"], "json_object");
        // Already downgraded, or never schema-shaped: nothing to do.
        // Anthropic's endpoint refuses json_object too: drop the format.
        assert_eq!(downgrade_response_format(&mut body), Some("none"));
        assert!(body.get("response_format").is_none());
        assert_eq!(downgrade_response_format(&mut body), None);
    }

    #[test]
    fn optional_field_fallback_does_not_mask_unrelated_client_errors() {
        assert!(rejects_optional_request_fields(
            reqwest::StatusCode::BAD_REQUEST,
            "unknown field prompt_cache_key"
        ));
        assert!(rejects_optional_request_fields(
            reqwest::StatusCode::UNPROCESSABLE_ENTITY,
            "stream_options is not permitted"
        ));
        assert!(!rejects_optional_request_fields(
            reqwest::StatusCode::BAD_REQUEST,
            "invalid model name"
        ));
        assert!(!rejects_optional_request_fields(
            reqwest::StatusCode::UNAUTHORIZED,
            "prompt_cache_key"
        ));
    }

    #[test]
    fn optional_field_fallback_recognizes_camel_case_cache_option_errors() {
        // Aliyun/DashScope reports the Pydantic model name, not the JSON key.
        assert!(rejects_optional_request_fields(
            reqwest::StatusCode::BAD_REQUEST,
            "validation error for PromptCacheOptions: ttl must be 5m or 1h",
        ));
    }

    #[tokio::test]
    async fn a_thinking_chunk_without_content_still_reaches_the_consumer() {
        // Thinking must refresh the idle timer without entering the reply text.
        for field in ["reasoning_content", "reasoning"] {
            let (tx, mut rx) = tokio::sync::mpsc::channel(1);
            let mut calls = BTreeMap::<u32, AccumulatedToolCall>::new();
            let mut finish = String::new();
            process_stream_line(
                format!(
                    r#"data: {{"choices":[{{"delta":{{"{field}":"weighing the options"}}}}]}}"#
                )
                .as_bytes(),
                &Default::default(),
                &mut calls,
                &mut finish,
                &tx,
                &mut Call::start(None, "test", "test", "", "", true),
            )
            .await
            .unwrap();
            let Some(Ok(VlmStreamItem::ReasoningDelta(delta))) = rx.recv().await else {
                panic!("{field}: expected a reasoning delta");
            };
            assert_eq!(delta, "weighing the options");
            assert!(rx.try_recv().is_err());
        }
    }

    #[tokio::test]
    async fn choice_less_usage_chunk_reaches_the_consumer() {
        let (tx, mut rx) = tokio::sync::mpsc::channel(1);
        let mut calls = BTreeMap::<u32, AccumulatedToolCall>::new();
        let mut finish = String::new();
        process_stream_line(
            br#"data: {"choices":[],"usage":{"prompt_tokens":1200,"completion_tokens":80,"prompt_tokens_details":{"cached_tokens":900}}}"#,
            &Default::default(),
            &mut calls,
            &mut finish,
            &tx,
            &mut Call::start(None, "test", "test", "", "", true),
        )
        .await
        .unwrap();
        assert!(matches!(
            rx.recv().await,
            Some(Ok(VlmStreamItem::Usage(VlmUsage {
                prompt_tokens: 1200,
                completion_tokens: 80,
                cached_tokens: Some(900),
                model: None,
            })))
        ));
    }

    /// Exercise the real HTTP receiver with deliberately fragmented response bytes.
    async fn receive_http_chunks(chunks: Vec<Vec<u8>>) -> Vec<anyhow::Result<VlmStreamItem>> {
        receive_http_chunks_with_effort(chunks, None).await
    }

    async fn receive_http_chunks_with_effort(
        chunks: Vec<Vec<u8>>,
        effort: Option<&str>,
    ) -> Vec<anyhow::Result<VlmStreamItem>> {
        capture_http(chunks, effort).await.0
    }

    async fn capture_http(
        chunks: Vec<Vec<u8>>,
        effort: Option<&str>,
    ) -> (
        Vec<anyhow::Result<VlmStreamItem>>,
        super::diagnostics::Snapshot,
    ) {
        use futures_util::StreamExt;
        use tokio::io::{AsyncReadExt, AsyncWriteExt};

        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let address = listener.local_addr().unwrap();
        let expected_effort = effort.map(str::to_owned);
        let server = tokio::spawn(async move {
            let (mut socket, _) = listener.accept().await.unwrap();
            let mut request = Vec::new();
            let mut bytes = [0; 4096];
            loop {
                let count = socket.read(&mut bytes).await.unwrap();
                assert!(count > 0, "client closed before sending its request");
                request.extend_from_slice(&bytes[..count]);
                if let Some(end) = request.windows(4).position(|w| w == b"\r\n\r\n") {
                    let headers = std::str::from_utf8(&request[..end]).unwrap();
                    let length: usize = headers
                        .lines()
                        .find_map(|line| {
                            let (name, value) = line.split_once(':')?;
                            name.eq_ignore_ascii_case("content-length")
                                .then(|| value.trim().parse().unwrap())
                        })
                        .unwrap();
                    if request.len() >= end + 4 + length {
                        let body: serde_json::Value =
                            serde_json::from_slice(&request[end + 4..end + 4 + length]).unwrap();
                        assert_eq!(
                            body.get("reasoning_effort")
                                .and_then(serde_json::Value::as_str),
                            expected_effort.as_deref()
                        );
                        if expected_effort.is_none() {
                            assert!(body.get("reasoning_effort").is_none());
                        }
                        break;
                    }
                }
            }
            socket.write_all(b"HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\nTransfer-Encoding: chunked\r\nConnection: close\r\n\r\n").await.unwrap();
            for chunk in chunks {
                socket
                    .write_all(format!("{:x}\r\n", chunk.len()).as_bytes())
                    .await
                    .unwrap();
                socket.write_all(&chunk).await.unwrap();
                socket.write_all(b"\r\n").await.unwrap();
                tokio::time::sleep(Duration::from_millis(2)).await;
            }
            socket.write_all(b"0\r\n\r\n").await.unwrap();
        });
        let client = super::VlmClient {
            inner: reqwest::Client::builder().no_proxy().build().unwrap(),
            api_base: format!("http://{address}"),
            api_key: "local-test".into(),
            model: "local-test".into(),
            reasoning_effort: effort.map(str::to_owned),
            temperature: None,
            max_tokens: None,
            configured_context_window_tokens: None,
            prompt_cache_key: "local-test".into(),
            metrics_dir: None,
        };
        let stream = client
            .chat_stream(
                &[super::Message::user("test")],
                &[],
                None,
                ReplyShape::Text,
                "test",
                None,
                &mut super::ConnectionRetries {
                    used: 0,
                    stream_used: 0,
                    report: &|_| {},
                },
            )
            .await
            .unwrap();
        let monitor = stream.monitor.clone();
        let items = tokio::time::timeout(Duration::from_secs(10), stream.collect::<Vec<_>>())
            .await
            .unwrap();
        server.await.unwrap();
        let text: String = items
            .iter()
            .filter_map(|i| match i {
                Ok(VlmStreamItem::TextDelta(s)) => Some(s.as_str()),
                _ => None,
            })
            .collect();
        (items, monitor.snapshot(&text))
    }

    #[tokio::test]
    async fn separates_incomplete_json_from_unmarked_eof_over_http() {
        let data = br#"data: {"choices":[{"delta":{"content":"{"}}]}

"#;
        for (tail, expected) in [
            ("data: [DONE]\n\n", "upstream_incomplete"),
            ("", "unmarked_eof"),
            ("data: {bad}\n\n", "invalid_sse"),
        ] {
            let (_, e) =
                capture_http(vec![[data.as_slice(), tail.as_bytes()].concat()], None).await;
            assert_eq!(
                e.diagnosis("{", "not_observed", false, true, false).0,
                expected
            );
        }
    }

    #[tokio::test]
    async fn http_request_forwards_reasoning_effort() {
        let items =
            receive_http_chunks_with_effort(vec![b"data: [DONE]\n\n".to_vec()], Some("high")).await;
        assert!(matches!(
            items.last(),
            Some(Ok(VlmStreamItem::Finish("done_without_reason")))
        ));
    }

    #[tokio::test]
    async fn provider_error_is_not_a_successful_empty_reply() {
        let items = receive_http_chunks(vec![
            b"data: {\"error\":{\"message\":\"private\"}}\n\ndata: [DONE]\n\n".to_vec(),
        ])
        .await;
        assert_eq!(items.len(), 1);
        let error = items[0].as_ref().err().unwrap().to_string();
        assert!(error.contains("event stream"));
        assert!(!error.contains("private"));
    }

    #[tokio::test]
    async fn error_after_content_never_emits_finish() {
        let body = concat!(
            "data: {\"choices\":[{\"delta\":{\"content\":\"{}\"}}]}\n\n",
            "data: {\"choices\":[{\"finish_reason\":\"error\"}]}\n\n",
            "data: [DONE]\n\n"
        );
        let items = receive_http_chunks(vec![body.as_bytes().to_vec()]).await;
        assert!(matches!(
            items.as_slice(),
            [Ok(VlmStreamItem::TextDelta(_)), Err(_)]
        ));
    }

    #[tokio::test]
    async fn heartbeat_is_not_text_or_a_finish_marker() {
        let items = receive_http_chunks(vec![
            b": keep-".to_vec(),
            b"alive\n\n: unrelated\n\n".to_vec(),
        ])
        .await;
        assert!(matches!(
            items.as_slice(),
            [Ok(VlmStreamItem::KeepAlive), Ok(VlmStreamItem::CutOff)]
        ));
    }

    /// UTF-8 content must survive splits inside every Chinese and emoji character.
    #[tokio::test]
    async fn http_stream_preserves_fragmented_utf8() {
        let text = r#"{"content":"按顺序完成🤖","args":{"name":"厨房"}}"#; // i18n-ok: multibyte UTF-8 test fixture
        let body = format!(
            "data: {}\r\n\r\ndata: [DONE]",
            json!({"choices":[{"delta":{"content":text}}]})
        );
        let items = receive_http_chunks(body.bytes().map(|b| vec![b]).collect()).await;
        assert_eq!(items.len(), 2);
        assert!(matches!(&items[0], Ok(VlmStreamItem::TextDelta(value)) if value == text));
        assert!(matches!(&items[1], Ok(VlmStreamItem::Finish(_))));
    }

    /// Invalid or truncated UTF-8 fails explicitly instead of mutating model output.
    #[tokio::test]
    async fn http_stream_rejects_invalid_utf8() {
        for suffix in [b"\n".as_slice(), b"".as_slice()] {
            let mut body = b"data: {\"choices\":[{\"delta\":{\"content\":\"".to_vec();
            body.push(0xe4);
            body.extend_from_slice(suffix);
            let items = receive_http_chunks(vec![body]).await;
            assert_eq!(items.len(), 1);
            assert!(matches!(&items[0], Err(error) if error.to_string().contains("invalid UTF-8")));
        }
    }

    /// A final SSE line without a newline still retains split multibyte text.
    #[tokio::test]
    async fn http_stream_preserves_utf8_at_eof() {
        let body = format!(
            "data: {}",
            json!({"choices":[{"delta":{"content":"中文"}}]}) // i18n-ok: multibyte UTF-8 test fixture
        );
        let split = body.find('文').unwrap() + 1; // i18n-ok: multibyte UTF-8 test fixture
        let items = receive_http_chunks(vec![
            body.as_bytes()[..split].to_vec(),
            body.as_bytes()[split..].to_vec(),
        ])
        .await;
        assert_eq!(items.len(), 2);
        assert!(matches!(&items[0], Ok(VlmStreamItem::TextDelta(value)) if value == "中文")); // i18n-ok: multibyte UTF-8 test fixture
        assert!(matches!(&items[1], Ok(VlmStreamItem::CutOff)));
    }

    /// Answer one request with a canned HTTP reply, holding the socket open
    /// when `hold` so the client keeps waiting for more of the body.
    async fn canned(response: Vec<u8>, hold: bool) -> (String, tokio::task::JoinHandle<()>) {
        use tokio::io::{AsyncReadExt, AsyncWriteExt};

        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let address = listener.local_addr().unwrap();
        let handle = tokio::spawn(async move {
            let (mut socket, _) = listener.accept().await.unwrap();
            let mut request = Vec::new();
            let mut buf = [0; 4096];
            while !request.windows(4).any(|window| window == b"\r\n\r\n") {
                let count = socket.read(&mut buf).await.unwrap();
                assert!(count > 0, "client closed before sending its request");
                request.extend_from_slice(&buf[..count]);
            }
            socket.write_all(&response).await.unwrap();
            if hold {
                tokio::time::sleep(Duration::from_secs(30)).await;
            }
        });
        (format!("http://{address}"), handle)
    }

    /// A canned HTTP reply carrying `body` as the whole SSE stream.
    fn chat_response(status: &str, body: &str) -> Vec<u8> {
        format!(
            "HTTP/1.1 {status}\r\nContent-Type: text/event-stream\r\n\
             Content-Length: {}\r\nConnection: close\r\n\r\n{body}",
            body.len()
        )
        .into_bytes()
    }

    fn test_client(base: &str, metrics_dir: &std::path::Path) -> super::VlmClient {
        super::VlmClient {
            inner: reqwest::Client::builder().no_proxy().build().unwrap(),
            api_base: base.to_string(),
            api_key: "local-test".into(),
            model: "local-test".into(),
            reasoning_effort: None,
            temperature: None,
            max_tokens: None,
            configured_context_window_tokens: None,
            prompt_cache_key: "local-test".into(),
            metrics_dir: Some(metrics_dir.to_path_buf()),
        }
    }

    #[test]
    fn only_the_official_deepseek_endpoint_gets_a_queue_deadline() {
        let now = tokio::time::Instant::now();
        let dir = std::path::Path::new(".");
        let client = test_client("https://api.deepseek.com/v1", dir);
        assert_eq!(
            client.queue_deadline(now),
            Some(now + Duration::from_secs(600))
        );
        for base in [
            "https://api.deepseek.com.example.com",
            "https://example.com/api.deepseek.com",
            "http://localhost",
        ] {
            assert!(test_client(base, dir).queue_deadline(now).is_none());
        }
    }

    /// Open a text stream for `operation` against `base`.
    async fn open(
        base: &str,
        metrics_dir: &std::path::Path,
        operation: &str,
        open_timeout: Option<Duration>,
    ) -> anyhow::Result<super::VlmStream> {
        test_client(base, metrics_dir)
            .chat_stream(
                &[super::Message::user("test")],
                &[],
                None,
                ReplyShape::Text,
                operation,
                open_timeout,
                &mut super::ConnectionRetries {
                    used: 0,
                    stream_used: 0,
                    report: &|_| {},
                },
            )
            .await
    }

    /// Records written under `directory` for `operation`, waiting for the
    /// background reader to write one when `wait` is set.
    async fn records(
        directory: &std::path::Path,
        operation: &str,
        wait: bool,
    ) -> Vec<serde_json::Value> {
        let path = directory.join(format!("pilot-{}.jsonl", std::process::id()));
        for _ in 0..100 {
            let text = std::fs::read_to_string(&path).unwrap_or_default();
            let found: Vec<serde_json::Value> = text
                .lines()
                .map(|line| serde_json::from_str::<serde_json::Value>(line).unwrap())
                .filter(|record| record["operation"] == operation)
                .collect();
            if !found.is_empty() || !wait {
                return found;
            }
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        Vec::new()
    }

    /// Every exit path writes one record with the outcome it really had.
    #[tokio::test]
    async fn chat_stream_records_each_outcome() {
        use futures_util::StreamExt;

        let directory = tempfile::tempdir().unwrap();
        let dir = directory.path();

        let complete = format!(
            "data: {}\n\ndata: [DONE]\n\n",
            json!({
                "choices": [{"delta": {"content": "hi"}}],
                "usage": {"prompt_tokens": 3, "completion_tokens": 1},
            })
        );
        let (base, server) = canned(chat_response("200 OK", &complete), false).await;
        let stream = open(&base, dir, "done", None).await.unwrap();
        let _: Vec<_> = stream.collect().await;
        server.await.unwrap();
        let [record] = records(dir, "done", true).await.try_into().unwrap();
        assert_eq!(record["status"], "ok");
        assert_eq!(record["input_tokens"], 3);
        assert_eq!(record["attempts"], 1);

        // The connection closes before [DONE] or a finish reason.
        let cut = "data: {\"choices\":[{\"delta\":{\"content\":\"h\"}}]}\n\n";
        let (base, server) = canned(chat_response("200 OK", cut), false).await;
        let stream = open(&base, dir, "cut", None).await.unwrap();
        let items: Vec<_> = stream.collect().await;
        assert!(matches!(items.last(), Some(Ok(VlmStreamItem::CutOff))));
        server.await.unwrap();
        let [record] = records(dir, "cut", true).await.try_into().unwrap();
        assert_eq!(
            (record["status"].as_str(), record["http_status"].as_u64()),
            (Some("transport_error"), Some(200))
        );

        let rejected = chat_response("400 Bad Request", r#"{"error":"bad model"}"#);
        let (base, server) = canned(rejected, false).await;
        let error = open(&base, dir, "rejected", None)
            .await
            .err()
            .expect("a 400 must fail the request");
        assert_eq!(
            error.downcast_ref::<reqwest::StatusCode>(),
            Some(&reqwest::StatusCode::BAD_REQUEST)
        );
        assert!(!format!("{error:#}").contains("bad model"));
        server.await.unwrap();
        let [record] = records(dir, "rejected", false).await.try_into().unwrap();
        assert_eq!(
            (record["status"].as_str(), record["http_status"].as_u64()),
            (Some("http_error"), Some(400))
        );

        // Content-Length larger than the body keeps the reply in flight.
        let pending = format!(
            "HTTP/1.1 200 OK\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
            "data: {\"choices\":[]}\n\n".len() + 4096,
            "data: {\"choices\":[]}\n\n"
        );
        for (operation, idle) in [("abandoned", false), ("idle", true)] {
            let (base, server) = canned(pending.clone().into_bytes(), true).await;
            let stream = open(&base, dir, operation, None).await.unwrap();
            if idle {
                stream.mark_timed_out();
            }
            drop(stream);
            let [record] = records(dir, operation, true).await.try_into().unwrap();
            server.abort();
            let expected = if idle { "timeout" } else { "cancelled" };
            assert_eq!(record["status"], expected, "{operation}");
        }

        // A refused optional field is dropped and the request sent again.
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let base = format!("http://{}", listener.local_addr().unwrap());
        let replies = [
            chat_response("400 Bad Request", r#"{"error":"unknown stream_options"}"#),
            chat_response("200 OK", &complete),
        ];
        let server = tokio::spawn(async move {
            use tokio::io::{AsyncReadExt, AsyncWriteExt};
            for reply in replies {
                let (mut socket, _) = listener.accept().await.unwrap();
                let mut request = Vec::new();
                let mut buf = [0; 4096];
                while !request.windows(4).any(|window| window == b"\r\n\r\n") {
                    let count = socket.read(&mut buf).await.unwrap();
                    request.extend_from_slice(&buf[..count]);
                }
                socket.write_all(&reply).await.unwrap();
            }
        });
        let stream = open(&base, dir, "fallback", None).await.unwrap();
        let _: Vec<_> = stream.collect().await;
        server.await.unwrap();
        let [record] = records(dir, "fallback", true).await.try_into().unwrap();
        assert_eq!(
            (record["status"].as_str(), record["attempts"].as_u64()),
            (Some("ok"), Some(2))
        );

        // The first connection closes before any response; the next one answers.
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let base = format!("http://{}", listener.local_addr().unwrap());
        let reply = chat_response("200 OK", &complete);
        let server = tokio::spawn(async move {
            use tokio::io::{AsyncReadExt, AsyncWriteExt};
            drop(listener.accept().await.unwrap());
            let (mut socket, _) = listener.accept().await.unwrap();
            let mut request = Vec::new();
            let mut buf = [0; 4096];
            while !request.windows(4).any(|window| window == b"\r\n\r\n") {
                let count = socket.read(&mut buf).await.unwrap();
                request.extend_from_slice(&buf[..count]);
            }
            socket.write_all(&reply).await.unwrap();
        });
        let stream = open(&base, dir, "reconnect", None).await.unwrap();
        let _: Vec<_> = stream.collect().await;
        server.await.unwrap();
        let [record] = records(dir, "reconnect", true).await.try_into().unwrap();
        assert_eq!(
            (record["status"].as_str(), record["attempts"].as_u64()),
            (Some("ok"), Some(2))
        );

        // A silent server must exhaust the same budget as connection failures.
        let silent = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let base = format!("http://{}", silent.local_addr().unwrap());
        let error = open(&base, dir, "silent", Some(Duration::from_millis(200)))
            .await
            .err()
            .expect("a silent upstream must time out");
        assert!(format!("{error:#}").contains("no response"), "{error:#}");
        let [record] = records(dir, "silent", false).await.try_into().unwrap();
        assert_eq!(record["status"], "timeout");
        assert_eq!(record["attempts"], MAX_CONNECTION_RETRIES + 1);
        drop(silent);
    }
    #[test]
    fn with_reasoning_effort_overrides_per_turn_setting() {
        let client = VlmClient::new(&VlmConfig {
            upstream: "http://127.0.0.1:1".into(),
            api_key: String::new(),
            model: "deepseek-flash".into(),
            reasoning_effort: Some("high".into()),
            catalog_id: None,
            context_window_tokens: None,
            api_format: "openai".into(),
        });
        assert_eq!(client.reasoning_effort(), Some("high"));
        let off = client.with_reasoning_effort(Some("none".into()));
        assert_eq!(off.reasoning_effort(), Some("none"));
        assert_eq!(client.reasoning_effort(), Some("high"));
        let cleared = client.with_reasoning_effort(None);
        assert_eq!(cleared.reasoning_effort(), None);
        assert!(rejects_optional_request_fields(
            reqwest::StatusCode::BAD_REQUEST,
            "unknown field reasoning_effort"
        ));
        assert!(rejects_optional_request_fields(
            reqwest::StatusCode::BAD_REQUEST,
            "temperature is not supported for this model",
        ));
        assert!(is_context_length_error(
            reqwest::StatusCode::BAD_REQUEST,
            "This model's maximum context length is 131072 tokens",
        ));
        assert!(!is_context_length_error(
            reqwest::StatusCode::UNAUTHORIZED,
            "invalid api key",
        ));
    }
}
