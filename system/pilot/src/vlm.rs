// SPDX-License-Identifier: MulanPSL-2.0
// Author: wheatfox <wheatfox17@icloud.com>
//
// Embedded streaming model client. The catalog entry selects Chat
// Completions, Responses, Anthropic Messages or Gemini generateContent; the
// planner consumes one protocol-neutral stream of text, reasoning, tool calls
// and usage.
use crate::config::{Protocol, VlmConfig};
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

const MAX_CONNECTION_RETRIES: usize = 3;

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

/// Compatibility fallback is only safe when a client-error response names an
/// optional field that Pilot added. Unrelated 4xx responses must retain their
/// original diagnosis instead of being retried with a misleading warning.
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
        || !(status == reqwest::StatusCode::TOO_MANY_REQUESTS || status.is_server_error())
    {
        return None;
    }
    let server_seconds = retry_after
        .and_then(|value| value.trim().parse::<u64>().ok())
        .map(|seconds| seconds.clamp(1, 10));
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
        .http2_keep_alive_timeout(Duration::from_secs(10))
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
    /// Stream complete. Finish reason ("stop" / "tool_calls" / "error") is
    /// not surfaced to consumers yet — add a field here when the planner or
    /// downstream PilotEvent grows a use for it.
    Finish,
    /// The connection ended without a finish marker, so the reply may be partial.
    CutOff,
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

/// Direct streaming client for one model endpoint.
///
/// Cheap to clone — `reqwest::Client` is internally an `Arc<...>`. No mutex
/// needed when sharing across tasks.
#[derive(Clone)]
pub struct VlmClient {
    inner: reqwest::Client,
    api_base: String,
    api_key: String,
    model: String,
    /// Wire protocol the endpoint speaks; selects the request and stream shape.
    protocol: Protocol,
    /// Optional reasoning effort forwarded to the configured model API.
    reasoning_effort: Option<String>,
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
    /// Items forwarded by the task reading the upstream reply.
    items: tokio_stream::wrappers::ReceiverStream<Result<VlmStreamItem>>,
    /// Set by the caller before dropping a stream it timed out.
    timed_out: Arc<AtomicBool>,
}

impl VlmStream {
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
    /// answered the schema with nothing.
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
        if cfg.reasoning_effort.is_some()
            && !matches!(
                cfg.protocol,
                Protocol::OpenAiChat | Protocol::OpenAiResponses
            )
        {
            robonix_scribe::warn!(
                "[pilot/vlm] reasoning_effort is configured but {} does not forward it",
                cfg.protocol.as_str()
            );
        }
        Self {
            inner: http_client(),
            api_base: cfg.upstream.trim_end_matches('/').to_string(),
            api_key: cfg.api_key.clone(),
            model: cfg.model.clone(),
            protocol: cfg.protocol,
            reasoning_effort: cfg.reasoning_effort.clone(),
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
        if !self.protocol.uses_openai_model_list() {
            return ContextWindowInfo {
                tokens: None,
                source: "unavailable",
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

    /// Open a streaming completion in the configured protocol. Yields
    /// `TextDelta`, `ReasoningDelta`, `ToolCall`, `Usage` and one final
    /// `Finish` or `CutOff`, regardless of the wire shape underneath.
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
        match self.protocol {
            Protocol::OpenAiChat => {
                self.chat_stream_openai_chat(
                    messages,
                    tools,
                    prompt_cache_key,
                    reply_shape,
                    operation,
                    open_timeout,
                    retries,
                )
                .await
            }
            Protocol::OpenAiResponses => {
                self.chat_stream_openai_responses(
                    messages,
                    tools,
                    prompt_cache_key,
                    reply_shape,
                    operation,
                    open_timeout,
                    retries,
                )
                .await
            }
            Protocol::AnthropicMessages => {
                self.chat_stream_anthropic(
                    messages,
                    tools,
                    prompt_cache_key,
                    reply_shape,
                    operation,
                    open_timeout,
                    retries,
                )
                .await
            }
            Protocol::GeminiGenerateContent => {
                self.chat_stream_gemini(
                    messages,
                    tools,
                    prompt_cache_key,
                    reply_shape,
                    operation,
                    open_timeout,
                    retries,
                )
                .await
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    async fn chat_stream_openai_chat(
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

    #[allow(clippy::too_many_arguments)]
    async fn chat_stream_openai_responses(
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

    #[allow(clippy::too_many_arguments)]
    async fn chat_stream_anthropic(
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

    #[allow(clippy::too_many_arguments)]
    async fn chat_stream_gemini(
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

    fn gemini_headers(&self) -> Vec<(String, String)> {
        if self.api_key.is_empty() {
            Vec::new()
        } else {
            vec![("x-goog-api-key".to_string(), self.api_key.clone())]
        }
    }

    /// Open an SSE stream with the shared retry budget, and drop a rejected
    /// structured-output field once. Returns the response, the open call
    /// record, its status and the timeout flag the stream sets when the caller
    /// gives up.
    #[allow(clippy::too_many_arguments)]
    async fn open_stream(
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

/// Anthropic's Messages API requires an output cap; Pilot's planner request
/// does not set one, so use a limit that leaves room for a full RTDL tree.
const ANTHROPIC_MAX_TOKENS: u32 = 8192;

/// Anthropic requires this header on every Messages request.
const ANTHROPIC_VERSION: &str = "2023-06-01";

/// Which structured-output field an adapter may drop when a provider rejects it.
#[derive(Clone, Copy)]
enum SchemaFallback {
    /// No structured-output field to drop.
    None,
    /// Responses: `text.format`.
    ResponsesText,
    /// Gemini: `generationConfig.responseMimeType` / `responseSchema`.
    GeminiSchema,
}

/// Remove a rejected structured-output field; returns what remains in force.
fn downgrade_schema(body: &mut Value, fallback: SchemaFallback) -> Option<&'static str> {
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
struct ParseStep {
    /// Items to forward to the planner.
    items: Vec<VlmStreamItem>,
    /// The protocol marked the response complete.
    done: bool,
}

/// Trailing events after the transport ends.
struct ParseFinish {
    /// Items to forward before `Finish`, normally accumulated tool calls.
    items: Vec<VlmStreamItem>,
    /// The protocol saw its completion event, not just an EOF.
    complete: bool,
}

/// Decode one protocol's SSE stream into planner items.
trait EventParser: Send {
    /// Parse one complete SSE line; `call` records provider usage.
    fn push_line(&mut self, line: &str, call: &mut Call) -> Result<ParseStep>;
    /// Emit trailing items after the transport ends.
    fn finish(&mut self) -> ParseFinish;
}

/// Extract the `data:` payload from an SSE line, ignoring comments and fields.
fn sse_data(line: &str) -> Option<&str> {
    let line = line.trim();
    if line.is_empty() || line.starts_with(':') || line.starts_with("event:") {
        return None;
    }
    line.strip_prefix("data:").map(str::trim)
}

/// Read `response` and feed each SSE line to `parser`, forwarding items until
/// the planner drops the stream.
fn pump_sse(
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

/// OpenAI Responses stream events.
#[derive(Default)]
struct ResponsesParser {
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

/// Anthropic Messages stream events.
#[derive(Default)]
struct AnthropicParser {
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

/// Gemini generateContent stream chunks.
#[derive(Default)]
struct GeminiParser {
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

/// Convert Pilot's history into `(instructions, input items)` for Responses.
fn build_responses_input(messages: &[Message]) -> Result<(Option<String>, Vec<Value>)> {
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

/// Convert Pilot's history into `(system, messages)` for Anthropic.
fn build_anthropic_messages(messages: &[Message]) -> Result<(Option<String>, Vec<Value>)> {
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

/// Convert Pilot's history into `(system, contents)` for Gemini.
fn build_gemini_contents(messages: &[Message]) -> Result<(Option<String>, Vec<Value>)> {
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
        AccumulatedToolCall, EventParser, MAX_CONNECTION_RETRIES, ReplyShape, ResponseFormat,
        VlmStreamItem, VlmUsage, context_window_from_metadata,
        context_window_match_from_model_list, downgrade_response_format, open_retry_delay,
        parse_usage, process_stream_line, rejects_optional_request_fields, response_format_for,
    };
    use robonix_llm_metrics::Call;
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
            protocol: crate::config::Protocol::OpenAiChat,
            reasoning_effort: effort.map(str::to_owned),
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
                    report: &|_| {},
                },
            )
            .await
            .unwrap();
        let items = tokio::time::timeout(Duration::from_secs(10), stream.collect::<Vec<_>>())
            .await
            .unwrap();
        server.await.unwrap();
        items
    }

    #[tokio::test]
    async fn http_request_forwards_reasoning_effort() {
        let items =
            receive_http_chunks_with_effort(vec![b"data: [DONE]\n\n".to_vec()], Some("high")).await;
        assert!(matches!(items.last(), Some(Ok(VlmStreamItem::Finish))));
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
        assert!(matches!(&items[1], Ok(VlmStreamItem::Finish)));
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
            protocol: crate::config::Protocol::OpenAiChat,
            reasoning_effort: None,
            configured_context_window_tokens: None,
            prompt_cache_key: "local-test".into(),
            metrics_dir: Some(metrics_dir.to_path_buf()),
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
        assert_eq!(record["attempts"], 4);
        drop(silent);
    }

    #[test]
    fn protocol_parse_accepts_catalog_names_and_legacy_aliases() {
        use crate::config::Protocol;
        assert_eq!(Protocol::parse("openai").unwrap(), Protocol::OpenAiChat);
        assert_eq!(
            Protocol::parse("openai-chat").unwrap(),
            Protocol::OpenAiChat
        );
        assert_eq!(
            Protocol::parse("openai-responses").unwrap(),
            Protocol::OpenAiResponses
        );
        assert_eq!(
            Protocol::parse("anthropic-messages").unwrap(),
            Protocol::AnthropicMessages
        );
        assert_eq!(
            Protocol::parse("gemini-generate-content").unwrap(),
            Protocol::GeminiGenerateContent
        );
        assert!(Protocol::parse("openrouter-decisions").is_err());
    }

    #[test]
    fn responses_input_keeps_system_images_and_tool_results() {
        let messages = vec![
            super::Message::system("sys"),
            super::Message::user_with_image("look", "QUJD".into()),
        ];
        let (instructions, input) = super::build_responses_input(&messages).unwrap();
        assert_eq!(instructions.as_deref(), Some("sys"));
        assert_eq!(input[0]["role"], "user");
        assert_eq!(input[0]["content"][0]["type"], "input_text");
        assert_eq!(input[0]["content"][1]["type"], "input_image");
        assert!(
            input[0]["content"][1]["image_url"]
                .as_str()
                .unwrap()
                .contains("data:image/jpeg;base64,QUJD")
        );
    }

    #[test]
    fn anthropic_messages_use_content_blocks_and_parsed_tool_input() {
        let mut assistant = super::Message::assistant("");
        assistant.tool_calls = Some(vec![super::ToolCall {
            id: "call-1".into(),
            kind: "function".into(),
            function: super::FnCall {
                name: "navigate".into(),
                arguments: "{\"room\":\"kitchen\"}".into(),
            },
        }]);
        let messages = vec![
            super::Message::system("sys"),
            super::Message::user("go"),
            assistant,
            super::Message::tool_result("call-1", "{\"ok\":true}"),
        ];
        let (system, out) = super::build_anthropic_messages(&messages).unwrap();
        assert_eq!(system.as_deref(), Some("sys"));
        assert_eq!(out[1]["role"], "assistant");
        assert_eq!(out[1]["content"][0]["type"], "tool_use");
        assert_eq!(out[1]["content"][0]["input"]["room"], "kitchen");
        assert_eq!(out[2]["role"], "user");
        assert_eq!(out[2]["content"][0]["type"], "tool_result");
    }

    #[test]
    fn gemini_contents_map_tool_results_back_to_function_names() {
        let mut assistant = super::Message::assistant("");
        assistant.tool_calls = Some(vec![super::ToolCall {
            id: "call-1".into(),
            kind: "function".into(),
            function: super::FnCall {
                name: "navigate".into(),
                arguments: "{\"room\":\"kitchen\"}".into(),
            },
        }]);
        let messages = vec![
            super::Message::system("sys"),
            super::Message::user("go"),
            assistant,
            super::Message::tool_result("call-1", "{\"ok\":true}"),
        ];
        let (system, contents) = super::build_gemini_contents(&messages).unwrap();
        assert_eq!(system.as_deref(), Some("sys"));
        assert_eq!(contents[1]["role"], "model");
        assert_eq!(contents[1]["parts"][0]["functionCall"]["name"], "navigate");
        assert_eq!(contents[2]["role"], "user");
        assert_eq!(
            contents[2]["parts"][0]["functionResponse"]["name"],
            "navigate"
        );
        assert_eq!(
            contents[2]["parts"][0]["functionResponse"]["response"]["ok"],
            true
        );
    }

    #[tokio::test]
    async fn responses_parser_reads_text_tool_call_and_usage() {
        let mut parser = super::ResponsesParser::default();
        let mut call = Call::start(None, "test", "test", "", "", true);
        let step = parser
            .push_line(
                &format!(
                    "data: {}",
                    json!({"type": "response.output_text.delta", "delta": "hi"})
                ),
                &mut call,
            )
            .unwrap();
        assert!(matches!(&step.items[0], VlmStreamItem::TextDelta(text) if text == "hi"));
        parser
            .push_line(
                &format!(
                    "data: {}",
                    json!({
                        "type": "response.output_item.added",
                        "item": {
                            "id": "item-1",
                            "type": "function_call",
                            "call_id": "call-1",
                            "name": "navigate",
                            "arguments": "",
                        },
                    })
                ),
                &mut call,
            )
            .unwrap();
        parser
            .push_line(
                &format!(
                    "data: {}",
                    json!({
                        "type": "response.function_call_arguments.delta",
                        "item_id": "item-1",
                        "delta": "{\"room\":\"kitchen\"}",
                    })
                ),
                &mut call,
            )
            .unwrap();
        let step = parser
            .push_line(
                &format!(
                    "data: {}",
                    json!({
                        "type": "response.completed",
                        "response": {
                            "model": "m",
                            "usage": {"input_tokens": 10, "output_tokens": 2},
                        },
                    })
                ),
                &mut call,
            )
            .unwrap();
        assert!(step.done);
        assert!(matches!(
            &step.items[0],
            VlmStreamItem::Usage(usage)
                if usage.prompt_tokens == 10 && usage.completion_tokens == 2
        ));
        let finish = parser.finish();
        assert!(matches!(
            &finish.items[0],
            VlmStreamItem::ToolCall(call)
                if call.id == "call-1" && call.function.arguments == "{\"room\":\"kitchen\"}"
        ));
        assert!(finish.complete);
    }

    #[tokio::test]
    async fn anthropic_parser_reads_text_usage_and_tool_use() {
        let mut parser = super::AnthropicParser::default();
        let mut call = Call::start(None, "test", "test", "", "", true);
        let mut items = Vec::new();
        for event in [
            json!({
                "type": "message_start",
                "message": {
                    "model": "claude",
                    "usage": {
                        "input_tokens": 10,
                        "output_tokens": 1,
                        "cache_read_input_tokens": 4,
                    },
                },
            }),
            json!({
                "type": "content_block_start",
                "index": 0,
                "content_block": {"type": "text", "text": ""},
            }),
            json!({
                "type": "content_block_delta",
                "index": 0,
                "delta": {"type": "text_delta", "text": "hi"},
            }),
            json!({
                "type": "content_block_start",
                "index": 1,
                "content_block": {"type": "tool_use", "id": "call-1", "name": "navigate", "input": {}},
            }),
            json!({
                "type": "content_block_delta",
                "index": 1,
                "delta": {"type": "input_json_delta", "partial_json": "{\"room\":\"kitchen\"}"},
            }),
            json!({
                "type": "message_delta",
                "delta": {"stop_reason": "tool_use"},
                "usage": {"output_tokens": 2},
            }),
            json!({"type": "message_stop"}),
        ] {
            let step = parser
                .push_line(&format!("data: {event}"), &mut call)
                .unwrap();
            if event.get("type") == Some(&json!("message_stop")) {
                assert!(step.done);
            }
            items.extend(step.items);
        }
        let finish = parser.finish();
        items.extend(finish.items);
        assert!(finish.complete);
        assert!(matches!(
            &items[0],
            VlmStreamItem::TextDelta(text) if text == "hi"
        ));
        assert!(matches!(
            &items[1],
            VlmStreamItem::Usage(usage)
                if usage.prompt_tokens == 14
                    && usage.completion_tokens == 2
                    && usage.cached_tokens == Some(4)
        ));
        assert!(matches!(
            &items[2],
            VlmStreamItem::ToolCall(call)
                if call.id == "call-1" && call.function.arguments == "{\"room\":\"kitchen\"}"
        ));
    }

    #[tokio::test]
    async fn gemini_parser_reads_text_usage_and_function_call() {
        let mut parser = super::GeminiParser::default();
        let mut call = Call::start(None, "test", "test", "", "", true);
        let step = parser
            .push_line(
                &format!(
                    "data: {}",
                    json!({
                        "modelVersion": "gemini",
                        "candidates": [{
                            "content": {"parts": [{"text": "hi"}]},
                        }],
                        "usageMetadata": {
                            "promptTokenCount": 10,
                            "candidatesTokenCount": 2,
                        },
                    })
                ),
                &mut call,
            )
            .unwrap();
        assert!(matches!(&step.items[0], VlmStreamItem::TextDelta(text) if text == "hi"));
        assert!(matches!(
            &step.items[1],
            VlmStreamItem::Usage(usage)
                if usage.prompt_tokens == 10 && usage.completion_tokens == 2
        ));
        let step = parser
            .push_line(
                &format!(
                    "data: {}",
                    json!({
                        "candidates": [{
                            "content": {"parts": [{
                                "functionCall": {"name": "navigate", "args": {"room": "kitchen"}},
                            }]},
                            "finishReason": "STOP",
                        }],
                    })
                ),
                &mut call,
            )
            .unwrap();
        assert!(step.done);
        let finish = parser.finish();
        assert!(finish.complete);
        assert!(matches!(
            &finish.items[0],
            VlmStreamItem::ToolCall(call)
                if call.function.name == "navigate"
                    && call.function.arguments.contains("\"room\":\"kitchen\"")
        ));
    }

    #[tokio::test]
    async fn responses_stream_runs_over_http() {
        use futures_util::StreamExt;
        use tokio::io::{AsyncReadExt, AsyncWriteExt};

        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let address = listener.local_addr().unwrap();
        let server = tokio::spawn(async move {
            let (mut socket, _) = listener.accept().await.unwrap();
            let mut request = Vec::new();
            let mut buf = [0; 4096];
            loop {
                let count = socket.read(&mut buf).await.unwrap();
                assert!(count > 0, "client closed before sending its request");
                request.extend_from_slice(&buf[..count]);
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
                        assert_eq!(body["store"], false);
                        assert_eq!(body["stream"], true);
                        assert_eq!(body["model"], "local-test");
                        assert_eq!(body["input"][0]["content"][0]["type"], "input_text");
                        let request_line = headers.lines().next().unwrap();
                        assert!(request_line.contains("/responses"), "{request_line}");
                        break;
                    }
                }
            }
            let body = [
                format!(
                    "data: {}\n\n",
                    json!({"type": "response.output_text.delta", "delta": "hi"})
                ),
                format!(
                    "data: {}\n\n",
                    json!({
                        "type": "response.completed",
                        "response": {
                            "model": "m",
                            "usage": {"input_tokens": 3, "output_tokens": 1},
                        },
                    })
                ),
            ]
            .concat();
            socket
                .write_all(
                    format!(
                        "HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\n\
                         Content-Length: {}\r\nConnection: close\r\n\r\n{body}",
                        body.len()
                    )
                    .as_bytes(),
                )
                .await
                .unwrap();
        });
        let client = super::VlmClient {
            inner: reqwest::Client::builder().no_proxy().build().unwrap(),
            api_base: format!("http://{address}"),
            api_key: "local-test".into(),
            model: "local-test".into(),
            protocol: crate::config::Protocol::OpenAiResponses,
            reasoning_effort: None,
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
                    report: &|_| {},
                },
            )
            .await
            .unwrap();
        let items: Vec<_> = stream.collect().await;
        server.await.unwrap();
        assert!(
            items
                .iter()
                .any(|item| matches!(item, Ok(VlmStreamItem::TextDelta(text)) if text == "hi"))
        );
        assert!(items.iter().any(|item| matches!(
            item,
            Ok(VlmStreamItem::Usage(usage)) if usage.prompt_tokens == 3
        )));
        assert!(matches!(items.last(), Some(Ok(VlmStreamItem::Finish))));
    }

    fn sse(value: serde_json::Value) -> String {
        format!("data: {value}\n\n")
    }

    async fn responses_stream_items(body: String) -> Vec<anyhow::Result<VlmStreamItem>> {
        use futures_util::StreamExt;
        use tokio::io::{AsyncReadExt, AsyncWriteExt};

        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let address = listener.local_addr().unwrap();
        let server = tokio::spawn(async move {
            let (mut socket, _) = listener.accept().await.unwrap();
            let mut request = Vec::new();
            let mut buf = [0; 4096];
            loop {
                let count = socket.read(&mut buf).await.unwrap();
                assert!(count > 0, "client closed before sending its request");
                request.extend_from_slice(&buf[..count]);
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
                        break;
                    }
                }
            }
            socket
                .write_all(
                    format!(
                        "HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\n\
                         Content-Length: {}\r\nConnection: close\r\n\r\n{body}",
                        body.len()
                    )
                    .as_bytes(),
                )
                .await
                .unwrap();
        });
        let client = super::VlmClient {
            inner: reqwest::Client::builder().no_proxy().build().unwrap(),
            api_base: format!("http://{address}"),
            api_key: "local-test".into(),
            model: "local-test".into(),
            protocol: crate::config::Protocol::OpenAiResponses,
            reasoning_effort: None,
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
                    report: &|_| {},
                },
            )
            .await
            .unwrap();
        let items = stream.collect().await;
        server.await.unwrap();
        items
    }

    fn partial_function_call() -> Vec<String> {
        vec![
            sse(json!({
                "type": "response.output_item.added",
                "item": {
                    "type": "function_call",
                    "id": "item-1",
                    "call_id": "call-1",
                    "name": "navigate",
                    "arguments": "",
                },
            })),
            sse(json!({
                "type": "response.function_call_arguments.delta",
                "item_id": "item-1",
                "delta": "{",
            })),
        ]
    }

    #[tokio::test]
    async fn responses_incomplete_discards_partial_tool_call() {
        let body = partial_function_call()
            .into_iter()
            .chain([sse(json!({
                "type": "response.incomplete",
                "response": {
                    "status": "incomplete",
                    "incomplete_details": {"reason": "max_output_tokens"},
                },
            }))])
            .collect::<String>();
        let items = responses_stream_items(body).await;
        assert!(
            !items
                .iter()
                .any(|item| matches!(item, Ok(VlmStreamItem::ToolCall(_))))
        );
        assert!(
            !items
                .iter()
                .any(|item| matches!(item, Ok(VlmStreamItem::Finish)))
        );
        assert!(items.iter().any(|item| matches!(
            item,
            Err(error)
                if error.to_string().contains("incomplete")
                    && error.to_string().contains("max_output_tokens")
        )));
    }

    #[tokio::test]
    async fn responses_eof_discards_partial_tool_call() {
        let body = partial_function_call().concat();
        let items = responses_stream_items(body).await;
        assert!(
            !items
                .iter()
                .any(|item| matches!(item, Ok(VlmStreamItem::ToolCall(_))))
        );
        assert!(
            !items
                .iter()
                .any(|item| matches!(item, Ok(VlmStreamItem::Finish)))
        );
        assert!(items.iter().any(|item| matches!(
            item,
            Err(error) if error.to_string().contains("finish marker")
        )));
    }

    #[tokio::test]
    async fn responses_completed_emits_valid_tool_call() {
        let body = partial_function_call()
            .into_iter()
            .enumerate()
            .map(|(index, line)| {
                if index == 1 {
                    sse(json!({
                        "type": "response.function_call_arguments.delta",
                        "item_id": "item-1",
                        "delta": "{}",
                    }))
                } else {
                    line
                }
            })
            .chain([sse(json!({
                "type": "response.completed",
                "response": {
                    "model": "m",
                    "usage": {"input_tokens": 3, "output_tokens": 1},
                },
            }))])
            .collect::<String>();
        let items = responses_stream_items(body).await;
        assert!(items.iter().all(|item| item.is_ok()));
        assert!(items.iter().any(|item| matches!(
            item,
            Ok(VlmStreamItem::ToolCall(call))
                if call.id == "call-1" && call.function.arguments == "{}"
        )));
        assert!(matches!(items.last(), Some(Ok(VlmStreamItem::Finish))));
    }

    #[tokio::test]
    async fn responses_completed_rejects_invalid_tool_arguments() {
        let body = partial_function_call()
            .into_iter()
            .chain([sse(json!({
                "type": "response.completed",
                "response": {"model": "m"},
            }))])
            .collect::<String>();
        let items = responses_stream_items(body).await;
        assert!(
            !items
                .iter()
                .any(|item| matches!(item, Ok(VlmStreamItem::ToolCall(_))))
        );
        assert!(
            !items
                .iter()
                .any(|item| matches!(item, Ok(VlmStreamItem::Finish)))
        );
        assert!(items.iter().any(|item| matches!(
            item,
            Err(error) if error.to_string().contains("invalid JSON arguments")
        )));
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
