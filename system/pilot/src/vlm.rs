// SPDX-License-Identifier: MulanPSL-2.0
// Author: wheatfox <wheatfox17@icloud.com>
//
// Embedded streaming model client. The catalog entry selects Chat
// Completions, Responses, Anthropic Messages or Gemini generateContent; the
// planner consumes one protocol-neutral stream of text, reasoning, tool calls
// and usage.
use crate::config::{Protocol, VlmConfig};
use anyhow::Result;
use futures_util::stream::Stream;
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::path::PathBuf;
use std::pin::Pin;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::task::{Context as TaskContext, Poll};
use std::time::Duration;
use uuid::Uuid;

mod anthropic;
mod chat;
mod gemini;
mod responses;
mod schema;
mod stream;

pub(crate) use stream::ConnectionRetries;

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
}

#[cfg(test)]
mod tests;
