// SPDX-License-Identifier: MulanPSL-2.0
//
// Runtime model catalog, per-session overrides, live context window breakdown,
// compaction lifecycle records, and real-time LLM/network telemetry emitted to
// opt-in clients via Pilot status events.

use crate::history;
use crate::planner::{CONTEXT_RESERVE_TOKENS, HistoryBudget};
use crate::tasks::TaskTable;
use crate::vlm::{ContextWindowInfo, Message, VlmClient, VlmUsage};
use anyhow::{Context, Result, bail};
use robonix_llm_catalog::{ModelSpec, api_key_for, catalog_from_env};
use robonix_pilot::config::VlmConfig;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap};
use std::sync::Arc;
use tokio::sync::Mutex;

/// Prefix for structured JSON runtime metadata carried inside `SessionStatusEvent.message`
/// when the caller opts in with `context_json.pilot_telemetry = true` or invokes a
/// `pilot_control` action.
pub const PILOT_META_PREFIX: &str = "__robonix_pilot_meta__:";

/// Rough token estimate for one inline vision image attached to a history message.
const INLINE_IMAGE_TOKENS_ESTIMATE: usize = 1_024;

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CatalogModelInfo {
    pub id: String,
    pub model: String,
    pub provider: String,
    pub context_window_tokens: Option<usize>,
    pub features: BTreeMap<String, bool>,
    pub latency_p95_ms: Option<f64>,
    pub price_input_per_mtok: f64,
    pub price_output_per_mtok: f64,
    pub available: bool,
    pub missing_api_key_env: Option<String>,
    pub is_default: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default, PartialEq)]
pub struct ActiveModelInfo {
    pub id: String,
    pub model: String,
    pub provider: String,
    pub reasoning_effort: Option<String>,
    pub temperature: Option<f32>,
    pub max_tokens: Option<u32>,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct SessionRuntimeOverrides {
    /// Selected catalog model id (`None` or empty means Pilot startup default).
    pub model_id: Option<String>,
    /// `Some(Some(val))` = explicit effort; `Some(None)` = explicitly auto/default; `None` = unset.
    pub reasoning_effort: Option<Option<String>>,
    /// `Some(Some(val))` = explicit temperature; `Some(None)` = reset to auto; `None` = unset.
    pub temperature: Option<Option<f32>>,
    /// `Some(Some(val))` = explicit max_tokens; `Some(None)` = reset to auto; `None` = unset.
    pub max_tokens: Option<Option<u32>>,
}

impl SessionRuntimeOverrides {
    pub fn merge_from(&mut self, incoming: SessionRuntimeOverrides) {
        if let Some(model_id) = incoming.model_id {
            let trimmed = model_id.trim();
            if trimmed.is_empty() || trimmed.eq_ignore_ascii_case("default") {
                self.model_id = None;
            } else {
                self.model_id = Some(trimmed.to_string());
            }
        }
        if let Some(effort) = incoming.reasoning_effort {
            self.reasoning_effort = Some(effort);
        }
        if let Some(temp) = incoming.temperature {
            self.temperature = Some(temp);
        }
        if let Some(max_tok) = incoming.max_tokens {
            self.max_tokens = Some(max_tok);
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ContextBreakdownItem {
    pub key: String,
    pub label: String,
    pub tokens: usize,
    pub pct: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CompactionRecord {
    pub before_tokens: usize,
    pub after_tokens: usize,
    pub saved_tokens: usize,
    pub saved_pct: f64,
    pub before_messages: usize,
    pub after_messages: usize,
    pub evicted_messages: usize,
    pub pinned_messages: usize,
    pub summarized: bool,
    pub trigger: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default, PartialEq)]
pub struct ContextTelemetrySnapshot {
    pub window_tokens: Option<usize>,
    pub window_source: String,
    pub used_tokens: usize,
    pub used_pct: Option<f64>,
    pub reserve_tokens: usize,
    pub history_room_tokens: Option<usize>,
    pub prompt_tokens_actual: Option<u64>,
    pub completion_tokens_actual: Option<u64>,
    pub cached_tokens_actual: Option<u64>,
    pub breakdown: Vec<ContextBreakdownItem>,
    pub history_message_count: usize,
    pub image_count: usize,
    pub compaction_count: u64,
    pub compaction_state: String,
    pub last_compaction: Option<CompactionRecord>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct TurnTelemetryMetrics {
    pub ttft_ms: Option<u64>,
    pub latency_ms: Option<u64>,
    pub tokens_per_sec: Option<f64>,
    pub cache_hit_pct: Option<f64>,
    pub session_cache_hit_pct: Option<f64>,
    pub reasoning_ms: Option<u64>,
    pub prompt_tokens: Option<u64>,
    pub cached_tokens: Option<u64>,
    pub completion_tokens: Option<u64>,
    pub health: String,
    pub health_detail: Option<String>,
    pub total_requests: u64,
    pub recovered_errors: u64,
    pub connection_retries: u64,
    pub output_retries: u64,
    pub consecutive_errors: u64,
}

impl Default for TurnTelemetryMetrics {
    fn default() -> Self {
        Self {
            ttft_ms: None,
            latency_ms: None,
            tokens_per_sec: None,
            cache_hit_pct: None,
            session_cache_hit_pct: None,
            reasoning_ms: None,
            prompt_tokens: None,
            cached_tokens: None,
            completion_tokens: None,
            health: "stable".to_string(),
            health_detail: None,
            total_requests: 0,
            recovered_errors: 0,
            connection_retries: 0,
            output_retries: 0,
            consecutive_errors: 0,
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct PromptSectionTokens {
    pub system_prompt: usize,
    pub capabilities: usize,
    pub robot_state: usize,
    pub task_board: usize,
}

#[derive(Debug, Clone, Default)]
pub struct SessionTelemetryState {
    pub metrics: TurnTelemetryMetrics,
    pub context: ContextTelemetrySnapshot,
    pub last_sections: PromptSectionTokens,
    pub cumulative_prompt_tokens: u64,
    pub cumulative_cached_tokens: u64,
    pub compaction_count: u64,
    pub last_compaction: Option<CompactionRecord>,
}

impl SessionTelemetryState {
    pub fn record_usage(&mut self, usage: &VlmUsage, generation_secs: Option<f64>) {
        self.metrics.prompt_tokens = Some(usage.prompt_tokens);
        self.metrics.cached_tokens = usage.cached_tokens;
        self.metrics.completion_tokens = Some(usage.completion_tokens);

        if usage.prompt_tokens > 0
            && let Some(cached) = usage.cached_tokens
        {
            self.cumulative_prompt_tokens = self
                .cumulative_prompt_tokens
                .saturating_add(usage.prompt_tokens);
            self.cumulative_cached_tokens = self
                .cumulative_cached_tokens
                .saturating_add(cached.min(usage.prompt_tokens));
            let pct = (cached.min(usage.prompt_tokens) as f64 / usage.prompt_tokens as f64) * 100.0;
            self.metrics.cache_hit_pct = Some(round1(pct));
            if self.cumulative_prompt_tokens > 0 {
                let sess_pct = (self.cumulative_cached_tokens as f64
                    / self.cumulative_prompt_tokens as f64)
                    * 100.0;
                self.metrics.session_cache_hit_pct = Some(round1(sess_pct));
            }
        }
        if let Some(secs) = generation_secs
            && secs > 0.01
            && usage.completion_tokens > 0
        {
            self.metrics.tokens_per_sec = Some(round1(usage.completion_tokens as f64 / secs));
        }

        self.context.prompt_tokens_actual = Some(usage.prompt_tokens);
        self.context.completion_tokens_actual = Some(usage.completion_tokens);
        self.context.cached_tokens_actual = usage.cached_tokens;
        if let Some(window) = self.context.window_tokens
            && window > 0
        {
            let actual = usage.prompt_tokens as usize;
            if actual > 0 {
                self.context.used_tokens = actual;
                self.context.used_pct = Some(round1((actual as f64 / window as f64) * 100.0));
            }
        }
    }

    pub fn mark_recovered(&mut self, detail: impl Into<String>, is_connection: bool) {
        self.metrics.recovered_errors = self.metrics.recovered_errors.saturating_add(1);
        if is_connection {
            self.metrics.connection_retries = self.metrics.connection_retries.saturating_add(1);
        } else {
            self.metrics.output_retries = self.metrics.output_retries.saturating_add(1);
        }
        self.metrics.consecutive_errors = self.metrics.consecutive_errors.saturating_add(1);
        self.metrics.health = "recovering".to_string();
        self.metrics.health_detail = Some(detail.into());
    }

    pub fn mark_success(&mut self) {
        self.metrics.consecutive_errors = 0;
        if self.metrics.recovered_errors > 0 && self.metrics.health == "recovering" {
            self.metrics.health = "stable".to_string();
            self.metrics.health_detail = Some(format!(
                "Recovered automatically ({} total)",
                self.metrics.recovered_errors
            ));
        } else {
            self.metrics.health = "stable".to_string();
            self.metrics.health_detail = None;
        }
    }

    pub fn mark_error(&mut self, detail: impl Into<String>) {
        self.metrics.health = "error".to_string();
        self.metrics.health_detail = Some(detail.into());
        self.metrics.consecutive_errors = self.metrics.consecutive_errors.saturating_add(1);
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PilotRuntimeMeta {
    #[serde(rename = "type")]
    pub kind: String,
    pub model: ActiveModelInfo,
    pub available_models: Vec<CatalogModelInfo>,
    pub context: ContextTelemetrySnapshot,
    pub telemetry: TurnTelemetryMetrics,
}

pub fn encode_pilot_meta(meta: &PilotRuntimeMeta) -> String {
    match serde_json::to_string(meta) {
        Ok(json) => format!("{PILOT_META_PREFIX}{json}"),
        Err(_) => format!("{PILOT_META_PREFIX}{{}}"),
    }
}

pub fn format_tokens_short(tokens: usize) -> String {
    if tokens >= 1_000_000 {
        format!("{:.1}M", tokens as f64 / 1_000_000.0)
    } else if tokens >= 10_000 {
        format!("{:.0}k", tokens as f64 / 1_000.0)
    } else if tokens >= 1_000 {
        format!("{:.1}k", tokens as f64 / 1_000.0)
    } else {
        tokens.to_string()
    }
}

pub fn round1(v: f64) -> f64 {
    (v * 10.0).round() / 10.0
}

fn pct_of(tokens: usize, denom: usize) -> f64 {
    if denom == 0 {
        0.0
    } else {
        round1((tokens as f64 / denom as f64) * 100.0)
    }
}

/// Compute a detailed, Claude/Codex-style context breakdown snapshot for the session.
pub fn compute_context_snapshot(
    history: &[Message],
    tasks: &TaskTable,
    budget: &HistoryBudget,
    sections: &PromptSectionTokens,
    telemetry: &SessionTelemetryState,
    compaction_state: &str,
) -> ContextTelemetrySnapshot {
    let mut history_summary_tokens = 0usize;
    let mut history_messages_tokens = 0usize;
    let mut tool_results_tokens = 0usize;
    let mut image_count = 0usize;

    for msg in history {
        let text_toks = history::tokens(msg);
        let has_image = msg.image_base64.as_deref().is_some_and(|s| !s.is_empty());
        if has_image {
            image_count += 1;
        }
        let img_toks = if has_image {
            INLINE_IMAGE_TOKENS_ESTIMATE
        } else {
            0
        };
        let content = msg.content.as_deref().unwrap_or("");
        if content.starts_with(history::SUMMARY_LABEL) {
            history_summary_tokens = history_summary_tokens.saturating_add(text_toks);
        } else if msg.role == "tool"
            || has_image
            || content.starts_with("Executor feedback scope:")
            || content.starts_with("Pilot harness dispatch record")
            || content.starts_with("Executor repeat result:")
        {
            tool_results_tokens = tool_results_tokens
                .saturating_add(text_toks)
                .saturating_add(img_toks);
        } else {
            history_messages_tokens = history_messages_tokens.saturating_add(text_toks);
        }
    }

    let task_board_tokens = if sections.task_board > 0 {
        sections.task_board
    } else {
        let board = tasks.board();
        board.len().div_ceil(4)
    };

    let non_history_tokens = sections
        .system_prompt
        .saturating_add(sections.capabilities)
        .saturating_add(sections.robot_state)
        .saturating_add(task_board_tokens);
    let history_tokens = history_summary_tokens
        .saturating_add(history_messages_tokens)
        .saturating_add(tool_results_tokens);
    let estimated_used = non_history_tokens.saturating_add(history_tokens);

    let window = budget.context_window_tokens;
    let denom = window.unwrap_or(estimated_used.saturating_add(CONTEXT_RESERVE_TOKENS).max(1));
    let reserve_tokens = if window.is_some() {
        CONTEXT_RESERVE_TOKENS
    } else {
        0
    };
    let history_room_tokens = budget.room(non_history_tokens);

    let breakdown = vec![
        ContextBreakdownItem {
            key: "system_prompt".to_string(),
            label: "System & RTDL Protocol".to_string(),
            tokens: sections.system_prompt,
            pct: pct_of(sections.system_prompt, denom),
        },
        ContextBreakdownItem {
            key: "capabilities".to_string(),
            label: "Capabilities & Docs".to_string(),
            tokens: sections.capabilities,
            pct: pct_of(sections.capabilities, denom),
        },
        ContextBreakdownItem {
            key: "robot_state".to_string(),
            label: "Robot Body & Live State".to_string(),
            tokens: sections.robot_state,
            pct: pct_of(sections.robot_state, denom),
        },
        ContextBreakdownItem {
            key: "history_summary".to_string(),
            label: "Compacted Summary".to_string(),
            tokens: history_summary_tokens,
            pct: pct_of(history_summary_tokens, denom),
        },
        ContextBreakdownItem {
            key: "history_messages".to_string(),
            label: "Conversation".to_string(),
            tokens: history_messages_tokens,
            pct: pct_of(history_messages_tokens, denom),
        },
        ContextBreakdownItem {
            key: "tool_results".to_string(),
            label: "Tool Results & Vision".to_string(),
            tokens: tool_results_tokens,
            pct: pct_of(tool_results_tokens, denom),
        },
        ContextBreakdownItem {
            key: "task_board".to_string(),
            label: "Task Board".to_string(),
            tokens: task_board_tokens,
            pct: pct_of(task_board_tokens, denom),
        },
        ContextBreakdownItem {
            key: "reserve".to_string(),
            label: "Response Reserve".to_string(),
            tokens: reserve_tokens,
            pct: pct_of(reserve_tokens, denom),
        },
    ];

    let used_pct = window.map(|limit| pct_of(estimated_used, limit));

    ContextTelemetrySnapshot {
        window_tokens: window,
        window_source: budget.context_window_source.to_string(),
        used_tokens: estimated_used,
        used_pct,
        reserve_tokens,
        history_room_tokens,
        prompt_tokens_actual: telemetry.context.prompt_tokens_actual,
        completion_tokens_actual: telemetry.context.completion_tokens_actual,
        cached_tokens_actual: telemetry.context.cached_tokens_actual,
        breakdown,
        history_message_count: history.len(),
        image_count,
        compaction_count: telemetry.compaction_count,
        compaction_state: compaction_state.to_string(),
        last_compaction: telemetry.last_compaction.clone(),
    }
}

#[derive(Clone)]
struct CachedModelEntry {
    vlm: VlmClient,
    budget: HistoryBudget,
    provider: String,
    model: String,
}

/// Manages Pilot startup default model + dynamic selection from `ROBONIX_LLM_CATALOG`.
pub struct RuntimeCatalog {
    default_id: String,
    default_provider: String,
    default_cfg: VlmConfig,
    default_vlm: VlmClient,
    default_budget: HistoryBudget,
    cache: Mutex<HashMap<String, CachedModelEntry>>,
}

impl RuntimeCatalog {
    pub fn new(
        default_cfg: VlmConfig,
        default_vlm: VlmClient,
        default_budget: HistoryBudget,
    ) -> Self {
        let default_id = default_cfg
            .catalog_id
            .clone()
            .filter(|s| !s.trim().is_empty())
            .unwrap_or_else(|| default_cfg.model.clone());
        let default_provider = infer_provider(&default_cfg);
        Self {
            default_id,
            default_provider,
            default_cfg,
            default_vlm,
            default_budget,
            cache: Mutex::new(HashMap::new()),
        }
    }

    #[allow(dead_code)]
    pub fn from_client(vlm: VlmClient, budget: HistoryBudget) -> Self {
        let cfg = VlmConfig {
            upstream: String::new(),
            api_key: String::new(),
            model: vlm.model().to_string(),
            reasoning_effort: vlm.reasoning_effort().map(str::to_string),
            catalog_id: None,
            context_window_tokens: budget.context_window_tokens,
            api_format: "openai".to_string(),
        };
        Self::new(cfg, vlm, budget)
    }

    /// List all `openai-chat` models in the configured local catalog plus Pilot's startup default.
    pub fn list_models(&self) -> Vec<CatalogModelInfo> {
        let mut out = Vec::new();
        let mut saw_default = false;

        if let Ok(Some(catalog)) = catalog_from_env() {
            for spec in &catalog.models {
                if spec.protocol != "openai-chat" {
                    continue;
                }
                let is_default = spec.id == self.default_id
                    || (self.default_cfg.catalog_id.is_none()
                        && spec.model == self.default_cfg.model);
                if is_default {
                    saw_default = true;
                }
                let key = api_key_for(spec);
                let missing_api_key_env = match &spec.api_key_env {
                    Some(env_name) if key.is_empty() => Some(env_name.clone()),
                    _ => None,
                };
                out.push(CatalogModelInfo {
                    id: spec.id.clone(),
                    model: spec.model.clone(),
                    provider: spec.provider.clone(),
                    context_window_tokens: spec.context.map(|c| c as usize).or({
                        if is_default {
                            self.default_budget.context_window_tokens
                        } else {
                            None
                        }
                    }),
                    features: spec.features.clone(),
                    latency_p95_ms: spec.latency_p95_ms,
                    price_input_per_mtok: spec.price_input_per_mtok,
                    price_output_per_mtok: spec.price_output_per_mtok,
                    available: missing_api_key_env.is_none(),
                    missing_api_key_env,
                    is_default,
                });
            }
        }

        if !saw_default {
            out.insert(
                0,
                CatalogModelInfo {
                    id: self.default_id.clone(),
                    model: self.default_cfg.model.clone(),
                    provider: self.default_provider.clone(),
                    context_window_tokens: self.default_budget.context_window_tokens,
                    features: BTreeMap::new(),
                    latency_p95_ms: None,
                    price_input_per_mtok: 0.0,
                    price_output_per_mtok: 0.0,
                    available: true,
                    missing_api_key_env: None,
                    is_default: true,
                },
            );
        }

        out
    }

    /// Resolve a `VlmClient`, `HistoryBudget`, and `ActiveModelInfo` for a session's overrides.
    pub async fn resolve_for_session(
        &self,
        overrides: &SessionRuntimeOverrides,
    ) -> Result<(VlmClient, HistoryBudget, ActiveModelInfo)> {
        let requested_id = overrides
            .model_id
            .as_deref()
            .map(str::trim)
            .filter(|s| !s.is_empty() && !s.eq_ignore_ascii_case("default"));

        let (base_vlm, budget, active_id, provider, model_name) = match requested_id {
            None => (
                self.default_vlm.clone(),
                self.default_budget.clone(),
                self.default_id.clone(),
                self.default_provider.clone(),
                self.default_cfg.model.clone(),
            ),
            Some(id) if id == self.default_id => (
                self.default_vlm.clone(),
                self.default_budget.clone(),
                self.default_id.clone(),
                self.default_provider.clone(),
                self.default_cfg.model.clone(),
            ),
            Some(id) => {
                if let Some(cached) = self.cache.lock().await.get(id).cloned() {
                    (
                        cached.vlm,
                        cached.budget,
                        id.to_string(),
                        cached.provider,
                        cached.model,
                    )
                } else {
                    let entry = self.build_catalog_entry(id).await?;
                    let mut cache = self.cache.lock().await;
                    cache.insert(id.to_string(), entry.clone());
                    (
                        entry.vlm,
                        entry.budget,
                        id.to_string(),
                        entry.provider,
                        entry.model,
                    )
                }
            }
        };

        let reasoning_effort = match &overrides.reasoning_effort {
            Some(explicit) => explicit.clone(),
            None => base_vlm.reasoning_effort().map(str::to_string),
        };
        let temperature = match overrides.temperature {
            Some(explicit) => explicit,
            None => base_vlm.temperature(),
        };
        let max_tokens = match overrides.max_tokens {
            Some(explicit) => explicit,
            None => base_vlm.max_tokens(),
        };

        let effective_vlm = base_vlm.with_overrides(
            Some(reasoning_effort.clone()),
            Some(temperature),
            Some(max_tokens),
        );
        let active = ActiveModelInfo {
            id: active_id,
            model: model_name,
            provider,
            reasoning_effort,
            temperature,
            max_tokens,
        };
        Ok((effective_vlm, budget, active))
    }

    async fn build_catalog_entry(&self, model_id: &str) -> Result<CachedModelEntry> {
        let catalog = catalog_from_env()
            .context("load ROBONIX_LLM_CATALOG")?
            .ok_or_else(|| {
                anyhow::anyhow!(
                    "model {model_id:?} was requested, but ROBONIX_LLM_CATALOG is not configured on Pilot"
                )
            })?;
        let spec: &ModelSpec = catalog
            .model(model_id)
            .with_context(|| format!("model {model_id:?} is not in Pilot model catalog"))?;
        if spec.protocol != "openai-chat" {
            bail!(
                "catalog model {:?} uses protocol {:?}; Pilot currently supports openai-chat",
                spec.id,
                spec.protocol
            );
        }
        let api_key = api_key_for(spec);
        if let Some(env_name) = &spec.api_key_env
            && api_key.is_empty()
        {
            bail!(
                "catalog model {:?} requires environment variable {} to be set on the robot",
                spec.id,
                env_name
            );
        }
        let cfg = VlmConfig {
            upstream: spec.base_url.clone(),
            api_key,
            model: spec.model.clone(),
            reasoning_effort: self.default_cfg.reasoning_effort.clone(),
            catalog_id: Some(spec.id.clone()),
            context_window_tokens: spec.context.map(|c| c as usize),
            api_format: "openai".to_string(),
        };
        let vlm = VlmClient::new(&cfg);
        let window_info: ContextWindowInfo = if spec.context.is_some() {
            ContextWindowInfo {
                tokens: spec.context.map(|c| c as usize),
                source: "catalog",
                matched_model_id: Some(spec.model.clone()),
            }
        } else {
            tokio::time::timeout(std::time::Duration::from_secs(3), vlm.context_window_info())
                .await
                .unwrap_or(ContextWindowInfo {
                    tokens: None,
                    source: "unavailable",
                    matched_model_id: None,
                })
        };
        let budget = HistoryBudget::new(window_info.tokens, window_info.source);
        Ok(CachedModelEntry {
            vlm,
            budget,
            provider: spec.provider.clone(),
            model: spec.model.clone(),
        })
    }
}

fn infer_provider(cfg: &VlmConfig) -> String {
    if let Ok(Some(catalog)) = catalog_from_env()
        && let Some(id) = &cfg.catalog_id
        && let Ok(spec) = catalog.model(id)
    {
        return spec.provider.clone();
    }
    let lower = cfg.upstream.to_ascii_lowercase();
    if lower.contains("deepseek") {
        "deepseek".to_string()
    } else if lower.contains("openai.com") {
        "openai".to_string()
    } else if lower.contains("anthropic") {
        "anthropic".to_string()
    } else if lower.contains("dashscope") || lower.contains("aliyuncs") {
        "dashscope".to_string()
    } else if lower.contains("openrouter") {
        "openrouter".to_string()
    } else if lower.contains("generativelanguage.googleapis") {
        "google".to_string()
    } else if lower.contains("127.0.0.1") || lower.contains("localhost") {
        "local".to_string()
    } else {
        "custom".to_string()
    }
}

/// Shared runtime handle passed from `service.rs` into `planner.rs`.
pub struct TurnRuntimeContext {
    pub active_model: ActiveModelInfo,
    pub available_models: Vec<CatalogModelInfo>,
    pub telemetry: Arc<Mutex<SessionTelemetryState>>,
    pub emit_telemetry: bool,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn format_tokens_short_formats_ranges() {
        assert_eq!(format_tokens_short(850), "850");
        assert_eq!(format_tokens_short(1_450), "1.4k");
        assert_eq!(format_tokens_short(24_600), "25k");
        assert_eq!(format_tokens_short(1_250_000), "1.2M");
    }

    #[test]
    fn compute_context_snapshot_breaks_down_sections_and_images() {
        let history = vec![
            Message::user(&format!(
                "{}\nEarlier summary text.",
                history::SUMMARY_LABEL
            )),
            Message::user("Move forward"),
            Message::assistant("Moving forward now."),
            Message::tool_result("call-1", "ok: moved 1m"),
            Message::user_with_image("camera frame", "AAAA".to_string()),
        ];
        let tasks = TaskTable::default();
        let budget = HistoryBudget::new(Some(100_000), "catalog");
        let sections = PromptSectionTokens {
            system_prompt: 2_000,
            capabilities: 5_000,
            robot_state: 1_500,
            task_board: 200,
        };
        let telemetry = SessionTelemetryState::default();
        let snap =
            compute_context_snapshot(&history, &tasks, &budget, &sections, &telemetry, "idle");
        assert_eq!(snap.window_tokens, Some(100_000));
        assert_eq!(snap.history_message_count, 5);
        assert_eq!(snap.image_count, 1);
        assert_eq!(snap.reserve_tokens, CONTEXT_RESERVE_TOKENS);
        assert!(snap.used_tokens > 8_700 + INLINE_IMAGE_TOKENS_ESTIMATE);
        assert!(
            snap.breakdown
                .iter()
                .any(|b| b.key == "system_prompt" && b.tokens == 2_000)
        );
        assert!(
            snap.breakdown
                .iter()
                .any(|b| b.key == "history_summary" && b.tokens > 0)
        );
        assert!(
            snap.breakdown
                .iter()
                .any(|b| b.key == "tool_results" && b.tokens >= INLINE_IMAGE_TOKENS_ESTIMATE)
        );
    }

    #[test]
    fn session_telemetry_tracks_cache_hit_rate_and_speed() {
        let mut state = SessionTelemetryState::default();
        state.context.window_tokens = Some(100_000);
        state.record_usage(
            &VlmUsage {
                prompt_tokens: 10_000,
                completion_tokens: 200,
                cached_tokens: Some(8_500),
                model: Some("deepseek-flash".to_string()),
            },
            Some(4.0),
        );
        assert_eq!(state.metrics.cache_hit_pct, Some(85.0));
        assert_eq!(state.metrics.session_cache_hit_pct, Some(85.0));
        assert_eq!(state.metrics.tokens_per_sec, Some(50.0));
        assert_eq!(state.context.used_tokens, 10_000);
        assert_eq!(state.context.used_pct, Some(10.0));
    }
}
