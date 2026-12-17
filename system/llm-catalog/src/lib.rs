// SPDX-License-Identifier: MulanPSL-2.0
//! Feature catalog and model resolver for Robonix consumers.
//!
//! The catalog is the single source of truth for what a model can do and how
//! to connect to it.  `ModelCatalog::resolve` filters by feature and
//! returns every matching model in preference order; the consumer
//! connects to the first one directly.  This crate does not proxy traffic,
//! track health or manage keys.
use std::cmp::Ordering;
use std::collections::{BTreeMap, HashSet};
use std::path::Path;

use anyhow::{Context, Result, bail};
use serde::de::{self, Deserializer};
use serde::{Deserialize, Serialize};

/// Wire protocols a consumer in this repository can speak. A model entry names
/// exactly one; a consumer requests the one its client implements. Keep this
/// list in sync with `PROTOCOLS` in `robonix_api/llm/catalog.py`.
pub const PROTOCOLS: &[&str] = &[
    "openai-chat",
    "openai-responses",
    "anthropic-messages",
    "gemini-generate-content",
    "openrouter-decisions",
];

/// Protocol a model and consumer use when the catalog does not name one.
pub const DEFAULT_PROTOCOL: &str = "openai-chat";

/// One concrete model endpoint a consumer can connect to.
#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct ModelSpec {
    /// Stable identifier used by the catalog and by `resolve` results.
    pub id: String,
    /// Provider family, for diagnostics; the resolver does not match on it.
    pub provider: String,
    /// Base URL for the entry's protocol; a consumer appends its protocol path.
    pub base_url: String,
    /// Model name sent in the request body.
    pub model: String,
    /// Name of the environment variable holding the API key; never the key.
    /// `None` means the endpoint needs no credential, e.g. local vLLM/Ollama.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub api_key_env: Option<String>,
    /// Feature flags such as `vision`, `tools` or `json_schema`.
    #[serde(default, deserialize_with = "deserialize_features")]
    pub features: BTreeMap<String, bool>,
    /// Context window in tokens; `None` means the catalog sets no limit.
    #[serde(default)]
    pub context: Option<u64>,
    /// Estimated p95 latency in milliseconds, used for ranking.
    #[serde(default)]
    pub latency_p95_ms: Option<f64>,
    /// Input price in USD per million tokens.
    #[serde(default)]
    pub price_input_per_mtok: f64,
    /// Output price in USD per million tokens.
    #[serde(default)]
    pub price_output_per_mtok: f64,
    /// Wire protocol the consumer must speak, such as `openai-chat` or
    /// `openrouter-decisions`; requirements must match it exactly.
    #[serde(
        default = "default_protocol",
        deserialize_with = "deserialize_protocol"
    )]
    pub protocol: String,
}

fn default_protocol() -> String {
    DEFAULT_PROTOCOL.to_owned()
}

/// Treat a missing `features` field as empty, but reject an explicit `null`.
fn deserialize_features<'de, D>(
    deserializer: D,
) -> std::result::Result<BTreeMap<String, bool>, D::Error>
where
    D: Deserializer<'de>,
{
    Option::<BTreeMap<String, bool>>::deserialize(deserializer)?
        .ok_or_else(|| de::Error::custom("model.features must be an object"))
}

/// Treat a missing `protocol` as the default, but reject an explicit `null`.
fn deserialize_protocol<'de, D>(deserializer: D) -> std::result::Result<String, D::Error>
where
    D: Deserializer<'de>,
{
    Option::<String>::deserialize(deserializer)?
        .ok_or_else(|| de::Error::custom("model.protocol must not be null"))
}

impl ModelSpec {
    #[must_use]
    pub fn supports(&self, feature: &str) -> bool {
        self.features.get(feature).copied().unwrap_or(false)
    }
}

/// Order two models by the catalog's preference: latency, combined token
/// price, then id.
fn preference_cmp(left: &ModelSpec, right: &ModelSpec) -> Ordering {
    let left_latency = left.latency_p95_ms.unwrap_or(f64::INFINITY);
    let right_latency = right.latency_p95_ms.unwrap_or(f64::INFINITY);
    let left_price = left.price_input_per_mtok + left.price_output_per_mtok;
    let right_price = right.price_input_per_mtok + right.price_output_per_mtok;
    left_latency
        .total_cmp(&right_latency)
        .then(left_price.total_cmp(&right_price))
        .then_with(|| left.id.cmp(&right.id))
}

/// Keep one target per `(provider, model, base_url)` and rank the groups.
///
/// `candidates` pairs each target with its protocol's preference index; the
/// lowest index wins within a group. Groups are ranked by latency, combined
/// token price, then id. The base URL is part of the key so the same model in
/// two regions stays two ranked alternatives. Callers that need credentials
/// filter first, so a same-model Chat entry can back up a Responses entry
/// whose key is missing.
#[must_use]
pub fn rank_candidates(candidates: impl IntoIterator<Item = (usize, ModelSpec)>) -> Vec<ModelSpec> {
    let mut best: BTreeMap<(String, String, String), (usize, ModelSpec)> = BTreeMap::new();
    for (index, target) in candidates {
        let key = (
            target.provider.clone(),
            target.model.clone(),
            target.base_url.clone(),
        );
        match best.get(&key) {
            Some((best_index, _)) if *best_index <= index => {}
            _ => {
                best.insert(key, (index, target));
            }
        }
    }
    let mut targets: Vec<ModelSpec> = best.into_values().map(|(_, target)| target).collect();
    targets.sort_by(preference_cmp);
    targets
}

/// A catalog file: a non-empty list of model endpoints.
#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct ModelCatalog {
    /// Every model endpoint the deployment may use; ids are unique.
    pub models: Vec<ModelSpec>,
}

/// Features, wire protocol and request size the caller requires from a model.
#[derive(Debug, Clone)]
pub struct Requirements {
    /// Features the model must support; all of them are required.
    pub features: Vec<String>,
    /// Estimated input tokens for the request.
    pub input_tokens: u64,
    /// Maximum tokens the model may generate.
    pub max_output_tokens: u64,
    /// Wire protocol the consumer speaks; defaults to [`DEFAULT_PROTOCOL`].
    pub protocol: String,
}

impl Default for Requirements {
    fn default() -> Self {
        Self {
            features: Vec::new(),
            input_tokens: 0,
            max_output_tokens: 0,
            protocol: DEFAULT_PROTOCOL.to_owned(),
        }
    }
}

impl Requirements {
    /// Read comma-separated features from `ROBONIX_LLM_FEATURES`.
    /// `default_features` is used when `ROBONIX_LLM_FEATURES` is absent.
    #[must_use]
    pub fn from_env(default_features: &str) -> Self {
        let features =
            std::env::var("ROBONIX_LLM_FEATURES").unwrap_or_else(|_| default_features.to_owned());
        Self {
            features: features
                .split(',')
                .map(str::trim)
                .filter(|feature| !feature.is_empty())
                .map(ToOwned::to_owned)
                .collect(),
            input_tokens: std::env::var("ROBONIX_LLM_INPUT_TOKENS")
                .ok()
                .and_then(|value| value.parse().ok())
                .unwrap_or(0),
            max_output_tokens: std::env::var("ROBONIX_LLM_MAX_OUTPUT_TOKENS")
                .ok()
                .and_then(|value| value.parse().ok())
                .unwrap_or(0),
            protocol: DEFAULT_PROTOCOL.to_owned(),
        }
    }
}

impl ModelCatalog {
    /// Load a JSON or YAML catalog, chosen by file extension.
    pub fn load(path: &Path) -> Result<Self> {
        let text = std::fs::read_to_string(path)
            .with_context(|| format!("read LLM catalog {}", path.display()))?;
        let is_json = path
            .extension()
            .is_some_and(|extension| extension.eq_ignore_ascii_case("json"));
        let mut catalog: Self = if is_json {
            serde_json::from_str(&text)
                .with_context(|| format!("parse JSON catalog {}", path.display()))?
        } else {
            // Typed YAML deserialization otherwise coerces booleans into strings.
            serde_yaml::from_str::<serde_yaml::Value>(&text)
                .and_then(serde_yaml::from_value::<Self>)
                .with_context(|| format!("parse YAML catalog {}", path.display()))?
        };
        catalog.validate()?;
        Ok(catalog)
    }

    /// Return the model with `id`, or an error when the catalog has no such id.
    pub fn model(&self, id: &str) -> Result<&ModelSpec> {
        self.models
            .iter()
            .find(|model| model.id == id)
            .with_context(|| format!("unknown model {id:?}"))
    }

    /// Return matching models, best first: latency, then token price, then id.
    #[must_use]
    pub fn resolve(&self, requirements: &Requirements) -> Vec<ModelSpec> {
        let wanted_tokens = requirements
            .input_tokens
            .saturating_add(requirements.max_output_tokens);
        let mut matches: Vec<ModelSpec> = self
            .models
            .iter()
            .filter(|model| {
                requirements
                    .features
                    .iter()
                    .all(|feature| model.supports(feature))
                    && model.protocol == requirements.protocol
                    && model.context.is_none_or(|context| wanted_tokens <= context)
            })
            .cloned()
            .collect();

        matches.sort_by(preference_cmp);
        matches
    }

    /// Return one target per `(provider, model)`, best first.
    ///
    /// A model exposed through several protocols is represented by the
    /// protocol that appears earliest in `protocols`, so the same
    /// provider/model pair prefers Responses over Chat. Groups are ranked by
    /// latency, combined token price, then id. Credentials are not considered
    /// here; callers filter and then pass candidates to [`rank_candidates`].
    #[must_use]
    pub fn resolve_across(
        &self,
        requirements: &Requirements,
        protocols: &[&str],
    ) -> Vec<ModelSpec> {
        let mut candidates = Vec::new();
        for (index, protocol) in protocols.iter().enumerate() {
            let mut requirements = requirements.clone();
            requirements.protocol = (*protocol).to_owned();
            candidates.extend(
                self.resolve(&requirements)
                    .into_iter()
                    .map(|target| (index, target)),
            );
        }
        rank_candidates(candidates)
    }

    fn validate(&mut self) -> Result<()> {
        if self.models.is_empty() {
            bail!("catalog.models must be a non-empty list");
        }
        let mut seen = HashSet::new();
        for model in &mut self.models {
            for (field, value) in [
                ("id", &mut model.id),
                ("provider", &mut model.provider),
                ("base_url", &mut model.base_url),
                ("model", &mut model.model),
                ("protocol", &mut model.protocol),
            ] {
                *value = value.trim().to_owned();
                if value.is_empty() {
                    bail!("model.{field} must not be empty");
                }
            }
            model.base_url = model.base_url.trim_end_matches('/').to_owned();
            if model.base_url.is_empty() {
                bail!("model.base_url must not be empty");
            }
            if !PROTOCOLS.contains(&model.protocol.as_str()) {
                bail!(
                    "model {:?}.protocol {:?} is not supported; expected one of {}",
                    model.id,
                    model.protocol,
                    PROTOCOLS.join(", ")
                );
            }
            if let Some(name) = &model.api_key_env {
                let valid_start = name
                    .as_bytes()
                    .first()
                    .is_some_and(|byte| byte.is_ascii_alphabetic() || *byte == b'_');
                if !valid_start
                    || !name
                        .bytes()
                        .all(|byte| byte.is_ascii_alphanumeric() || byte == b'_')
                {
                    bail!("model.api_key_env must be a valid environment variable name");
                }
            }
            if !seen.insert(model.id.clone()) {
                bail!("duplicate model id {:?}", model.id);
            }
            if model.context == Some(0) {
                bail!("model {:?}.context must be positive", model.id);
            }
            if [model.price_input_per_mtok, model.price_output_per_mtok]
                .iter()
                .any(|price| !price.is_finite() || *price < 0.0)
            {
                bail!(
                    "model {:?} prices must be finite and non-negative",
                    model.id
                );
            }
            if model
                .latency_p95_ms
                .is_some_and(|latency| !latency.is_finite() || latency < 0.0)
            {
                bail!(
                    "model {:?}.latency_p95_ms must be finite and non-negative",
                    model.id
                );
            }
        }
        Ok(())
    }
}

/// Load the catalog named by `ROBONIX_LLM_CATALOG`, or `None` when unset.
pub fn catalog_from_env() -> Result<Option<ModelCatalog>> {
    let path = std::env::var("ROBONIX_LLM_CATALOG").unwrap_or_default();
    let path = path.trim();
    if path.is_empty() {
        return Ok(None);
    }
    ModelCatalog::load(Path::new(path)).map(Some)
}

/// A target with no `api_key_env` needs no credential and stays eligible. A
/// target whose `api_key_env` is set but missing from the environment is
/// skipped; if no target is usable, the error names the variables to set. The
/// catalog is read on each call; callers that resolve once keep the result.
pub fn resolve_from_env(requirements: &Requirements) -> Result<Option<ModelSpec>> {
    let path = std::env::var("ROBONIX_LLM_CATALOG").unwrap_or_default();
    let path = path.trim();
    if path.is_empty() {
        return Ok(None);
    }
    let catalog = ModelCatalog::load(Path::new(path))?;
    let targets = catalog.resolve(requirements);
    if targets.is_empty() {
        bail!(
            "no model in {path} satisfies {} with protocol {:?}",
            requirements.features.join(","),
            requirements.protocol
        );
    }
    for target in &targets {
        if target.api_key_env.is_none() || !api_key_for(target).is_empty() {
            return Ok(Some(target.clone()));
        }
    }
    let mut missing: Vec<&str> = targets
        .iter()
        .filter_map(|target| target.api_key_env.as_deref())
        .collect();
    missing.sort_unstable();
    missing.dedup();
    bail!(
        "no usable model in {path} for {} with protocol {:?}; set one of {}",
        requirements.features.join(","),
        requirements.protocol,
        missing.join(", ")
    )
}

/// The key the consumer must send, or an empty string when unset/keyless.
#[must_use]
pub fn api_key_for(target: &ModelSpec) -> String {
    target
        .api_key_env
        .as_deref()
        .and_then(|name| std::env::var(name).ok())
        .unwrap_or_default()
}
