// SPDX-License-Identifier: MulanPSL-2.0

use super::{DEFAULT_ENDPOINT, canonical_endpoint, deploy, inspect};
use anyhow::{Context, Result};
use reqwest::{Client, RequestBuilder, Url};
use robonix_atlas::{client::AtlasClient, pb};
use robonix_cli::{Config, manifest};
use robonix_pilot::config::VlmConfig;
use serde::Serialize;
use serde_json::{Value, json};
use std::path::Path;
use std::time::{Duration, Instant};
use tokio::net::{TcpStream, lookup_host};
use tokio::time::timeout;

const UNREACHABLE: &str = "UNREACHABLE";
const TIMEOUT: &str = "TIMEOUT";
const AUTH_OR_CONFIG: &str = "AUTH_OR_CONFIG";
const BAD_RESPONSE: &str = "BAD_RESPONSE";
const NOT_AVAILABLE: &str = "NOT_AVAILABLE";
const EXECUTION: &str = "EXECUTION";
const PROBE_TIMEOUT: Duration = Duration::from_secs(2);

/// One diagnostic result, shared by the terminal and JSON renderers.
#[derive(Serialize)]
struct Check {
    /// Deployment component or endpoint under test.
    name: String,
    /// Only FAIL makes the command exit unsuccessfully.
    status: &'static str,
    /// Failure class for consumers that do not parse prose.
    category: Option<&'static str>,
    /// Observation, including any measured latency.
    reason: String,
    /// Suggested operator action on failure.
    fix: Option<&'static str>,
}

impl Check {
    fn pass(name: &str, reason: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            status: "PASS",
            category: None,
            reason: reason.into(),
            fix: None,
        }
    }

    fn fail(
        name: &str,
        category: &'static str,
        reason: impl Into<String>,
        fix: &'static str,
    ) -> Self {
        Self {
            name: name.into(),
            status: "FAIL",
            category: Some(category),
            reason: reason.into(),
            fix: Some(fix),
        }
    }

    fn print(&self) {
        let mut line = format!("{} {}  {}", self.status, self.name, self.reason);
        if let Some(fix) = self.fix {
            line.push_str("  Fix: ");
            line.push_str(fix);
        }
        println!("{}", line.replace(char::is_control, " "));
    }
}

pub(super) async fn execute(
    config: &Config,
    manifest: &Path,
    json: bool,
    no_model_request: bool,
) -> Result<()> {
    let checks = match diagnose(config, manifest, no_model_request).await {
        Ok(checks) => checks,
        Err(error) => vec![Check::fail(
            "Manifest",
            AUTH_OR_CONFIG,
            error.to_string(),
            "Check the manifest path, YAML and deployment settings.",
        )],
    };
    if json {
        println!("{}", serde_json::to_string(&checks)?);
    } else {
        for check in &checks {
            check.print();
        }
    }
    if checks.iter().any(|check| check.status == "FAIL") {
        std::process::exit(1);
    }
    Ok(())
}

async fn diagnose(config: &Config, path: &Path, no_model_request: bool) -> Result<Vec<Check>> {
    let file = path
        .canonicalize()
        .with_context(|| format!("Cannot find {}", path.display()))?;
    let dir = file.parent().context("Expected a manifest file")?;
    let raw = std::fs::read_to_string(&file).context("Cannot read deployment manifest")?;
    let mut root = serde_yaml::from_str(&raw).context("Invalid deployment YAML")?;
    manifest::drop_disabled(&mut root).context("Invalid deployment status")?;
    let root = manifest::prepare_deployment_manifest(root, config.robonix_source_path.as_deref())
        .context("Invalid deployment environment or status")?;
    manifest::validate_deployment_instance_names(&root)?;
    let mut deploy: deploy::DeployManifest =
        serde_yaml::from_value(root).context("Invalid deployment entries")?;
    deploy.include_soma(dir, &file);
    // Catalog resolution exports environment variables. Finish before any async I/O.
    let pilot = deploy
        .system
        .contains_key("pilot")
        .then(|| deploy.pilot_vlm(dir));
    let mut checks = atlas_checks(&deploy, dir).await;
    match pilot {
        None => checks.push(Check::pass("Network", "No model endpoint required")),
        Some(Err(_)) => checks.push(Check::fail(
            "Pilot",
            AUTH_OR_CONFIG,
            "Cannot resolve Pilot model settings",
            "Check system.pilot.vlm, the model catalog and API key environment.",
        )),
        Some(Ok(vlm)) => model_checks(&mut checks, &vlm, no_model_request).await,
    }
    Ok(checks)
}

fn provider_ids(deploy: &deploy::DeployManifest) -> Vec<(String, &str)> {
    let mut ids: Vec<_> = deploy
        .package_names()
        .map(|name| (name.to_owned(), name))
        .collect();
    for (name, config) in &deploy.system {
        let configured = config["provider_id"].as_str();
        let env_id = || std::env::var(format!("ROBONIX_{}_PROVIDER_ID", name.to_uppercase())).ok();
        let id = match name.as_str() {
            "atlas" => continue,
            "vitals" => configured
                .or_else(|| config["id"].as_str())
                .map(str::to_owned)
                .or_else(env_id),
            "soma" => configured.map(str::to_owned).or_else(env_id),
            "keystone" => env_id().or_else(|| configured.map(str::to_owned)),
            "chronos" => configured.map(str::to_owned),
            "pilot" | "executor" => env_id(),
            _ => None,
        };
        // Boot captures each system binary's output by name. Chronos writes
        // structured Scribe records under its configured provider id.
        let tag = if name == "chronos" {
            configured.unwrap_or(name)
        } else {
            name
        };
        ids.push((id.unwrap_or_else(|| name.clone()), tag));
    }
    ids.sort();
    ids
}

async fn atlas_checks(deploy: &deploy::DeployManifest, dir: &Path) -> Vec<Check> {
    let server = deploy
        .system
        .get("atlas")
        .and_then(|atlas| atlas["listen"].as_str())
        .map(str::to_owned)
        .or_else(|| std::env::var("ROBONIX_ATLAS").ok())
        .unwrap_or_else(|| DEFAULT_ENDPOINT.into());
    let endpoint = canonical_endpoint(&server.replacen("0.0.0.0", "127.0.0.1", 1));
    let query = async {
        AtlasClient::connect(&endpoint)
            .await?
            .query_capabilities("", "", pb::Transport::Unspecified)
            .await
    };
    let fix = "Check system.atlas.listen and start Atlas with rbnx boot.";
    let providers = match timeout(Duration::from_secs(5), query).await {
        Ok(Ok(providers)) => providers,
        Ok(Err(_)) => return vec![Check::fail("Atlas", UNREACHABLE, "Cannot query Atlas", fix)],
        Err(_) => return vec![Check::fail("Atlas", TIMEOUT, "No response in 5s", fix)],
    };
    let mut checks = vec![Check::pass("Atlas", "Registry reachable")];
    let logs = dir.join("rbnx-boot/logs");
    for (id, tag) in provider_ids(deploy) {
        checks.push(provider_check(
            &id,
            providers.iter().find(|p| p.id == id),
            &logs,
            tag,
        ));
    }
    checks
}

fn provider_check(
    id: &str,
    provider: Option<&pb::CapabilityProvider>,
    logs: &Path,
    tag: &str,
) -> Check {
    let Some(provider) = provider else {
        return Check::fail(
            id,
            NOT_AVAILABLE,
            "Not registered",
            "Check the deployment name and start the missing package or system component.",
        );
    };
    let state = inspect::state_name(provider.state);
    if state == "ACTIVE" {
        return Check::pass(id, state);
    }
    let detail = provider.state_detail.trim();
    if state != "ERROR" {
        return Check::fail(
            id,
            NOT_AVAILABLE,
            format!("{state} {}", driver_detail(detail)),
            "Check the boot log and complete Driver activation.",
        );
    }
    if Path::new(tag).file_name().and_then(|name| name.to_str()) != Some(tag) {
        return Check::fail(
            id,
            AUTH_OR_CONFIG,
            "ERROR with invalid log name",
            "Use a provider id without path components.",
        );
    }
    let log = deploy::log_path(logs, tag);
    let cause = if !detail.is_empty() {
        detail.into()
    } else {
        log_failure(&log).unwrap_or_else(|| "Driver error unavailable".into())
    };
    Check::fail(
        id,
        EXECUTION,
        format!("ERROR {} ({})", driver_detail(&cause), log.display()),
        "Check the Driver log, correct the failure and restart the component.",
    )
}

fn driver_detail(detail: &str) -> &str {
    // The Driver and Scribe can both include credentials in free-form errors.
    let lower = detail.to_ascii_lowercase();
    if [
        "bearer ",
        "authorization:",
        "password",
        "api_key",
        "api-key",
        "api key:",
        "token=",
        "secret=",
    ]
    .iter()
    .any(|marker| lower.contains(marker))
        || (lower.contains("://") && lower.contains('@'))
    {
        "Driver detail withheld because it may contain credentials"
    } else {
        detail
    }
}

fn log_failure(log: &Path) -> Option<String> {
    use std::io::{Read, Seek, SeekFrom};
    const LIMIT: u64 = 256 * 1024;
    let meta = log.symlink_metadata().ok()?;
    if !meta.is_file() {
        return None;
    }
    let mut file = std::fs::File::open(log).ok()?;
    file.seek(SeekFrom::Start(meta.len().saturating_sub(LIMIT)))
        .ok()?;
    let mut tail = Vec::new();
    file.take(LIMIT).read_to_end(&mut tail).ok()?;
    deploy::provider_failure(&String::from_utf8_lossy(&tail))
}

async fn network_check(host: &str, port: u16) -> Check {
    const PROBES: u32 = 3;
    let name = format!("Network {host}:{port}");
    let fix = "Check DNS, routing and the model server's listening address.";
    let addresses = match timeout(PROBE_TIMEOUT, lookup_host((host, port))).await {
        Ok(Ok(addresses)) => addresses.collect::<Vec<_>>(),
        Ok(Err(_)) => return Check::fail(&name, UNREACHABLE, "DNS lookup failed", fix),
        Err(_) => return Check::fail(&name, TIMEOUT, "DNS lookup timed out", fix),
    };
    let mut elapsed = Duration::ZERO;
    let mut failures = 0;
    let mut timeouts = 0;
    for _ in 0..PROBES {
        let start = Instant::now();
        match timeout(PROBE_TIMEOUT, TcpStream::connect(&addresses[..])).await {
            Ok(Ok(_)) => elapsed += start.elapsed(),
            Ok(Err(_)) => failures += 1,
            Err(_) => {
                failures += 1;
                timeouts += 1;
            }
        }
    }
    let summary = format!("{failures}/{PROBES} TCP probes failed ({timeouts} timed out)");
    if failures == PROBES {
        let category = if timeouts == PROBES {
            TIMEOUT
        } else {
            UNREACHABLE
        };
        return Check::fail(&name, category, summary, fix);
    }
    let mean_ms = (elapsed / (PROBES - failures)).as_secs_f64() * 1000.0;
    let mut check = Check::pass(&name, format!("{mean_ms:.1} ms mean latency, {summary}"));
    if failures > 0 {
        check.status = "WARN";
        check.fix = Some(fix);
    }
    check
}

async fn model_checks(checks: &mut Vec<Check>, vlm: &VlmConfig, skip_chat: bool) {
    let base = vlm.upstream.trim_end_matches('/');
    let Ok(url) = Url::parse(base) else {
        checks.push(Check::fail(
            "Pilot",
            AUTH_OR_CONFIG,
            "Invalid model URL",
            "Set system.pilot.vlm.upstream to an HTTP or HTTPS base URL.",
        ));
        return;
    };
    let (Some(host), Some(port)) = (url.host_str(), url.port_or_known_default()) else {
        checks.push(Check::fail(
            "Pilot",
            AUTH_OR_CONFIG,
            "Missing model host or port",
            "Check the model base URL.",
        ));
        return;
    };
    if !matches!(url.scheme(), "http" | "https")
        || url.query().is_some()
        || url.fragment().is_some()
    {
        checks.push(Check::fail(
            "Pilot",
            AUTH_OR_CONFIG,
            "Unsupported model URL",
            "Use an HTTP or HTTPS base URL without a query or fragment.",
        ));
        return;
    }
    let network = network_check(host.trim_matches(['[', ']']), port).await;
    let failed = network.status == "FAIL";
    checks.push(network);
    if failed {
        return;
    }
    let Ok(client) = Client::builder()
        .redirect(reqwest::redirect::Policy::none())
        .timeout(Duration::from_secs(15))
        .build()
    else {
        checks.push(Check::fail(
            "Pilot",
            "INTERNAL",
            "Cannot create HTTP client",
            "Check the local TLS configuration.",
        ));
        return;
    };
    let list = client.get(format!("{base}/models"));
    let name = format!("Pilot {host} /models");
    let result = match request(&name, list, vlm).await {
        Ok(body) => check_list(&name, &body, &vlm.model),
        Err(failure) => failure,
    };
    let listed = result.status == "PASS";
    checks.push(result);
    if listed && !skip_chat {
        let chat = client
            .post(format!("{base}/chat/completions"))
            .json(&json!({
                "model": vlm.model,
                "messages": [{"role": "user", "content": "Reply with only the JSON object {}."}],
                "max_tokens": 16,
                "stream": false,
            }));
        let name = format!("Pilot {host} chat");
        checks.push(match request(&name, chat, vlm).await {
            Ok(body) => check_chat(&name, &body),
            Err(failure) => failure,
        });
    }
}

async fn request(name: &str, mut request: RequestBuilder, vlm: &VlmConfig) -> Result<Value, Check> {
    if !vlm.api_key.is_empty() {
        request = request.bearer_auth(&vlm.api_key);
    }
    let transport_error = |error: reqwest::Error| {
        if error.is_timeout() {
            Check::fail(
                name,
                TIMEOUT,
                "Model request timed out after 15s",
                "Check the model server load and network latency.",
            )
        } else {
            Check::fail(
                name,
                UNREACHABLE,
                "HTTP or TLS connection failed",
                "Check TLS certificates, the proxy and the model server.",
            )
        }
    };
    let mut response = request.send().await.map_err(transport_error)?;
    let status = response.status();
    if !status.is_success() {
        let (category, fix) = match status.as_u16() {
            401 | 403 => (
                AUTH_OR_CONFIG,
                "Check the API key and its model permissions.",
            ),
            404 => (AUTH_OR_CONFIG, "Check the model name and API base path."),
            429 | 500..=599 => (UNREACHABLE, "Check model server capacity and retry later."),
            _ => (BAD_RESPONSE, "Check the OpenAI-compatible API settings."),
        };
        return Err(Check::fail(
            name,
            category,
            format!("HTTP {status} for {}", vlm.model),
            fix,
        ));
    }
    let mut bytes = Vec::new();
    while let Some(chunk) = response.chunk().await.map_err(transport_error)? {
        if bytes.len() + chunk.len() > 4 * 1024 * 1024 {
            return Err(Check::fail(
                name,
                BAD_RESPONSE,
                "Reply exceeds 4 MiB",
                "Check the API endpoint and response size.",
            ));
        }
        bytes.extend_from_slice(&chunk);
    }
    serde_json::from_slice(&bytes).map_err(|_| {
        Check::fail(
            name,
            BAD_RESPONSE,
            "Model endpoint returned invalid JSON",
            "Check the API base path and proxy response.",
        )
    })
}

fn check_chat(name: &str, body: &Value) -> Check {
    let choice = &body["choices"][0];
    let content = choice["message"]["content"].as_str();
    if matches!(
        choice["finish_reason"].as_str(),
        Some("length" | "content_filter")
    ) {
        return Check::fail(
            name,
            BAD_RESPONSE,
            "Chat reply was truncated or filtered",
            "Check the model's token requirements and content settings.",
        );
    }
    if content
        .and_then(|text| serde_json::from_str::<Value>(text).ok())
        .is_some_and(|reply| reply.is_object())
    {
        return Check::pass(name, "Model returned a JSON object");
    }
    Check::fail(
        name,
        BAD_RESPONSE,
        "Chat reply is not a JSON object",
        "Check chat compatibility and the model's JSON output.",
    )
}

fn check_list(name: &str, body: &Value, model: &str) -> Check {
    let Some(models) = body["data"].as_array() else {
        return Check::fail(
            name,
            BAD_RESPONSE,
            "Missing model list",
            "Check that GET /models returns an OpenAI-compatible list.",
        );
    };
    if models.iter().any(|item| item["id"] == model) {
        Check::pass(name, format!("{model} is listed"))
    } else {
        Check::fail(
            name,
            AUTH_OR_CONFIG,
            format!("{model} is not listed"),
            "Select a listed model or grant the API key access.",
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chat_requires_a_complete_json_object() {
        for (reason, content) in [("length", "{}"), ("stop", "[]"), ("stop", "not JSON")] {
            let reply =
                json!({"choices":[{"finish_reason":reason, "message":{"content":content}}]});
            assert_eq!(check_chat("chat", &reply).category, Some(BAD_RESPONSE));
        }
    }

    #[test]
    fn driver_credentials_stay_out_of_reports() {
        assert!(!driver_detail("Authorization: Bearer private-value").contains("private-value"));
    }
}
