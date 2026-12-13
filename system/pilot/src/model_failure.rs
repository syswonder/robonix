// SPDX-License-Identifier: MulanPSL-2.0

use crate::pb::module_health::{Failure, failure::FailureEnum as Category};
use reqwest::StatusCode;
use std::{fmt, time::Duration};

impl fmt::Display for Failure {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.summary)
    }
}

impl std::error::Error for Failure {}

fn failure(category: Category, summary: String, hint: &str, detail: String) -> Failure {
    Failure {
        component: "pilot/vlm".into(),
        category: category as u32,
        summary: format!("{summary}."),
        hint: hint.into(),
        detail,
        ..Default::default()
    }
}

pub fn retry_open(error: &anyhow::Error) -> bool {
    error.downcast_ref::<Failure>().is_none_or(|failure| {
        failure.category != Category::AuthOrConfig as u32
            && failure.category != Category::BadResponse as u32
    })
}

pub fn invalid_url(reason: String) -> Failure {
    failure(
        Category::AuthOrConfig,
        "Invalid model endpoint URL".into(),
        "Check the configured model endpoint URL.",
        reason,
    )
}

fn host(base: &str) -> String {
    reqwest::Url::parse(base)
        .ok()
        .and_then(|url| url.host_str().map(str::to_owned))
        .unwrap_or_else(|| "the model endpoint".into())
}

pub fn transport(base: &str, error: reqwest::Error) -> Failure {
    let host = host(base);
    let (category, summary, hint) = if error.is_builder() {
        (
            Category::AuthOrConfig,
            format!("Invalid model request for {host}"),
            "Check the model endpoint URL and API key.",
        )
    } else if error.is_timeout() {
        (
            Category::Timeout,
            format!("Model request to {host} timed out"),
            "Check model server load and network latency.",
        )
    } else {
        (
            Category::Unreachable,
            format!("Could not reach the model at {host}"),
            "Check the endpoint address, DNS, network and TLS certificate.",
        )
    };
    let cause = anyhow::Error::new(error.without_url());
    failure(category, summary, hint, format!("{cause:#}"))
}

pub fn timeout(base: &str, limit: Duration, phase: &str) -> Failure {
    failure(
        Category::Timeout,
        format!(
            "Model at {} gave no response within {:.1}s",
            host(base),
            limit.as_secs_f64()
        ),
        "Check model server load and ROBONIX_PILOT_VLM_IDLE_TIMEOUT_SECS.",
        format!("Timed out {phase} the model stream"),
    )
}

// A proxy can echo credentials in its error page. Redact before truncation,
// and keep untrusted control characters out of the terminal and logs.
pub fn preview(text: &str, key: &str) -> String {
    let mut in_tag = false;
    let mut text = std::borrow::Cow::Borrowed(text);
    if !key.is_empty() && text.contains(key) {
        text = std::borrow::Cow::Owned(text.replace(key, "[redacted]"));
    }
    text.chars()
        .filter_map(|c| match c {
            '<' => {
                in_tag = true;
                Some(' ')
            }
            '>' if in_tag => {
                in_tag = false;
                None
            }
            _ if in_tag => None,
            _ if c.is_control() => Some(' '),
            _ => Some(c),
        })
        .take(200)
        .collect::<String>()
        .trim()
        .to_owned()
}

fn unknown_model(status: StatusCode, body: &str) -> bool {
    if !matches!(status.as_u16(), 400 | 422) {
        return status == StatusCode::NOT_FOUND;
    }
    let lower = body.to_ascii_lowercase();
    lower.contains("model")
        && [
            "unknown model",
            "model_not_found",
            "not found",
            "does not exist",
            "invalid model",
        ]
        .iter()
        .any(|pattern| lower.contains(pattern))
}

pub fn http(base: &str, model: &str, status: StatusCode, body: &str, key: &str) -> Failure {
    let host = host(base);
    let detail = format!("HTTP {status}");
    if matches!(status.as_u16(), 401 | 403) {
        return failure(
            Category::AuthOrConfig,
            format!("API key rejected by {host}"),
            "Check the configured API key and its model access.",
            detail,
        );
    }
    if unknown_model(status, body) {
        return failure(
            Category::AuthOrConfig,
            format!("Could not find the endpoint or model '{model}' at {host}"),
            "Check the configured model name and endpoint URL.",
            format!("{detail}: {}", preview(body, key)),
        );
    }
    failure(
        Category::Execution,
        format!("Model endpoint {host} returned HTTP {status}"),
        "Check the model server and retry the request.",
        format!("{detail}: {}", preview(body, key)),
    )
}

pub fn bad_response(reason: &str, reply: &str, key: &str) -> Failure {
    failure(
        Category::BadResponse,
        "Model reply does not follow the Robonix protocol".into(),
        "Check that the model supports streaming chat completions and structured JSON replies.",
        format!("{}; reply: {}", preview(reason, key), preview(reply, key)),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn configuration_failures_name_the_host_or_model_and_stop_retries() {
        let base = "https://endpoint.example/v1";
        for code in [401, 403, 404, 400] {
            let status = StatusCode::from_u16(code).unwrap();
            let failure = http(base, "sample", status, "model_not_found", "");
            assert_eq!(failure.category, Category::AuthOrConfig as u32);
            assert!(failure.summary.contains("endpoint.example"));
            assert!(failure.summary.contains(if code == 401 || code == 403 {
                "API key rejected"
            } else {
                "sample"
            }));
            let error = anyhow::Error::new(failure).context("opening stream");
            assert!(!retry_open(&error));
        }
    }

    #[test]
    fn server_failure_has_a_bounded_redacted_text_preview() {
        let body = format!("<b>bad gateway</b> echoed-key {} tail", "é".repeat(210));
        let failure = http(
            "https://endpoint.example",
            "sample",
            StatusCode::BAD_GATEWAY,
            &body,
            "echoed-key",
        );
        assert_eq!(failure.category, Category::Execution as u32);
        assert!(failure.summary.contains("502"));
        assert!(failure.detail.contains("bad gateway"));
        for forbidden in ["<b>", "echoed-key", "tail"] {
            assert!(!failure.detail.contains(forbidden));
        }
    }
}
