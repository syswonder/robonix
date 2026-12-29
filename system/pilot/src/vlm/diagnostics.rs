// SPDX-License-Identifier: MulanPSL-2.0

//! Per-request evidence. Never log response text, headers or reasoning.
use serde_json::Value;
use std::sync::Mutex;

#[derive(Default)]
pub(super) struct Evidence {
    bytes: usize,
    text: String,
    unsupported: bool,
    heartbeats: usize,
    events: usize,
    done: bool,
    eof: bool,
    failure: Option<&'static str>,
}

impl Evidence {
    fn observe(&mut self, v: &Value) {
        self.events += 1;
        if v.get("error").is_some_and(|e| !e.is_null())
            || v.pointer("/choices/0/finish_reason")
                .and_then(Value::as_str)
                == Some("error")
        {
            self.failure = Some("provider_error");
        }
        // Read the first choice before the normal delta forwarding path.
        if let Some(content) = v.pointer("/choices/0/delta/content") {
            if let Some(s) = content.as_str() {
                self.bytes += s.len();
                if self.bytes <= 1024 * 1024 {
                    self.text.push_str(s);
                }
            } else if !content.is_null() {
                self.unsupported = true;
            }
        }
    }
}

#[derive(Default)]
pub(super) struct Monitor(Mutex<Evidence>);
impl Monitor {
    pub(super) fn update(&self, f: impl FnOnce(&mut Evidence)) {
        f(&mut self.0.lock().unwrap_or_else(|e| e.into_inner()));
    }
    pub(super) fn event(&self, v: &Value) {
        self.update(|e| e.observe(v));
    }
    pub(super) fn heartbeat(&self) {
        self.update(|e| e.heartbeats += 1);
    }
    pub(super) fn done(&self) {
        self.update(|e| e.done = true);
    }
    pub(super) fn eof(&self) {
        self.update(|e| e.eof = true);
    }
    pub(super) fn fail(&self, why: &'static str) {
        self.update(|e| {
            e.failure.get_or_insert(why);
        });
    }
    pub(super) fn snapshot(&self, parser: &str) -> Snapshot {
        let e = self.0.lock().unwrap_or_else(|e| e.into_inner());
        let full = e.bytes == e.text.len() && !e.unsupported;
        let first_diff = e
            .text
            .bytes()
            .zip(parser.bytes())
            .position(|(a, b)| a != b)
            .or_else(|| (full && parser.len() != e.bytes).then_some(parser.len().min(e.bytes)));
        Snapshot {
            bytes: e.bytes,
            events: e.events,
            heartbeats: e.heartbeats,
            done: e.done,
            eof: e.eof,
            failure: e.failure,
            full,
            first_diff,
        }
    }
}

/// Only counters and fixed labels leave the stream reader.
#[derive(Debug, Default)]
pub(crate) struct Snapshot {
    bytes: usize,
    events: usize,
    heartbeats: usize,
    done: bool,
    eof: bool,
    failure: Option<&'static str>,
    full: bool,
    first_diff: Option<usize>,
}

impl Snapshot {
    pub(crate) fn verified(&self) -> bool {
        self.full && self.first_diff.is_none() && self.failure.is_none() && (self.done || self.eof)
    }

    pub(crate) fn diagnosis(
        &self,
        text: &str,
        finish: &str,
        idle: bool,
        started: bool,
        early: bool,
    ) -> (&'static str, &'static str) {
        if idle {
            if !started && self.heartbeats > 0 {
                return (
                    "waiting",
                    "The provider sent heartbeats but generation did not start. It may be queued",
                );
            }
            return (
                "idle",
                "The stream stalled. Network delay and provider delay are both possible",
            );
        }
        if early {
            return (
                "early_rejection",
                "Pilot rejected the plan before reading the entire stream",
            );
        }
        match self.failure {
            Some("provider_error") => {
                return (
                    "provider_error",
                    "The model service reported a stream error",
                );
            }
            Some("transport") => {
                return (
                    "transport",
                    "The response connection broke. The network, gateway or server may have closed it",
                );
            }
            Some(_) => {
                return (
                    "invalid_sse",
                    "The response stream contained an invalid event",
                );
            }
            None => {}
        }
        if !self.done && !self.eof {
            return (
                "reader_stopped",
                "Pilot stopped reading before the stream ended",
            );
        }
        if self.first_diff.is_some() {
            return (
                "pilot_mismatch",
                "Pilot parser input differs from the received model text",
            );
        }
        if finish == "length" {
            return ("length", "The model reached its output limit");
        }
        if finish == "content_filter" {
            return ("filtered", "The provider filtered the response");
        }
        if !self.done && finish == "not_observed" {
            return (
                "unmarked_eof",
                "The stream closed without a finish marker. The cause is unknown",
            );
        }
        if !self.full {
            return ("unverified", "The full response could not be compared");
        }
        if text.trim().is_empty() {
            return ("empty", "The model service ended the response without text");
        }
        match serde_json::from_str::<Value>(text) {
            Err(e) if e.is_eof() => (
                "upstream_incomplete",
                "The model service ended the stream with incomplete JSON. Pilot received the same bytes",
            ),
            Err(_) => ("invalid_json", "The received model text is not valid JSON"),
            Ok(_) => (
                "plan_rejected",
                "The JSON is complete but the plan was rejected",
            ),
        }
    }
}

impl std::fmt::Display for Snapshot {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "delta_bytes={} events={} heartbeats={} done={} eof={} failure={} full={} first_diff={:?}",
            self.bytes,
            self.events,
            self.heartbeats,
            self.done,
            self.eof,
            self.failure.unwrap_or("none"),
            self.full,
            self.first_diff
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn transport_and_early_rejection_are_not_provider_truncation() {
        let m = Monitor::default();
        m.heartbeat();
        assert_eq!(
            m.snapshot("")
                .diagnosis("", "not_observed", true, false, false)
                .0,
            "waiting"
        );
        m.fail("transport");
        let e = m.snapshot("");
        assert_eq!(
            e.diagnosis("", "not_observed", false, false, false).0,
            "transport"
        );
        assert_eq!(
            e.diagnosis("", "not_observed", false, false, true).0,
            "early_rejection"
        );
    }

    #[test]
    fn mismatch_is_measured_in_bytes_without_logging_payload() {
        let m = Monitor::default();
        m.event(&serde_json::json!({"choices":[{"delta":{"content":"\u{4e2d}private","reasoning_content":"hidden"}}]}));
        m.done();
        let e = m.snapshot("\u{4e2d}");
        assert!(!e.verified());
        assert!(m.snapshot("\u{4e2d}private").verified());
        assert_eq!(e.first_diff, Some(3));
        assert_eq!(
            e.diagnosis("\u{4e2d}", "stop", false, true, false).0,
            "pilot_mismatch"
        );
        assert!(!e.to_string().contains("private"));
        assert!(!e.to_string().contains("hidden"));
        assert_eq!(
            m.snapshot("\u{4e2d}private")
                .diagnosis("\u{4e2d}private", "length", false, true, false)
                .0,
            "length"
        );
    }
    #[test]
    fn provider_and_protocol_failures_stay_distinct() {
        let m = Monitor::default();
        m.event(&serde_json::json!({"error":{"message":"private"}}));
        m.fail("event");
        assert_eq!(
            m.snapshot("")
                .diagnosis("", "not_observed", false, false, false)
                .0,
            "provider_error"
        );
    }
}
