// SPDX-License-Identifier: MulanPSL-2.0
//! Unread output of an in-flight Python or shell leaf.

use anyhow::Result;
use serde_json::{Value, json};
use std::sync::{Arc, Mutex};
use std::time::Duration;

const LIMIT: usize = 8192;

/// Shared by the process reader and same-session progress queries.
#[derive(Clone, Default)]
pub(crate) struct Progress {
    /// Unread stdout and stderr bytes. Preserve split UTF-8 until a read.
    streams: Arc<Mutex<[Vec<u8>; 2]>>,
}

/// How long a step may run before it reports progress.
pub(super) fn window(args: &str) -> Result<Duration> {
    let args: Value = serde_json::from_str(args)?;
    let seconds = args.get("wait_seconds").map_or(Some(15), Value::as_u64);
    let Some(seconds @ 1..=120) = seconds else {
        anyhow::bail!("wait_seconds must be an integer from 1 to 120");
    };
    Ok(Duration::from_secs(seconds))
}

impl Progress {
    /// Append output, keeping only the last [`LIMIT`] bytes of each stream.
    pub(crate) fn write(&self, stderr: bool, bytes: &[u8]) {
        let mut streams = self.streams.lock().unwrap();
        let buf = &mut streams[usize::from(stderr)];
        let keep = LIMIT + 1;
        let bytes = &bytes[bytes.len().saturating_sub(keep)..];
        buf.drain(..(buf.len() + bytes.len()).saturating_sub(keep));
        buf.extend_from_slice(bytes);
    }

    /// Return the unread output and mark it as read.
    pub(crate) fn take(&self) -> Value {
        let [stdout, stderr] = std::mem::take(&mut *self.streams.lock().unwrap());
        json!({"stdout": tail(&stdout), "stderr": tail(&stderr)})
    }
}

/// Last [`LIMIT`] bytes as text, with each progress bar reduced to its last state.
fn tail(bytes: &[u8]) -> String {
    let mut text = String::new();
    if bytes.len() > LIMIT {
        text.push_str("[truncated]\n");
    }
    let bytes = &bytes[bytes.len().saturating_sub(LIMIT)..];
    for line in String::from_utf8_lossy(bytes).split_inclusive('\n') {
        let body = line.trim_end_matches(['\r', '\n']);
        text.push_str(body.rsplit('\r').next().unwrap());
        if line.ends_with('\n') {
            text.push('\n');
        }
    }
    text
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_consume_only_new_output() {
        let p = Progress::default();
        p.write(false, b"start\r\n10%\r20%");
        p.write(false, b"\r30%\r");
        assert_eq!(p.take(), json!({"stdout":"start\n30%","stderr":""}));
        p.write(true, &[b'x'; LIMIT + 10]);
        p.write(true, b"finish");
        let result = p.take();
        assert_eq!(result["stdout"], "");
        let text = result["stderr"].as_str().unwrap();
        assert!(text.starts_with("[truncated]") && text.ends_with("finish"));
        assert_eq!(p.take(), json!({"stdout":"","stderr":""}));
        assert_eq!(window("{}").unwrap().as_secs(), 15);
        assert_eq!(window(r#"{"wait_seconds":120}"#).unwrap().as_secs(), 120);
        assert!(window(r#"{"wait_seconds":121}"#).is_err());
        assert!(window(r#"{"wait_seconds":0}"#).is_err());
    }
}
