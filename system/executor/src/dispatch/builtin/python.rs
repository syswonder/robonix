// SPDX-License-Identifier: MulanPSL-2.0
//! Serialize code steps within a Pilot session while other RTDL leaves run independently.

use super::{
    COMMAND_TIMEOUT, PlanRuntime, Progress, safe_resolve, terminate_command_group, workspace_root,
};
use anyhow::{Context, Result, bail, ensure};
use nix::sys::signal::Signal;
use serde::Deserialize;
use serde_json::{Value, json};
use std::collections::HashMap;
use std::ffi::OsString;
use std::process::Stdio;
use std::sync::Arc;
use std::time::Duration;
use tokio::io::{AsyncBufReadExt, AsyncReadExt, AsyncWriteExt, BufReader};
use tokio::process::{Child, Command};
use tokio::sync::Mutex;
use tokio::time::{Instant, sleep, timeout};

const MAX_SESSIONS: usize = 16;
const IDLE: Duration = Duration::from_secs(1800);
const MAX_SOURCE: u64 = 256 * 1024;

type Slot = Arc<Mutex<Option<Worker>>>;
type SessionKey = (String, String);
type Workers = Mutex<HashMap<SessionKey, (Instant, Slot)>>;

/// A Pilot session can reuse its interpreter across plans for the same caller.
#[derive(Clone, Default)]
pub(crate) struct Sessions {
    /// The map lock never spans a Python step. Each slot has its own queue.
    workers: Arc<Workers>,
}

/// Python child with a private protocol on stdin and stdout.
struct Worker {
    /// Kill the session process on eviction or Executor shutdown.
    child: Child,
}

/// `python3` from `PATH` unless the deployment selects another interpreter.
pub(super) fn interpreter() -> OsString {
    std::env::var_os("ROBONIX_EXECUTOR_PYTHON")
        .filter(|path| !path.is_empty())
        .unwrap_or_else(|| "python3".into())
}

impl Sessions {
    /// The session's slot. Other sessions unused for [`IDLE`] are dropped, and
    /// so is the least recently used one when [`MAX_SESSIONS`] exist.
    async fn slot(&self, key: SessionKey) -> Result<Slot> {
        let mut workers = self.workers.lock().await;
        let busy = |slot: &Slot| Arc::strong_count(slot) > 1;
        workers.retain(|k, (last, slot)| *k == key || last.elapsed() < IDLE || busy(slot));
        if !workers.contains_key(&key) && workers.len() >= MAX_SESSIONS {
            let oldest = workers
                .iter()
                .filter(|(_, (_, slot))| !busy(slot))
                .min_by_key(|(_, (last, _))| *last)
                .map(|(key, _)| key.clone())
                .with_context(|| format!("all {MAX_SESSIONS} Python sessions are busy"))?;
            workers.remove(&oldest);
        }
        let (last, slot) = workers
            .entry(key)
            .or_insert_with(|| (Instant::now(), Slot::default()));
        *last = Instant::now();
        Ok(slot.clone())
    }
}

impl Drop for Worker {
    fn drop(&mut self) {
        // A broken protocol or an exiting interpreter can leave subprocesses behind.
        if let Some(pid) = self.child.id() {
            terminate_command_group(pid, Signal::SIGKILL);
        }
    }
}

impl Worker {
    fn start(executable: OsString) -> Result<Self> {
        let child = Command::new(executable)
            .args(["-u", "-c", include_str!("worker.py")])
            .current_dir(workspace_root())
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .process_group(0)
            .kill_on_drop(true)
            .spawn()
            .context("cannot start Python interpreter")?;
        Ok(Self { child })
    }

    /// Run one step, interrupting it on cancellation or at the deadline.
    async fn step(
        &mut self,
        request: &[u8],
        progress: &Progress,
        runtime: &PlanRuntime,
        plan_id: &str,
        deadline: std::pin::Pin<&mut tokio::time::Sleep>,
    ) -> Result<Value> {
        let pid = self.child.id().context("Python exited")?;
        let exchange = self.exchange(request, progress);
        tokio::pin!(exchange);
        let reason = tokio::select! {
            result = &mut exchange => return result.context("Python session reset"),
            _ = runtime.wait_for_cancel(plan_id) => "Python step canceled".to_owned(),
            _ = deadline => format!("Python step timed out after {:?}", *COMMAND_TIMEOUT),
        };
        // Let the SDK close active channels before resorting to a forced stop.
        terminate_command_group(pid, Signal::SIGINT);
        let Ok(Ok(mut reply)) = timeout(Duration::from_secs(5), &mut exchange).await else {
            bail!("{reason}. Python session reset, capability termination unconfirmed");
        };
        if reply.get("error").is_none() || reply["interrupted"] == true {
            reply["error"] = json!(reason);
        }
        Ok(reply)
    }

    /// Send one step and collect its output frames until the final result object.
    async fn exchange(&mut self, request: &[u8], progress: &Progress) -> Result<Value> {
        let input = self.child.stdin.as_mut().unwrap();
        input.write_all(request).await?;
        input.write_all(b"\n").await?;
        let output = self.child.stdout.as_mut().unwrap();
        let mut reader = BufReader::new(output);
        let mut line = Vec::new();
        loop {
            line.clear();
            (&mut reader)
                .take(4 * 1024 * 1024)
                .read_until(b'\n', &mut line)
                .await?;
            ensure!(
                line.last() == Some(&b'\n'),
                "Python exited or exceeded the response limit"
            );
            let mut frame: Value = serde_json::from_slice(&line)?;
            if frame.is_object() {
                let mut unread = progress.take();
                for stream in ["stdout", "stderr"] {
                    frame[stream] = unread[stream].take();
                }
                return Ok(frame);
            }
            let [stream, text]: [String; 2] = serde_json::from_value(frame)?;
            progress.write(stream == "stderr", text.as_bytes());
        }
    }
}

/// Encode the source of a step for the worker.
async fn request(args: &str) -> Result<Vec<u8>> {
    #[derive(Deserialize)]
    struct Args {
        code: Option<String>,
        path: Option<String>,
    }
    let args: Args = serde_json::from_str(args)?;
    let (code, filename) = match (args.code, args.path) {
        (Some(code), None) => (code, "<run_python>".to_owned()),
        (None, Some(path)) => {
            let file = safe_resolve(&path)?;
            // Reading a FIFO would block without reacting to a cancellation.
            let metadata = tokio::fs::metadata(&file).await?;
            ensure!(metadata.is_file(), "{path} is not a regular file");
            ensure!(metadata.len() <= MAX_SOURCE, "{path} exceeds 256 KiB");
            (tokio::fs::read_to_string(file).await?, path)
        }
        _ => bail!("provide exactly one of code or path"),
    };
    ensure!(
        code.len() as u64 <= MAX_SOURCE,
        "Python source exceeds 256 KiB"
    );
    Ok(serde_json::to_vec(
        &json!({"code": code, "filename": filename}),
    )?)
}

/// Run one step in the caller's session. Returns its output and its error, which
/// is empty on success.
pub(super) async fn run(
    args: &str,
    runtime: &PlanRuntime,
    plan_id: &str,
    progress: &Progress,
) -> Result<(String, String)> {
    let key = runtime.python_session(plan_id).await?;
    let request = request(args).await?;
    let slot = runtime.python.slot(key).await?;
    let deadline = sleep(*COMMAND_TIMEOUT);
    tokio::pin!(deadline);
    let mut guard = tokio::select! {
        biased;
        _ = runtime.wait_for_cancel(plan_id) => bail!("Python step canceled before execution"),
        _ = &mut deadline => bail!("Python step timed out waiting for the session"),
        guard = slot.lock() => guard,
    };
    let mut worker = match guard.take() {
        Some(worker) => worker,
        None => Worker::start(interpreter())?,
    };
    let step = worker.step(&request, progress, runtime, plan_id, deadline);
    let mut result = match step.await {
        Ok(result) => result,
        // The session is lost, but its last output may explain why.
        Err(error) => return Ok((progress.take().to_string(), format!("{error:#}"))),
    };
    *guard = Some(worker);
    let fields = result.as_object_mut().context("invalid Python response")?;
    fields.remove("interrupted");
    let error = match fields.remove("error") {
        Some(Value::String(message)) => message,
        _ => String::new(),
    };
    Ok((result.to_string(), error))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn cancellation_preserves_cleanup_traceback() {
        let runtime = PlanRuntime::default();
        runtime
            .register_plan("p", Default::default())
            .await
            .unwrap();
        let mut worker = Worker::start("python3".into()).unwrap();
        let progress = Progress::default();
        let request = br#"{"filename":"step","code":"import time\ntry:\n print('ready')\n time.sleep(20)\nfinally:\n raise RuntimeError('cleanup failed')"}"#;
        let deadline = sleep(Duration::from_secs(10));
        tokio::pin!(deadline);
        let (reply, _) = tokio::join!(
            worker.step(request, &progress, &runtime, "p", deadline),
            async {
                timeout(Duration::from_secs(5), async {
                    while progress.take()["stdout"] == "" {
                        sleep(Duration::from_millis(10)).await;
                    }
                })
                .await
                .unwrap();
                runtime
                    .cancel_plan_control(&Default::default(), "p", 1)
                    .await
                    .unwrap();
            }
        );
        let reply = reply.unwrap();
        let error = reply["error"].as_str().unwrap();
        assert!(
            error.contains("Traceback") && error.contains("RuntimeError: cleanup failed"),
            "{error}"
        );
    }

    #[tokio::test]
    async fn a_new_session_replaces_the_oldest_idle_one() {
        let sessions = Sessions::default();
        let key = |i: usize| ("user".to_owned(), i.to_string());
        let mut busy = vec![sessions.slot(key(0)).await.unwrap()];
        for i in 1..20 {
            sessions.slot(key(i)).await.unwrap();
        }
        assert!(Arc::ptr_eq(&busy[0], &sessions.slot(key(0)).await.unwrap()));
        for i in 1..MAX_SESSIONS {
            busy.push(sessions.slot(key(i)).await.unwrap());
        }
        assert!(sessions.slot(key(MAX_SESSIONS)).await.is_err());
    }
}
