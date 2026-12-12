// SPDX-License-Identifier: MulanPSL-2.0
//! Serialize code steps within a Pilot session while other RTDL leaves run independently.

use super::{
    COMMAND_TIMEOUT, PlanRuntime, Progress, safe_resolve, terminate_command_group, workspace_root,
};
use anyhow::{Context, Result, bail, ensure};
use nix::sys::signal::Signal;
use serde_json::{Value, json};
use std::collections::HashMap;
use std::ffi::OsString;
use std::process::Stdio;
use std::sync::{Arc, Weak};
use std::time::Duration;
use tokio::io::{AsyncBufReadExt, AsyncReadExt, AsyncWriteExt, BufReader};
use tokio::process::{Child, Command};
use tokio::sync::Mutex;
use tokio::time::{Instant, sleep, timeout};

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

pub(crate) fn interpreter() -> Option<OsString> {
    std::env::var_os("ROBONIX_EXECUTOR_PYTHON").filter(|path| !path.is_empty())
}

impl Sessions {
    async fn slot(&self, key: SessionKey) -> Result<Slot> {
        let mut workers = self.workers.lock().await;
        if let Some((last, slot)) = workers.get_mut(&key) {
            *last = Instant::now();
            return Ok(slot.clone());
        }
        if workers.is_empty() {
            tokio::spawn(evict_idle(Arc::downgrade(&self.workers)));
        }
        // Failed starts and resets have no namespace to preserve.
        workers.retain(|_, (_, slot)| {
            Arc::strong_count(slot) > 1 || !slot.try_lock().is_ok_and(|worker| worker.is_none())
        });
        ensure!(workers.len() < 16, "all 16 Python sessions are in use");
        let slot = Slot::default();
        workers.insert(key, (Instant::now(), slot.clone()));
        Ok(slot)
    }
}

async fn evict_idle(weak: Weak<Workers>) {
    let idle = Duration::from_secs(1800);
    loop {
        sleep(idle).await;
        let Some(workers) = weak.upgrade() else {
            return;
        };
        let mut workers = workers.lock().await;
        workers.retain(|_, (last, slot)| last.elapsed() < idle || Arc::strong_count(slot) > 1);
        if workers.is_empty() {
            return;
        }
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
                let [stdout, stderr] = progress.drain();
                frame["stdout"] = stdout.into();
                frame["stderr"] = stderr.into();
                return Ok(frame);
            }
            let [stream, text]: [String; 2] = serde_json::from_value(frame)?;
            progress.write(stream == "stderr", text.as_bytes());
        }
    }
}

async fn request(args: &str) -> Result<Vec<u8>> {
    const LIMIT: u64 = 256 * 1024;
    let mut step: Value = serde_json::from_str(args)?;
    let fields = step.as_object_mut().context("expected Python arguments")?;
    fields.remove("wait_seconds");
    ensure!(fields.len() == 1, "provide exactly one of code or path");
    if let Some(path) = step["path"].as_str() {
        let path = safe_resolve(path)?;
        ensure!(
            tokio::fs::metadata(&path).await?.is_file(),
            "expected a regular file"
        );
        let file = tokio::fs::File::open(path).await?;
        let mut code = String::new();
        file.take(LIMIT + 1).read_to_string(&mut code).await?;
        step["code"] = json!(code);
    }
    let code = step["code"]
        .as_str()
        .context("provide code or path as a string")?;
    ensure!(
        code.len() <= LIMIT as usize,
        "Python source exceeds 256 KiB"
    );
    Ok(serde_json::to_vec(&step)?)
}

pub(super) async fn run(
    args: &str,
    runtime: &PlanRuntime,
    plan_id: &str,
    progress: &Progress,
) -> Result<(String, String)> {
    let executable = interpreter().context("run_python is disabled")?;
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
        None => Worker::start(executable)?,
    };
    let mut result = worker
        .step(&request, progress, runtime, plan_id, deadline)
        .await?;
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
        let request = br#"{"code":"import time\ntry:\n print('ready')\n time.sleep(20)\nfinally:\n raise RuntimeError('cleanup failed')"}"#;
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
    async fn empty_slots_do_not_exhaust_capacity() {
        let sessions = Sessions::default();
        let active = sessions
            .slot(("user".into(), "active".into()))
            .await
            .unwrap();
        for i in 0..20 {
            sessions.slot(("user".into(), i.to_string())).await.unwrap();
        }
        assert!(Arc::ptr_eq(
            &active,
            &sessions
                .slot(("user".into(), "active".into()))
                .await
                .unwrap()
        ));
    }
}
