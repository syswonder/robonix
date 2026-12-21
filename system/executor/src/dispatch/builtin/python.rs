// SPDX-License-Identifier: MulanPSL-2.0
//! Serialize code steps within a Pilot session while other RTDL leaves run independently.

use super::{
    COMMAND_TIMEOUT, PlanRuntime, StepOutput, Writer, output_dir, safe_resolve,
    terminate_command_group, workspace_root,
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
use tokio::io::{AsyncBufReadExt, AsyncWriteExt, BufReader, Lines};
use tokio::process::{Child, ChildStdout, Command};
use tokio::sync::Mutex;
use tokio::time::{Instant, sleep, timeout};

/// Executor is not told when a Pilot session ends, so a process unused for this
/// long is stopped when another session runs a step.
const IDLE: Duration = Duration::from_secs(30 * 60);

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
    /// Kept between steps: it may already hold output of a background thread.
    frames: Lines<BufReader<ChildStdout>>,
}

/// `python3` from `PATH` unless the deployment selects another interpreter.
pub(super) fn interpreter() -> OsString {
    std::env::var_os("ROBONIX_EXECUTOR_PYTHON")
        .filter(|path| !path.is_empty())
        .unwrap_or_else(|| "python3".into())
}

impl Sessions {
    /// The session's slot. Other sessions unused for [`IDLE`] are dropped.
    async fn slot(&self, key: SessionKey) -> Slot {
        let mut workers = self.workers.lock().await;
        let busy = |slot: &Slot| Arc::strong_count(slot) > 1;
        workers.retain(|k, (last, slot)| *k == key || last.elapsed() < IDLE || busy(slot));
        let (last, slot) = workers
            .entry(key)
            .or_insert_with(|| (Instant::now(), Slot::default()));
        *last = Instant::now();
        slot.clone()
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
        let mut child = Command::new(executable)
            .args(["-u", "-c", include_str!("worker.py")])
            .current_dir(workspace_root())
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .process_group(0)
            .kill_on_drop(true)
            .spawn()
            .context("cannot start Python interpreter")?;
        let stdout = child.stdout.take().context("Python has no stdout")?;
        let frames = BufReader::new(stdout).lines();
        Ok(Self { child, frames })
    }

    /// Run one step, interrupting it on cancellation or at the deadline.
    async fn step(
        &mut self,
        request: &[u8],
        output: &mut [Writer; 2],
        runtime: &PlanRuntime,
        plan_id: &str,
        deadline: std::pin::Pin<&mut tokio::time::Sleep>,
    ) -> Result<Value> {
        let pid = self.child.id().context("Python exited")?;
        let exchange = self.exchange(request, output);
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

    /// Send one step and store its output frames until the final result object.
    async fn exchange(&mut self, request: &[u8], output: &mut [Writer; 2]) -> Result<Value> {
        let input = self.child.stdin.as_mut().unwrap();
        input.write_all(request).await?;
        input.write_all(b"\n").await?;
        loop {
            let line = self.frames.next_line().await?.context("Python exited")?;
            let frame: Value = serde_json::from_str(&line)?;
            if frame.is_object() {
                return Ok(frame);
            }
            let [stream, text]: [String; 2] = serde_json::from_value(frame)?;
            let writer = &mut output[usize::from(stream == "stderr")];
            writer.write(text.as_bytes()).await;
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
            (tokio::fs::read_to_string(file).await?, path)
        }
        _ => bail!("provide exactly one of code or path"),
    };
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
    step_output: &StepOutput,
) -> Result<(String, String)> {
    let key = runtime.python_session(plan_id).await?;
    let request = request(args).await?;
    let slot = runtime.python.slot(key).await;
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
    let mut files = step_output.open(&output_dir()?)?;
    let reply = worker
        .step(&request, &mut files, runtime, plan_id, deadline)
        .await;
    let (image, error) = match reply {
        Ok(mut reply) => {
            *guard = Some(worker);
            let error = reply["error"].as_str().unwrap_or_default().to_owned();
            (reply.get_mut("image_base64").map(Value::take), error)
        }
        // The session is lost, but its last output may explain why.
        Err(error) => (None, format!("{error:#}")),
    };
    let [stdout, stderr] = files;
    let failure = stdout.finish().await.or(stderr.finish().await);
    let finished = step_output.clone();
    let mut output = tokio::task::spawn_blocking(move || {
        finished.finish(failure, crate::output_view::inline_bytes())
    })
    .await??;
    if let Some(image) = image {
        output.insert("image_base64".into(), image);
    }
    Ok((Value::Object(output).to_string(), error))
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
        let dir = crate::output_view::tests::TempDir::new();
        let output = StepOutput::default();
        let mut files = output.open(&dir.0).unwrap();
        let request = br#"{"filename":"step","code":"import time\ntry:\n print('ready')\n time.sleep(20)\nfinally:\n raise RuntimeError('cleanup failed')"}"#;
        let deadline = sleep(Duration::from_secs(10));
        tokio::pin!(deadline);
        let (reply, _) = tokio::join!(
            worker.step(request, &mut files, &runtime, "p", deadline),
            async {
                timeout(Duration::from_secs(5), async {
                    while output.progress().get("stdout").is_none() {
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
        assert_eq!(reply["error"], "RuntimeError: cleanup failed");
        assert_eq!(reply["interrupted"], false);
        let [stdout, stderr] = files;
        assert!(stdout.finish().await.or(stderr.finish().await).is_none());
        let streams = output.finish(None, 1 << 20).unwrap();
        let traceback = streams["stderr"].as_str().unwrap();
        assert!(traceback.contains("KeyboardInterrupt") && traceback.contains("cleanup failed"));
    }
}
