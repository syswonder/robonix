// SPDX-License-Identifier: MulanPSL-2.0
// Author: wheatfox <wheatfox17@icloud.com>
//
// dispatch/builtin.rs — built-in tool implementations

pub(crate) mod python;
mod step_output;
pub(crate) use step_output::StepOutput;
use step_output::Writer;

use crate::pb::executor::RtdlEvent;
use crate::pb::pilot::CapabilityCallResult;
use crate::pb::pilot::rtdl_node_state::RtdlNodeStateEnum;
use crate::plan_runtime::PlanRuntime;
use crate::rtdl_events::{self, NodeEventContext};
use robonix_atlas::client::AtlasClient;
use robonix_atlas::pb as atlas_pb;
use serde::Deserialize;
use std::path::{Path, PathBuf};
use std::sync::LazyLock;
use std::time::Duration;
use tokio::sync::mpsc::Sender;
use tonic::Status;

/// Workspace root for file operations. All file paths are resolved relative to
/// this directory, and path traversal beyond it is rejected.
/// > `wheatfox's note: the definition of this "workspace" is where all the built-in tools
/// > like read_file, write_file, exec command will be ran, as the linux CWD`
fn workspace_root() -> PathBuf {
    std::env::var("ROBONIX_WORKSPACE")
        .map(PathBuf::from)
        .unwrap_or_else(|_| std::env::current_dir().unwrap_or_else(|_| PathBuf::from(".")))
}

/// Resolve a user-supplied path and ensure it stays within the workspace root.
/// Returns the canonical path on success, or an error if the path escapes the
/// allowed directory (path traversal).
fn safe_resolve(user_path: &str) -> anyhow::Result<PathBuf> {
    safe_resolve_in(&workspace_root(), user_path)
}

/// [`safe_resolve`] against an explicit root. Tests call this directly: the
/// workspace root comes from a process-wide environment variable, and setting
/// it from parallel tests leaks one test's root into another's file ops.
fn safe_resolve_in(workspace: &Path, user_path: &str) -> anyhow::Result<PathBuf> {
    let root = workspace
        .canonicalize()
        .unwrap_or_else(|_| workspace.to_path_buf());
    let candidate = if Path::new(user_path).is_absolute() {
        PathBuf::from(user_path)
    } else {
        root.join(user_path)
    };
    // Canonicalize to resolve ".." components. If the file doesn't exist yet
    // (write_file), canonicalize the parent directory instead.
    let resolved = if candidate.exists() {
        candidate.canonicalize()?
    } else {
        let parent = candidate
            .parent()
            .ok_or_else(|| anyhow::anyhow!("invalid path: no parent directory"))?;
        let parent_resolved = parent.canonicalize().map_err(|_| {
            anyhow::anyhow!("parent directory does not exist: {}", parent.display())
        })?;
        parent_resolved.join(
            candidate
                .file_name()
                .ok_or_else(|| anyhow::anyhow!("invalid path: no file name"))?,
        )
    };
    if !resolved.starts_with(&root) {
        anyhow::bail!(
            "path traversal denied: {} resolves outside workspace {}",
            user_path,
            root.display()
        );
    }
    Ok(resolved)
}

use crate::pb::pilot::CapabilityCall;

type Events = Sender<Result<RtdlEvent, Status>>;

/// One in-process builtin (no network, runs in executor's own process).
/// With `events`, a long code step reports once that it is still running.
pub async fn execute(
    call: &CapabilityCall,
    runtime: &PlanRuntime,
    atlas: &mut AtlasClient,
    plan_id: &str,
    events: Option<(&NodeEventContext, &Events)>,
) -> CapabilityCallResult {
    let Some(op) = call
        .contract_id
        .strip_prefix("robonix/system/executor/builtin/")
    else {
        return super::error_result(call, "unknown Executor builtin contract".into());
    };
    if op == "cancel_plan" {
        return runtime.cancel_plan_builtin(call, plan_id).await;
    }
    if op == "get_plan_status" {
        return runtime.get_plan_status_builtin(call, plan_id).await;
    }
    if op == "get_all_plans" {
        return runtime.get_all_plans_builtin(call).await;
    }
    if op == "read_capability_doc" {
        return read_capability_doc(call, atlas).await;
    }

    let step_output = StepOutput::default();
    let work = run(op, &call.args_json, runtime, plan_id, &step_output);
    let result = match events {
        Some((node, tx)) if matches!(op, "run_python" | "run_command") => {
            match progress_window(&call.args_json) {
                Ok(window) => report_after(window, work, &step_output, runtime, node, tx).await,
                Err(error) => Err(error),
            }
        }
        _ => work.await,
    };
    let mut out = CapabilityCallResult {
        call_id: call.call_id.clone(),
        provider_id: call.provider_id.clone(),
        contract_id: call.contract_id.clone(),
        ..Default::default()
    };
    match result {
        Ok((output, error)) => {
            out.success = error.is_empty();
            out.output = output;
            out.error = error;
        }
        Err(e) => {
            out.success = false;
            out.error = e.to_string();
        }
    }
    out
}

/// How long a step may run before it reports progress.
fn progress_window(args: &str) -> anyhow::Result<Duration> {
    let args: serde_json::Value = serde_json::from_str(args)?;
    let seconds = args.get("wait_seconds").map_or(Some(15), |v| v.as_u64());
    let Some(seconds @ 1..=120) = seconds else {
        anyhow::bail!("wait_seconds must be an integer from 1 to 120");
    };
    Ok(Duration::from_secs(seconds))
}

/// Wait for `work`. If it outlasts `window`, send one RUNNING event with its
/// output files and let `get_plan_status` report them again. Dependent nodes still
/// wait for the result.
async fn report_after<T>(
    window: Duration,
    work: impl Future<Output = T>,
    step_output: &StepOutput,
    runtime: &PlanRuntime,
    node: &NodeEventContext,
    tx: &Events,
) -> T {
    tokio::pin!(work);
    // A full or closed event queue must not delay the result.
    tokio::select! {
        biased;
        result = &mut work => return result,
        Ok(permit) = async {
            tokio::time::sleep(window).await;
            tx.reserve().await
        } => {
            let detail = format!("still running: {}", step_output.progress());
            let running = RtdlNodeStateEnum::Running as u32;
            permit.send(Ok(rtdl_events::node_state(node, running, detail, None)));
        }
    }
    let (plan_id, op_id) = (&node.plan_id, &node.op_id);
    runtime
        .set_progress(plan_id, op_id, Some(step_output.clone()))
        .await;
    let result = work.await;
    runtime.set_progress(plan_id, op_id, None).await;
    result
}

/// Returns the output and, for a Python step that raised, its error.
async fn run(
    op: &str,
    args_json: &str,
    runtime: &PlanRuntime,
    plan_id: &str,
    step_output: &StepOutput,
) -> anyhow::Result<(String, String)> {
    let output = match op {
        "run_python" => return python::run(args_json, runtime, plan_id, step_output).await,
        "read_file" => read_file(args_json),
        "write_file" => write_file(args_json),
        "patch_file" => patch_file(args_json),
        "list_dir" => list_dir(args_json),
        "run_command" => run_command(args_json, runtime, plan_id, step_output).await,
        other => anyhow::bail!("unknown builtin: {}", other),
    }?;
    Ok((output, String::new()))
}

/// Static metadata for the builtin ops. Used by main.rs to declare them
/// against atlas at startup so pilot can discover them like any other provider.
pub struct BuiltinSpec {
    /// Operation name used as the builtin contract's final path segment.
    pub op: &'static str,
    /// Human-readable capability description advertised through Atlas.
    pub description: &'static str,
    /// JSON Schema describing the arguments accepted by this builtin.
    pub input_schema_json: &'static str,
}

pub const BUILTINS: &[BuiltinSpec] = &[
    BuiltinSpec {
        op: "read_file",
        description: "Read a file and return its contents",
        input_schema_json: r#"{"type":"object","properties":{"path":{"type":"string","description":"Absolute or relative file path"}},"required":["path"]}"#,
    },
    BuiltinSpec {
        op: "write_file",
        description: "Write content to a file (creates or overwrites)",
        input_schema_json: r#"{"type":"object","properties":{"path":{"type":"string"},"content":{"type":"string"}},"required":["path","content"]}"#,
    },
    BuiltinSpec {
        op: "patch_file",
        description: "Replace the first occurrence of a string in a file",
        input_schema_json: r#"{"type":"object","properties":{"path":{"type":"string"},"old":{"type":"string"},"new":{"type":"string"}},"required":["path","old","new"]}"#,
    },
    BuiltinSpec {
        op: "list_dir",
        description: "List files and directories at a path",
        input_schema_json: r#"{"type":"object","properties":{"path":{"type":"string","description":"Directory path (default: current dir)"}}}"#,
    },
    BuiltinSpec {
        op: "run_python",
        description: "Run Python in this session's persistent namespace. Imports, variables and loaded models survive across plans. Only print() text and the last display(image) come back. Calls in one session run one at a time.",
        input_schema_json: r#"{"type":"object","properties":{"wait_seconds":{"type":"integer","minimum":1,"maximum":120,"default":15,"description":"Seconds to wait before a still-running call reports progress. Use long waits for downloads and model loads. The call keeps running afterwards"},"code":{"type":"string","description":"Inline source for a short step"},"path":{"type":"string","description":"Workspace Python file to run in the same namespace, for a longer script"}},"oneOf":[{"required":["code"]},{"required":["path"]}],"additionalProperties":false}"#,
    },
    BuiltinSpec {
        op: "run_command",
        description: "Run a shell command in a fresh bash process in the workspace. Returns stdout, stderr and any nonzero exit code. Use it for installs, tests, CLI tools and scripts that need their own process.",
        input_schema_json: r#"{"type":"object","properties":{"wait_seconds":{"type":"integer","minimum":1,"maximum":120,"default":15,"description":"Seconds to wait before a still-running call reports progress. Use long waits for downloads and model loads. The call keeps running afterwards"},"command":{"type":"string"}},"required":["command"]}"#,
    },
    BuiltinSpec {
        op: "cancel_plan",
        description: "Cancellation for an in-flight RTDL plan by plan_id",
        input_schema_json: r#"{"type":"object","properties":{"plan_id":{"type":"string","description":"RTDL Plan.plan_id to cancel"},"wait_ms":{"type":"integer","minimum":0,"description":"Optional milliseconds to wait for the target plan to stop; default 5000"}},"required":["plan_id"]}"#,
    },
    BuiltinSpec {
        op: "get_all_plans",
        description: "List every in-flight RTDL plan with its plan_id, a short description of the task, op_count, and cancelled flag. Call this to discover which plans are currently running, then inspect one with get_plan_status before stopping it. Takes no arguments.",
        input_schema_json: r#"{"type":"object","properties":{}}"#,
    },
    BuiltinSpec {
        op: "get_plan_status",
        description: "Show each op’s current state and, for still-running Python steps and shell commands in your session, the stdout and stderr files with their last characters. Search a file with run_command for more. Use the plan_id from the progress event. Completion arrives automatically. Errors if the plan is not active; get_all_plans lists running plans.",
        input_schema_json: r#"{"type":"object","properties":{"plan_id":{"type":"string","description":"RTDL Plan.plan_id to inspect"}},"required":["plan_id"]}"#,
    },
    BuiltinSpec {
        op: "read_capability_doc",
        description: "Read a capability provider's full manual (CAPABILITY.md or SKILL.md) by provider_id. Call this to learn how to use a provider before invoking it. Only providers listed as having a doc carry one; never guess or read a file path for docs.",
        input_schema_json: r#"{"type":"object","properties":{"provider_id":{"type":"string","description":"The provider_id whose manual to read"}},"required":["provider_id"]}"#,
    },
];

/// JSON arguments selecting whose registered capability documentation to read.
#[derive(Deserialize)]
struct DocArgs {
    /// Provider ID used to look up the registered manual in Atlas.
    provider_id: String,
}

/// Apply the `read_capability_doc` builtin: fetch a provider's registered
/// manual *content* from atlas and return it as markdown text.
///
/// Unlike `read_file`, this does not read the manual from disk — atlas serves
/// the content the provider sent at registration, so it works regardless of the
/// provider's (possibly containerised) mount layout. Errors when the provider
/// is unknown or registered no doc. Long results are retained as files when
/// the model-visible event is prepared.
async fn read_capability_doc(
    call: &CapabilityCall,
    atlas: &mut AtlasClient,
) -> CapabilityCallResult {
    let mut out = CapabilityCallResult {
        call_id: call.call_id.clone(),
        provider_id: call.provider_id.clone(),
        contract_id: call.contract_id.clone(),
        ..Default::default()
    };
    let provider_id = match serde_json::from_str::<DocArgs>(&call.args_json) {
        Ok(a) => a.provider_id.trim().to_string(),
        Err(e) => {
            out.error = format!("invalid read_capability_doc args: {e}");
            return out;
        }
    };
    if provider_id.is_empty() {
        out.error = "read_capability_doc: provider_id is required".to_string();
        return out;
    }
    match atlas
        .query_capabilities(&provider_id, "", atlas_pb::Transport::Unspecified)
        .await
    {
        Ok(providers) => match providers.iter().find(|p| p.id == provider_id) {
            Some(p) => {
                let doc = render_provider_doc(p);
                if doc.is_empty() {
                    out.error = format!("provider '{provider_id}' published no documentation");
                } else {
                    out.success = true;
                    out.output = doc;
                }
            }
            None => {
                out.error = format!("no provider '{provider_id}' registered in atlas");
            }
        },
        Err(e) => {
            out.error = format!("atlas query for '{provider_id}' failed: {e}");
        }
    }
    out
}

/// Everything atlas knows that helps a caller use `provider`: its CAPABILITY.md
/// when it registered one, followed by the full description of each capability
/// the provider offers.
///
/// The planning catalogue prints only the opening paragraph of a description,
/// so this is where a caller reads the rest. Serving the descriptions as well
/// as the manual matters because a provider registers its descriptions from its
/// contracts, always, while CAPABILITY.md is hand-written and usually absent —
/// answering only from the manual left this builtin with nothing to return for
/// most providers.
fn render_provider_doc(provider: &atlas_pb::CapabilityProvider) -> String {
    let mut doc = String::new();
    let manual = provider.capability_md.trim();
    if !manual.is_empty() {
        // A manual may refer to scripts beside it. Its path means nothing here
        // if the provider runs in a container or on another host.
        let path = Path::new(&provider.capability_md_path);
        if path.is_absolute()
            && path.is_file()
            && let Some(dir) = path.parent()
        {
            doc.push_str(&format!(
                "Directory of this manual: {}\nRelative paths in the manual start there. \
                 Use run_command to read and run those files.\n\n",
                dir.display()
            ));
        }
        doc.push_str(manual);
        doc.push('\n');
    }
    for cap in &provider.capabilities {
        let description = cap.description.trim();
        if description.is_empty() {
            continue;
        }
        doc.push_str(&format!("\n## {}\n\n{}\n", cap.contract_id, description));
    }
    doc
}

// ── Helpers ───────────────────────────────────────────────────────────────────

/// JSON arguments for reading a text file within the workspace.
#[derive(Deserialize)]
struct ReadArgs {
    /// File to read, resolved against and confined to the workspace root.
    path: String,
}
/// JSON arguments for creating or overwriting a text file within the workspace.
#[derive(Deserialize)]
struct WriteArgs {
    /// Destination file, resolved against and confined to the workspace root.
    path: String,
    /// Text written as the file's complete contents.
    content: String,
}
/// JSON arguments for replacing the first matching text in a workspace file.
#[derive(Deserialize)]
struct PatchArgs {
    /// File to modify, resolved against and confined to the workspace root.
    path: String,
    /// Literal text whose first occurrence is replaced.
    old: String,
    /// Replacement text inserted in place of the matched occurrence.
    new: String,
}
/// JSON arguments for listing entries in a workspace directory.
#[derive(Deserialize)]
struct ListArgs {
    /// Directory to list relative to the workspace root; omission selects the root.
    path: Option<String>,
}
/// JSON arguments for executing a shell command through the builtin.
#[derive(Deserialize)]
struct CmdArgs {
    /// Shell source passed to `bash -c` for execution.
    command: String,
}

fn read_file(args: &str) -> anyhow::Result<String> {
    let a: ReadArgs = serde_json::from_str(args)?;
    let path = safe_resolve(&a.path)?;
    if std::fs::metadata(&path)?.len() > crate::output_view::inline_bytes() as u64 {
        // Point at the file itself rather than copying it.
        let mut reference = crate::output_view::describe(&path)?;
        reference["note"] = "Too long to inline. Search this file with run_command (rg -n, or \
            grep -n -F), then read the matching lines with sed -n."
            .into();
        return Ok(reference.to_string());
    }
    Ok(std::fs::read_to_string(path)?)
}

fn write_file(args: &str) -> anyhow::Result<String> {
    let a: WriteArgs = serde_json::from_str(args)?;
    let path = safe_resolve(&a.path)?;
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).ok();
    }
    std::fs::write(&path, &a.content)?;
    Ok(format!(
        "wrote {} bytes to {}",
        a.content.len(),
        path.display()
    ))
}

fn patch_file(args: &str) -> anyhow::Result<String> {
    // TODO: use standard tools like sed, awk, etc.
    let a: PatchArgs = serde_json::from_str(args)?;
    let path = safe_resolve(&a.path)?;
    let content = std::fs::read_to_string(&path)?;
    if !content.contains(&a.old) {
        anyhow::bail!("old string not found in file");
    }
    std::fs::write(&path, content.replacen(&a.old, &a.new, 1))?;
    Ok(format!("patched {}", path.display()))
}

fn list_dir(args: &str) -> anyhow::Result<String> {
    let a: ListArgs = serde_json::from_str(args)?;
    let dir = a.path.as_deref().unwrap_or(".");
    let resolved = safe_resolve(dir)?;
    let mut items: Vec<String> = std::fs::read_dir(resolved)?
        .flatten()
        .map(|e| {
            let ft = e
                .file_type()
                .map(|t| if t.is_dir() { "dir" } else { "file" })
                .unwrap_or("?");
            format!("{} {}", ft, e.file_name().to_string_lossy())
        })
        .collect();
    items.sort();
    Ok(items.join("\n"))
}

/// Maximum command length to prevent abuse.
const MAX_COMMAND_LEN: usize = 8192;
/// Timeout of one shell command or Python step.
pub(crate) static COMMAND_TIMEOUT: LazyLock<Duration> = LazyLock::new(|| {
    const DEFAULT: Duration = Duration::from_secs(120);
    const KEY: &str = "ROBONIX_EXECUTOR_COMMAND_TIMEOUT_SECS";
    let Some(value) = std::env::var_os(KEY) else {
        return DEFAULT;
    };
    let Ok(seconds) = value.to_string_lossy().parse::<std::num::NonZeroU64>() else {
        robonix_scribe::warn!("[executor] invalid {KEY}, using {DEFAULT:?}");
        return DEFAULT;
    };
    Duration::from_secs(seconds.get())
});

/// Directory for the output files of a starting step.
fn output_dir() -> anyhow::Result<PathBuf> {
    crate::output_view::output_dir().map_err(|error| {
        anyhow::anyhow!("step not started: the temporary directory is unusable: {error}")
    })
}

async fn run_command(
    args: &str,
    runtime: &PlanRuntime,
    plan_id: &str,
    step_output: &StepOutput,
) -> anyhow::Result<String> {
    let dir = output_dir()?;
    run_command_in(
        args,
        runtime,
        plan_id,
        &dir,
        crate::output_view::inline_bytes(),
        step_output,
    )
    .await
}

/// Run a shell command with stdout and stderr copied to files, so Executor
/// holds almost none of its output in memory. Short output is read back
/// inline; long output stays on disk and is described for searching.
async fn run_command_in(
    args: &str,
    runtime: &PlanRuntime,
    plan_id: &str,
    dir: &Path,
    inline: usize,
    step_output: &StepOutput,
) -> anyhow::Result<String> {
    let a: CmdArgs = serde_json::from_str(args)?;
    if a.command.len() > MAX_COMMAND_LEN {
        anyhow::bail!(
            "command too long ({} bytes, max {})",
            a.command.len(),
            MAX_COMMAND_LEN
        );
    }
    if runtime.is_cancelled(plan_id).await {
        anyhow::bail!("command canceled before spawn");
    }

    let [stdout_file, stderr_file] = step_output.open(dir)?;
    use std::process::Stdio;
    let mut command = tokio::process::Command::new("bash");
    command
        .current_dir(workspace_root())
        .arg("-c")
        .arg(&a.command)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .kill_on_drop(true)
        .process_group(0);
    // `python3 script.py` then finds the packages that run_python imports.
    let python = PathBuf::from(python::interpreter());
    if let Some(bin) = python.parent().filter(|_| python.is_absolute()) {
        let path = std::env::var_os("PATH").unwrap_or_default();
        let dirs = std::iter::once(bin.into()).chain(std::env::split_paths(&path));
        command.env("PATH", std::env::join_paths(dirs)?);
    }
    let mut child = match command.spawn() {
        Ok(child) => child,
        Err(error) => {
            let _ = step_output.finish(None, inline);
            anyhow::bail!("failed to execute command: {error}");
        }
    };
    let pgid = child
        .id()
        .ok_or_else(|| anyhow::anyhow!("spawned command has no pid"))?;
    let (stdout, stderr) = (child.stdout.take(), child.stderr.take());
    let output = async move {
        let (stdout, stderr, status) = tokio::join!(
            spool(stdout, stdout_file),
            spool(stderr, stderr_file),
            child.wait()
        );
        std::io::Result::Ok((stdout?.or(stderr?), status?))
    };
    tokio::pin!(output);

    enum StopReason {
        Canceled,
        Timeout,
    }
    let stop_reason = tokio::select! {
        result = &mut output => {
            let (failure, status) =
                result.map_err(|e| anyhow::anyhow!("failed to execute command: {e}"))?;
            return Ok(command_result(step_output, status.code(), failure, inline)?);
        }
        _ = runtime.wait_for_cancel(plan_id) => StopReason::Canceled,
        _ = tokio::time::sleep(*COMMAND_TIMEOUT) => StopReason::Timeout,
    };

    terminate_command_group(pgid, nix::sys::signal::Signal::SIGTERM);
    let finished = match tokio::time::timeout(std::time::Duration::from_secs(2), &mut output).await
    {
        Ok(result) => result,
        Err(_) => {
            terminate_command_group(pgid, nix::sys::signal::Signal::SIGKILL);
            output.await
        }
    };
    let reason = match stop_reason {
        StopReason::Canceled => "command canceled".to_owned(),
        StopReason::Timeout => format!("command timed out after {}s", COMMAND_TIMEOUT.as_secs()),
    };
    let failure = finished.ok().and_then(|(failure, _)| failure);
    anyhow::bail!(
        "{reason}; output written before it stopped:\n{}",
        command_result(step_output, None, failure, inline)?
    )
}

/// Copy a command stream to its file. A failed write is returned and the rest
/// is drained, so storing output never blocks or breaks the command.
async fn spool(
    stream: Option<impl tokio::io::AsyncRead + Unpin>,
    mut file: Writer,
) -> std::io::Result<Option<std::io::Error>> {
    use tokio::io::AsyncReadExt;
    if let Some(mut stream) = stream {
        let mut buffer = vec![0; 64 * 1024];
        loop {
            let count = stream.read(&mut buffer).await?;
            if count == 0 {
                break;
            }
            file.write(&buffer[..count]).await;
        }
    }
    Ok(file.finish().await)
}

/// Short output as plain text with the exit code, or the reference to its files.
fn command_result(
    step_output: &StepOutput,
    code: Option<i32>,
    failure: Option<std::io::Error>,
    inline: usize,
) -> std::io::Result<String> {
    let mut output = step_output.finish(failure, inline)?;
    if output.contains_key("note") {
        output.insert("exit_code".into(), code.into());
        return Ok(serde_json::Value::Object(output).to_string());
    }
    let text = |name: &str| output[name].as_str().unwrap_or_default();
    Ok(format_command_output(text("stdout"), text("stderr"), code))
}

fn terminate_command_group(pgid: u32, signal: nix::sys::signal::Signal) {
    use nix::sys::signal::killpg;
    use nix::unistd::Pid;
    match killpg(Pid::from_raw(pgid as i32), signal) {
        Ok(()) | Err(nix::errno::Errno::ESRCH) => {}
        Err(error) => robonix_scribe::warn!(
            "[executor] signal {:?} command pgid {} failed: {}",
            signal,
            pgid,
            error
        ),
    }
}

/// Stdout, then stderr, then the exit code, which search commands need: grep
/// and rg exit 1 for no match and higher for errors.
fn format_command_output(stdout: &str, stderr: &str, code: Option<i32>) -> String {
    let mut result = stdout.to_owned();
    if !stderr.is_empty() {
        if !result.is_empty() && !result.ends_with('\n') {
            result.push('\n');
        }
        result.push_str("stderr: ");
        result.push_str(stderr);
    }
    if !result.is_empty() && !result.ends_with('\n') {
        result.push('\n');
    }
    result.push_str(&format!("exit code: {}", code.unwrap_or(-1)));
    result
}

#[cfg(test)]
mod tests {
    use super::*;

    async fn run(command: &str, dir: &Path, inline: usize) -> anyhow::Result<String> {
        let args = serde_json::json!({ "command": command }).to_string();
        let runtime = PlanRuntime::default();
        run_command_in(&args, &runtime, "test", dir, inline, &StepOutput::default()).await
    }

    #[tokio::test]
    async fn short_output_is_inline_with_its_exit_code() {
        let dir = crate::output_view::tests::TempDir::new();
        let no_match = run("printf 'alpha\\n' | grep -n -F -e absent", &dir.0, 1024).await;
        assert_eq!(no_match.unwrap(), "exit code: 1");
        let failed = run("printf 'diagnostic\\n' >&2; exit 2", &dir.0, 1024)
            .await
            .unwrap();
        assert_eq!(failed, "stderr: diagnostic\nexit code: 2");
        assert_eq!(std::fs::read_dir(&dir.0).unwrap().count(), 0);
    }

    #[tokio::test]
    async fn long_output_is_written_to_disk_whole_and_the_command_runs_once() {
        let dir = crate::output_view::tests::TempDir::new();
        let count = dir.0.join("count");
        let command = format!(
            "echo run >> '{}'; head -c 20000000 /dev/zero | tr '\\0' x; echo TAIL-972",
            count.display()
        );
        let reference: serde_json::Value =
            serde_json::from_str(&run(&command, &dir.0, 1024).await.unwrap()).unwrap();
        assert_eq!(reference["exit_code"], 0);
        assert!(reference.get("stderr").is_none());
        assert_eq!(reference["stdout"]["bytes"], 20_000_009);
        let saved = std::fs::read(reference["stdout"]["file"].as_str().unwrap()).unwrap();
        assert_eq!(saved.len(), 20_000_009);
        assert!(saved.ends_with(b"xTAIL-972\n"));
        assert_eq!(std::fs::read_to_string(count).unwrap(), "run\n");
    }

    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn a_full_disk_is_reported_and_the_stream_is_still_drained() {
        let full = std::fs::OpenOptions::new()
            .write(true)
            .open("/dev/full")
            .unwrap();
        let data = vec![b'x'; 300_000];
        let failure = spool(Some(&data[..]), Writer::new(full))
            .await
            .unwrap()
            .unwrap();
        assert_eq!(failure.raw_os_error(), Some(28));
    }

    #[test]
    fn wait_seconds_is_bounded() {
        assert_eq!(progress_window("{}").unwrap().as_secs(), 15);
        let window = |seconds: u32| progress_window(&format!(r#"{{"wait_seconds":{seconds}}}"#));
        assert_eq!(window(120).unwrap().as_secs(), 120);
        assert!(window(0).is_err() && window(121).is_err());
    }

    /// Run environment-mutating tests in a child process so concurrent execution tests
    /// never inherit a workspace directory that another test removes.
    fn isolated_workspace_test(name: &str) -> bool {
        if std::env::var("RBNX_TEST_WORKSPACE_CASE").as_deref() == Ok(name) {
            return false;
        }
        let workspace = crate::output_view::tests::TempDir::new();
        let status = std::process::Command::new(std::env::current_exe().unwrap())
            .args([
                "--exact",
                &format!("dispatch::builtin::tests::{name}"),
                "--nocapture",
            ])
            .env("RBNX_TEST_WORKSPACE_CASE", name)
            .env("ROBONIX_WORKSPACE", &workspace.0)
            .env("TMPDIR", &workspace.0)
            .env("ROBONIX_EXECUTOR_COMMAND_TIMEOUT_SECS", "1")
            .status()
            .unwrap();
        assert!(status.success(), "isolated workspace test failed: {name}");
        true
    }

    #[tokio::test]
    async fn a_long_step_reports_progress_once_without_delaying_its_result() {
        let node = rtdl_events::node_event_context(
            &crate::pb::pilot::Plan {
                nodes: vec![Default::default()],
                ..Default::default()
            },
            0,
        );
        let dir = crate::output_view::tests::TempDir::new();
        let runtime = PlanRuntime::default();
        let step = async |tx: Events| {
            let output = StepOutput::printed(&dir.0, "loading").await;
            let work = tokio::time::sleep(Duration::from_millis(200));
            let window = Duration::from_millis(20);
            let step = report_after(window, work, &output, &runtime, &node, &tx);
            let done = tokio::time::timeout(Duration::from_secs(5), step).await;
            done.expect("an unread event delayed the result");
        };
        let (tx, mut rx) = tokio::sync::mpsc::channel(1);
        step(tx.clone()).await;
        let event = format!("{:?}", rx.try_recv().unwrap().unwrap());
        assert!(event.contains("still running") && event.contains("loading"));
        assert!(rx.try_recv().is_err());

        // An event that cannot be delivered does not delay the step.
        tx.try_send(Ok(RtdlEvent::default())).unwrap();
        step(tx.clone()).await;
        drop(rx);
        step(tx).await;
    }

    #[tokio::test]
    async fn python_keeps_a_session_across_plans_and_interrupts_steps() {
        if isolated_workspace_test("python_keeps_a_session_across_plans_and_interrupts_steps") {
            return;
        }
        let runtime = PlanRuntime::default();
        for (plan, session) in [("a", "first"), ("b", "first"), ("c", "other")] {
            let caller = Default::default();
            runtime.register_plan(plan, caller).await.unwrap();
            let plan = crate::pb::pilot::Plan {
                plan_id: plan.into(),
                session_id: session.into(),
                ..Default::default()
            };
            runtime.record_plan_ops(&plan).await;
        }
        let call = |plan: &'static str, args: serde_json::Value| {
            let runtime = &runtime;
            async move {
                let output = StepOutput::default();
                let (out, error) = python::run(&args.to_string(), runtime, plan, &output).await?;
                anyhow::Ok((serde_json::from_str::<serde_json::Value>(&out)?, error))
            }
        };
        let step = |plan, code: &str| {
            let reply = call(plan, serde_json::json!({ "code": code }));
            async { reply.await.unwrap() }
        };

        // Variables survive an exception and a later plan, in their session only.
        let (out, error) = step("a", "x=41; print('x'*100000); raise ValueError('bad')").await;
        assert_eq!(error, "ValueError: bad");
        let saved = std::fs::read(out["stdout"]["file"].as_str().unwrap()).unwrap();
        assert_eq!(saved.len(), 100_001);
        write_file(r#"{"path":"step.py","content":"x += 1; print(x)"}"#).unwrap();
        let script = serde_json::json!({"path": "step.py"});
        assert_eq!(call("b", script).await.unwrap().0["stdout"], "42\n");
        assert!(step("c", "print(x)").await.1.contains("NameError"));

        for args in [
            serde_json::json!({"path": "../step.py"}),
            serde_json::json!({"path": "step.py", "code": "pass"}),
            serde_json::json!({}),
        ] {
            assert!(call("b", args).await.is_err());
        }

        // Output of a background thread between two steps does not break the next one.
        let late = "import sys, threading, time
def late(out):
    time.sleep(0.2)
    out.write('late' * 12000)
threading.Thread(target=late, args=(sys.stdout,)).start()";
        assert_eq!(step("b", late).await.1, "");
        tokio::time::sleep(Duration::from_millis(400)).await;
        let (out, error) = step("b", "print(x)").await;
        assert_eq!(error, "");
        let saved = std::fs::read_to_string(out["stdout"]["file"].as_str().unwrap()).unwrap();
        assert_eq!(saved.replace("late", ""), "42\n");

        // A long error is cut, and undecodable text does not end the session.
        let (_, error) = step("b", "print('\\udcff'); raise ValueError('y' * 100000)").await;
        assert!(error.starts_with("ValueError: y") && error.len() == 4096);
        assert_eq!(step("b", "print(x)").await.0["stdout"], "42\n");

        // The traceback reaches the failing line of a deep call.
        let deep = "def f(n):\n  if n: f(n - 1)\n  else: 1 / 0\nf(30)";
        let (out, error) = step("b", deep).await;
        assert_eq!(error, "ZeroDivisionError: division by zero");
        let trace = out["stderr"].as_str().unwrap();
        assert!(trace.contains("line 3, in f"), "{trace}");

        // A timeout and a cancellation stop the step but keep the variables.
        let (_, error) = step("b", "import time; time.sleep(20)").await;
        assert!(error.contains("timed out"));
        let ((_, error), _) = tokio::join!(step("b", "time.sleep(20); x=0"), async {
            tokio::time::sleep(Duration::from_millis(150)).await;
            let caller = Default::default();
            runtime.cancel_plan_control(&caller, "b", 1).await.unwrap()
        });
        assert!(error.contains("canceled"));
        assert_eq!(step("a", "print(x)").await.0["stdout"], "42\n");

        // A crash loses the variables but not the output before it.
        let (out, error) = step("a", "import os; print('last words'); os._exit(1)").await;
        assert_eq!(out["stdout"], "last words\n");
        assert!(error.contains("Python session reset"), "{error}");
        assert!(step("a", "print(x)").await.1.contains("NameError"));

        let root = workspace_root();
        let fifo = std::process::Command::new("mkfifo")
            .arg(root.join("fifo"))
            .status();
        assert!(fifo.unwrap().success());
        let read = call("a", serde_json::json!({"path": "fifo"}));
        let read = tokio::time::timeout(Duration::from_secs(5), read).await;
        assert!(read.unwrap().is_err());
    }

    #[tokio::test]
    async fn commands_run_in_the_workspace_and_obey_the_timeout() {
        if isolated_workspace_test("commands_run_in_the_workspace_and_obey_the_timeout") {
            return;
        }
        write_file(r#"{"path":"step.sh","content":"echo 42"}"#).unwrap();
        let dir = workspace_root();
        let output = run("bash step.sh", &dir, 1024).await.unwrap();
        assert_eq!(output, "42\nexit code: 0");
        let error = run("sleep 5", &dir, 1024).await.unwrap_err();
        assert!(error.to_string().contains("timed out after 1s"));
    }

    /// Check workspace path handling with an isolated process environment.
    #[test]
    fn a_provider_without_a_manual_still_documents_its_capabilities() {
        // Most providers never hand-write a CAPABILITY.md, but every provider
        // registers its capabilities' descriptions. Answering only from the
        // manual left this builtin with nothing to return for those providers,
        // which is exactly when the planner asks.
        let provider = atlas_pb::CapabilityProvider {
            id: "memgraph".to_string(),
            capability_md: String::new(),
            capabilities: vec![atlas_pb::Capability {
                contract_id: "robonix/service/memory/hybrid_search".to_string(),
                description: "Search memory.\n\nRequest JSON: {...}".to_string(),
                ..Default::default()
            }],
            ..Default::default()
        };
        let doc = render_provider_doc(&provider);
        assert!(doc.contains("robonix/service/memory/hybrid_search"));
        assert!(doc.contains("Request JSON: {...}"));
    }

    #[test]
    fn provider_doc_gives_the_manual_directory_only_when_it_is_local() {
        let dir = std::env::temp_dir().join(format!("rbnx-doc-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("CAPABILITY.md");
        std::fs::write(&path, "# Tools").unwrap();
        let provider = atlas_pb::CapabilityProvider {
            capability_md: "# Tools".into(),
            capability_md_path: path.display().to_string(),
            ..Default::default()
        };
        let doc = render_provider_doc(&provider);
        assert!(
            doc.starts_with(&format!("Directory of this manual: {}\n", dir.display())),
            "{doc}"
        );
        assert!(doc.ends_with("\n\n# Tools\n"), "{doc}");
        std::fs::remove_dir_all(&dir).unwrap();
        assert_eq!(render_provider_doc(&provider), "# Tools\n");
    }

    #[test]
    fn a_provider_with_neither_manual_nor_descriptions_documents_nothing() {
        let provider = atlas_pb::CapabilityProvider {
            id: "bare".to_string(),
            ..Default::default()
        };
        assert!(render_provider_doc(&provider).is_empty());
    }

    #[test]
    fn path_traversal_dotdot_is_rejected() {
        if isolated_workspace_test("path_traversal_dotdot_is_rejected") {
            return;
        }
        // Set workspace to a temp dir so we have a known root
        let tmp = std::env::temp_dir().join("rbnx_test_ws");
        std::fs::create_dir_all(&tmp).unwrap();

        // ../../../etc/passwd must be rejected
        let result = safe_resolve_in(&tmp, "../../../etc/passwd");
        assert!(
            result.is_err(),
            "path traversal with ../../../etc/passwd should fail"
        );
        let err_msg = result.unwrap_err().to_string();
        assert!(
            err_msg.contains("path traversal denied") || err_msg.contains("does not exist"),
            "error should mention traversal or nonexistent path, got: {err_msg}"
        );
    }

    /// Check workspace path handling with an isolated process environment.
    #[test]
    fn path_traversal_absolute_outside_workspace_is_rejected() {
        if isolated_workspace_test("path_traversal_absolute_outside_workspace_is_rejected") {
            return;
        }
        let tmp = std::env::temp_dir().join("rbnx_test_ws2");
        std::fs::create_dir_all(&tmp).unwrap();

        // /etc/hostname is a real file outside workspace
        let result = safe_resolve_in(&tmp, "/etc/hostname");
        assert!(
            result.is_err(),
            "absolute path /etc/hostname outside workspace should fail"
        );
        let err_msg = result.unwrap_err().to_string();
        assert!(
            err_msg.contains("path traversal denied"),
            "error should mention traversal, got: {err_msg}"
        );
    }

    /// Check workspace path handling with an isolated process environment.
    #[test]
    fn path_resolve_within_workspace_is_allowed() {
        if isolated_workspace_test("path_resolve_within_workspace_is_allowed") {
            return;
        }
        let tmp = std::env::temp_dir().join("rbnx_test_ws3");
        std::fs::create_dir_all(&tmp).unwrap();
        // Create a test file inside workspace
        let test_file = tmp.join("allowed.txt");
        std::fs::write(&test_file, "hello").unwrap();

        let result = safe_resolve_in(&tmp, "allowed.txt");
        assert!(
            result.is_ok(),
            "path within workspace should be allowed: {:?}",
            result.err()
        );

        // Cleanup
        let _ = std::fs::remove_file(&test_file);
        let _ = std::fs::remove_dir(&tmp);
    }
}
