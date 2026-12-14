// SPDX-License-Identifier: MulanPSL-2.0
// Author: wheatfox <wheatfox17@icloud.com>
//
// dispatch/builtin.rs — built-in tool implementations

mod progress;
pub(crate) mod python;
use crate::pb::executor::RtdlEvent;
use crate::pb::pilot::rtdl_node_state::RtdlNodeStateEnum;
use crate::rtdl_events::{self, NodeEventContext};
pub(crate) use progress::Progress;
use tokio::sync::mpsc::Sender;
use tonic::Status;

use crate::pb::pilot::CapabilityCallResult;
use crate::plan_runtime::PlanRuntime;
use base64::prelude::{BASE64_STANDARD, Engine};
use robonix_atlas::client::AtlasClient;
use robonix_atlas::pb as atlas_pb;
use serde::Deserialize;
use std::io::Read;
use std::path::{Path, PathBuf};
use std::sync::LazyLock;
use std::time::Duration;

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

pub async fn execute(
    call: &CapabilityCall,
    runtime: &PlanRuntime,
    atlas: &mut AtlasClient,
    plan_id: &str,
    events: Option<(&NodeEventContext, &Sender<Result<RtdlEvent, Status>>)>,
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

    let progress = Progress::default();
    let work = run(op, &call.args_json, runtime, plan_id, &progress);
    tokio::pin!(work);
    let result = if let Some((node, tx)) = events
        && matches!(op, "run_python" | "run_command")
    {
        let window = match progress::window(&call.args_json) {
            Ok(window) => window,
            Err(error) => return super::error_result(call, error.to_string()),
        };
        // A yield is a RUNNING event. Dependent nodes still wait for the terminal result.
        tokio::select! {
            biased;
            result = &mut work => result,
            Ok(permit) = async {
                tokio::time::sleep(window).await;
                tx.reserve().await
            } => {
                let detail = format!("still running: {}", progress.take());
                let event = rtdl_events::node_state(node, RtdlNodeStateEnum::Running as u32, detail, None);
                permit.send(Ok(event));
                runtime.set_progress(plan_id, &node.op_id, Some(progress.clone())).await;
                let result = work.await;
                runtime.set_progress(plan_id, &node.op_id, None).await;
                result
            }
        }
    } else {
        work.await
    };
    match result {
        Ok((output, error)) => CapabilityCallResult {
            call_id: call.call_id.clone(),
            provider_id: call.provider_id.clone(),
            contract_id: call.contract_id.clone(),
            success: error.is_empty(),
            output,
            error,
        },
        Err(e) => super::error_result(call, e.to_string()),
    }
}

async fn run(
    op: &str,
    args_json: &str,
    runtime: &PlanRuntime,
    plan_id: &str,
    progress: &Progress,
) -> anyhow::Result<(String, String)> {
    let output = match op {
        "run_python" => return python::run(args_json, runtime, plan_id, progress).await,
        "read_file" => {
            let args: ReadArgs = serde_json::from_str(args_json)?;
            tokio::task::spawn_blocking(move || read_file(&args.path)).await?
        }
        "write_file" => write_file(args_json),
        "patch_file" => patch_file(args_json),
        "list_dir" => list_dir(args_json),
        "run_command" => {
            let dir = crate::output_view::output_dir().map_err(|error| {
                anyhow::anyhow!("command not started: the temporary directory is unusable: {error}")
            })?;
            run_command_in(
                args_json,
                runtime,
                plan_id,
                &dir,
                crate::output_view::inline_bytes(),
                progress,
            )
            .await
        }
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
        description: "Read text or attach a PNG, JPEG or WebP image from the workspace",
        input_schema_json: r#"{"type":"object","properties":{"path":{"type":"string","description":"Absolute or relative file path"}},"required":["path"]}"#,
    },
    BuiltinSpec {
        op: "write_file",
        description: "Create a file or overwrite all of it. Use patch_file to change part of an existing file.",
        input_schema_json: r#"{"type":"object","properties":{"path":{"type":"string"},"content":{"type":"string"}},"required":["path","content"]}"#,
    },
    BuiltinSpec {
        op: "patch_file",
        description: "Replace exact text in a file. Fails without writing if `old` is missing, or matches more than once and replace_all is false. Read the file first. A successful patch needs no reread.",
        input_schema_json: r#"{"type":"object","properties":{"path":{"type":"string"},"old":{"type":"string","description":"Exact text including indentation, with enough surrounding lines to be unique"},"new":{"type":"string"},"replace_all":{"type":"boolean","default":false,"description":"Replace every match"}},"required":["path","old","new"]}"#,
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
        description: "Read new stdout and stderr for still-running Python steps and shell commands in your session, with each op’s current state. Use the plan_id from the progress event. Completion arrives automatically. Only active plans can be read.",
        input_schema_json: r#"{"type":"object","properties":{"plan_id":{"type":"string","description":"RTDL Plan.plan_id to inspect"}},"required":["plan_id"]}"#,
    },
    BuiltinSpec {
        op: "read_capability_doc",
        description: "Read a capability provider's full CAPABILITY.md manual by provider_id. Call this to learn how to use a provider before invoking it. Only providers listed as having a doc carry one; never guess or read a file path for docs.",
        input_schema_json: r#"{"type":"object","properties":{"provider_id":{"type":"string","description":"The provider_id whose CAPABILITY.md to read"}},"required":["provider_id"]}"#,
    },
];

/// JSON arguments selecting whose registered capability documentation to read.
#[derive(Deserialize)]
struct DocArgs {
    /// Provider ID used to look up the registered CAPABILITY.md content in Atlas.
    provider_id: String,
}

/// Apply the `read_capability_doc` builtin: fetch a provider's registered
/// CAPABILITY.md *content* from atlas and return it as markdown text.
///
/// Unlike `read_file`, this never touches the filesystem — atlas serves the
/// content the provider sent at registration, so it works regardless of the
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

/// JSON arguments for reading a workspace file.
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
    /// Exact text to replace.
    old: String,
    /// Replacement text.
    new: String,
    /// Replace every match instead of requiring a unique one.
    #[serde(default)]
    replace_all: bool,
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

// Leave room for base64 expansion and event metadata under the 4 MiB gRPC limit.
const MAX_IMAGE_BYTES: u64 = 2 * 1024 * 1024;

fn read_file(path: &str) -> anyhow::Result<String> {
    let path = safe_resolve(path)?;
    let mut file = std::fs::File::open(&path)?;
    let mut bytes = Vec::new();
    file.by_ref().take(12).read_to_end(&mut bytes)?;
    let image = bytes.starts_with(b"\x89PNG\r\n\x1a\n")
        || bytes.starts_with(b"\xff\xd8\xff")
        || (bytes.starts_with(b"RIFF") && bytes.get(8..12) == Some(b"WEBP"));
    let limit = if image {
        MAX_IMAGE_BYTES
    } else {
        crate::output_view::inline_bytes() as u64
    };
    let remaining = limit.saturating_add(1).saturating_sub(bytes.len() as u64);
    file.take(remaining).read_to_end(&mut bytes)?;
    if image {
        anyhow::ensure!(
            bytes.len() as u64 <= limit,
            "Image exceeds {MAX_IMAGE_BYTES} bytes. Save a smaller image and read it again."
        );
        return Ok(serde_json::json!({"image_base64": BASE64_STANDARD.encode(bytes)}).to_string());
    }
    if bytes.len() as u64 > limit {
        let mut reference = crate::output_view::describe(&path)?;
        reference["note"] = "Too long to inline. Search this file with run_command (rg -n, or \
            grep -n -F), then read the matching lines with sed -n."
            .into();
        return Ok(reference.to_string());
    }
    Ok(String::from_utf8(bytes)?)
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
    let a: PatchArgs = serde_json::from_str(args)?;
    let path = safe_resolve(&a.path)?;
    let content = std::fs::read_to_string(&path)?;
    anyhow::ensure!(!a.old.is_empty(), "`old` is empty");
    let matches = content.matches(&a.old).count();
    anyhow::ensure!(
        matches > 0,
        "`old` not found. Read the file again and copy the exact text."
    );
    anyhow::ensure!(
        matches == 1 || a.replace_all,
        "`old` matches {matches} places. Add surrounding lines to make it unique or set replace_all."
    );
    std::fs::write(&path, content.replace(&a.old, &a.new))?;
    Ok(format!("patched {} ({matches} replaced)", path.display()))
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

async fn run_command_in(
    args: &str,
    runtime: &PlanRuntime,
    plan_id: &str,
    dir: &Path,
    inline: usize,
    progress: &Progress,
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

    let (stdout_path, stdout_file) = crate::output_view::create(dir)?;
    let (stderr_path, stderr_file) = crate::output_view::create(dir)?;
    let paths = [stdout_path.as_path(), stderr_path.as_path()];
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
    let interpreter = python::interpreter().map(PathBuf::from);
    if let Some(bin) = interpreter
        .as_deref()
        .filter(|path| path.is_absolute())
        .and_then(Path::parent)
    {
        let path = std::env::var_os("PATH").unwrap_or_default();
        let dirs = std::iter::once(bin.to_path_buf()).chain(std::env::split_paths(&path));
        command.env("PATH", std::env::join_paths(dirs)?);
        if let Some(venv) = bin.parent()
            && venv.join("pyvenv.cfg").is_file()
        {
            command.env("VIRTUAL_ENV", venv);
        }
    }
    let mut child = match command.spawn() {
        Ok(child) => child,
        Err(error) => {
            paths
                .iter()
                .for_each(|path| drop(std::fs::remove_file(path)));
            anyhow::bail!("failed to execute command: {error}");
        }
    };
    let pgid = child
        .id()
        .ok_or_else(|| anyhow::anyhow!("spawned command has no pid"))?;
    let (stdout, stderr) = (child.stdout.take(), child.stderr.take());
    let output = async move {
        let (stdout, stderr, status) = tokio::join!(
            spool(stdout, stdout_file, progress, false),
            spool(stderr, stderr_file, progress, true),
            child.wait()
        );
        std::io::Result::Ok((stdout?.or(stderr?), status?))
    };
    tokio::pin!(output);

    let reason = tokio::select! {
        result = &mut output => {
            let (failure, status) =
                result.map_err(|e| anyhow::anyhow!("failed to execute command: {e}"))?;
            return Ok(command_result(&paths, status.code(), failure, inline, progress)?);
        }
        _ = runtime.wait_for_cancel(plan_id) => "command canceled".to_owned(),
        _ = tokio::time::sleep(*COMMAND_TIMEOUT) => format!("command timed out after {}s", COMMAND_TIMEOUT.as_secs()),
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
    let failure = finished.ok().and_then(|(failure, _)| failure);
    anyhow::bail!(
        "{reason}; output written before it stopped:\n{}",
        command_result(&paths, None, failure, inline, progress)?
    )
}

/// Keep draining after a storage failure so a full disk cannot block the child.
async fn spool(
    stream: Option<impl tokio::io::AsyncRead + Unpin>,
    file: std::fs::File,
    progress: &Progress,
    stderr: bool,
) -> std::io::Result<Option<std::io::Error>> {
    use tokio::io::{AsyncReadExt, AsyncWriteExt};
    let mut file = tokio::fs::File::from_std(file);
    let mut failure = None;
    if let Some(mut stream) = stream {
        let mut buffer = vec![0; 64 * 1024];
        loop {
            let count = stream.read(&mut buffer).await?;
            if count == 0 {
                break;
            }
            progress.write(stderr, &buffer[..count]);
            if failure.is_none() {
                failure = file.write_all(&buffer[..count]).await.err();
            }
        }
    }
    Ok(failure.or(file.flush().await.err()))
}

/// Keep the files if any output would be lost from the bounded previews.
fn command_result(
    paths: &[&Path; 2],
    code: Option<i32>,
    failure: Option<std::io::Error>,
    inline: usize,
    progress: &Progress,
) -> std::io::Result<String> {
    let sizes = paths.map(|path| std::fs::metadata(path).map_or(0, |metadata| metadata.len()));
    let [stdout, stderr] = progress.drain();
    if failure.is_none()
        && sizes.iter().sum::<u64>() <= inline as u64
        && sizes.iter().all(|&size| size <= progress::LIMIT as u64)
    {
        let text = format_command_output(stdout, &stderr, code);
        paths
            .iter()
            .for_each(|path| drop(std::fs::remove_file(path)));
        return Ok(text);
    }
    let mut reference = serde_json::json!({
        "observed_unix": crate::output_view::now_unix(),
        "exit_code": code,
        "note": crate::output_view::SEARCH_NOTE,
    });
    if let Some(error) = failure {
        robonix_scribe::warn!("[executor] command output is incomplete: {error}");
        reference["storage_error"] = error.to_string().into();
        reference["note"] = crate::output_view::STORAGE_NOTE.into();
    }
    for (name, path, size, tail) in [
        ("stdout", paths[0], sizes[0], stdout),
        ("stderr", paths[1], sizes[1], stderr),
    ] {
        if size == 0 {
            let _ = std::fs::remove_file(path);
        } else {
            reference[name] = crate::output_view::describe(path)?;
            reference[name]["preview"] = tail.into();
        }
    }
    Ok(reference.to_string())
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
fn format_command_output(mut result: String, stderr: &str, code: Option<i32>) -> String {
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
        run_command_in(
            &args,
            &PlanRuntime::default(),
            "test",
            dir,
            inline,
            &Progress::default(),
        )
        .await
    }

    async fn yielding_command(tx: &Sender<Result<RtdlEvent, Status>>) -> String {
        use robonix_atlas::service::{AtlasRegistry, serve_atlas};
        let addr = std::net::TcpListener::bind("127.0.0.1:0")
            .unwrap()
            .local_addr()
            .unwrap();
        let server = tokio::spawn(serve_atlas(AtlasRegistry::default().into(), addr));
        let mut atlas =
            AtlasClient::connect_with_retry(addr.to_string(), 50, Duration::from_millis(10))
                .await
                .unwrap();
        let call = CapabilityCall {
            contract_id: "robonix/system/executor/builtin/run_command".into(),
            args_json: r#"{"command":"echo only; sleep 1.5","wait_seconds":1}"#.into(),
            ..Default::default()
        };
        let node = rtdl_events::node_event_context(
            &crate::pb::pilot::Plan {
                nodes: vec![Default::default()],
                ..Default::default()
            },
            0,
        );
        let result = execute(
            &call,
            &PlanRuntime::default(),
            &mut atlas,
            "",
            Some((&node, tx)),
        )
        .await;
        server.abort();
        assert!(result.success, "{}", result.error);
        result.output
    }

    #[tokio::test]
    async fn completion_overtakes_a_full_event_queue() {
        let (tx, _rx) = tokio::sync::mpsc::channel(1);
        tx.try_send(Ok(RtdlEvent::default())).unwrap();
        let output = tokio::time::timeout(Duration::from_secs(5), yielding_command(&tx))
            .await
            .expect("completion blocked on the unread event");
        assert_eq!(output, "only\nexit code: 0");
    }

    #[tokio::test]
    async fn disconnected_yield_keeps_output_for_completion() {
        let (tx, rx) = tokio::sync::mpsc::channel(1);
        drop(rx);
        assert_eq!(yielding_command(&tx).await, "only\nexit code: 0");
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
        let failure = spool(Some(&data[..]), full, &Progress::default(), false)
            .await
            .unwrap()
            .unwrap();
        assert_eq!(failure.raw_os_error(), Some(28));
    }

    #[test]
    fn storage_failure_keeps_what_was_written_and_tells_the_model() {
        let dir = crate::output_view::tests::TempDir::new();
        let (stdout, stderr) = (dir.0.join("out"), dir.0.join("err"));
        std::fs::write(&stdout, "partial\n").unwrap();
        std::fs::write(&stderr, "").unwrap();
        let text = command_result(
            &[stdout.as_path(), stderr.as_path()],
            Some(0),
            Some(std::io::Error::from_raw_os_error(28)),
            1024,
            &Progress::default(),
        )
        .unwrap();
        let reference: serde_json::Value = serde_json::from_str(&text).unwrap();
        assert!(!reference["storage_error"].as_str().unwrap().is_empty());
        assert_eq!(reference["stdout"]["bytes"], 8);
        assert!(stdout.exists());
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
            .env("ROBONIX_EXECUTOR_PYTHON", "python3")
            .env("ROBONIX_OUTPUT_INLINE_BYTES", "1024")
            .env("ROBONIX_EXECUTOR_COMMAND_TIMEOUT_SECS", "1")
            .status()
            .unwrap();
        assert!(status.success(), "isolated workspace test failed: {name}");
        true
    }

    #[tokio::test]
    async fn python_keeps_a_session_across_plans_and_interrupts_steps() {
        if isolated_workspace_test("python_keeps_a_session_across_plans_and_interrupts_steps") {
            return;
        }
        let runtime = PlanRuntime::default();
        for (plan, session) in [("a", "first"), ("b", "first"), ("c", "other")] {
            runtime
                .register_plan(plan, Default::default())
                .await
                .unwrap();
            runtime
                .record_plan_ops(&crate::pb::pilot::Plan {
                    plan_id: plan.into(),
                    session_id: session.into(),
                    ..Default::default()
                })
                .await;
        }
        let step = |code: &'static str, plan: &'static str| {
            let runtime = &runtime;
            async move {
                let args = serde_json::json!({"code":code}).to_string();
                let (out, error) = python::run(&args, runtime, plan, &Progress::default())
                    .await
                    .unwrap();
                (
                    serde_json::from_str::<serde_json::Value>(&out).unwrap(),
                    error,
                )
            }
        };
        let (out, error) = step("x=41; print('x'*100000); raise ValueError('failed')", "a").await;
        assert!(error.contains("ValueError: failed"));
        assert!(out["stdout"].as_str().unwrap().starts_with("[truncated]"));
        write_file(r#"{"path":"step.py","content":"x += 1; print(x)"}"#).unwrap();
        let (out, error) =
            python::run(r#"{"path":"step.py"}"#, &runtime, "b", &Progress::default())
                .await
                .unwrap();
        assert!(error.is_empty());
        assert_eq!(
            serde_json::from_str::<serde_json::Value>(&out).unwrap()["stdout"],
            "42\n"
        );
        assert!(step("print(x)", "c").await.1.contains("NameError"));
        assert!(
            python::run(
                r#"{"path":"../step.py"}"#,
                &runtime,
                "b",
                &Progress::default()
            )
            .await
            .is_err()
        );
        assert!(
            python::run(
                r#"{"path":"step.py","code":"pass"}"#,
                &runtime,
                "b",
                &Progress::default()
            )
            .await
            .is_err()
        );
        assert!(
            step("import time; time.sleep(20)", "b")
                .await
                .1
                .contains("timed out")
        );
        let (result, _) = tokio::join!(step("time.sleep(20); x=0", "b"), async {
            tokio::time::sleep(Duration::from_millis(150)).await;
            runtime
                .cancel_plan_control(&Default::default(), "b", 1)
                .await
                .unwrap()
        });
        assert!(result.1.contains("canceled"));
        assert_eq!(step("print(x)", "a").await.0["stdout"], "42\n");
    }

    #[tokio::test]
    async fn commands_run_workspace_scripts_and_obey_timeout() {
        if isolated_workspace_test("commands_run_workspace_scripts_and_obey_timeout") {
            return;
        }
        write_file(r#"{"path":"step.sh","content":"echo 42"}"#).unwrap();
        let dir = workspace_root();
        let output = run("bash step.sh", &dir, 1024).await.unwrap();
        assert_eq!(output, "42\nexit code: 0");
        let error = run("sleep 5", &dir, 1024).await.unwrap_err();
        assert!(error.to_string().contains("timed out after 1s"));
    }

    #[tokio::test]
    async fn read_file_identifies_images_before_applying_the_text_limit() {
        if isolated_workspace_test("read_file_identifies_images_before_applying_the_text_limit") {
            return;
        }
        let path = workspace_root().join("file.txt");
        for header in [
            b"\x89PNG\r\n\x1a\n".as_slice(),
            b"\xff\xd8\xff",
            b"RIFF1234WEBP",
        ] {
            let mut bytes = header.to_vec();
            bytes.resize(2048, 0);
            std::fs::write(&path, &bytes).unwrap();
            let result = CapabilityCallResult {
                output: read_file("file.txt").unwrap(),
                success: true,
                ..Default::default()
            };
            let view = crate::output_view::prepare(&result).await;
            let output: serde_json::Value = serde_json::from_str(&view.output).unwrap();
            assert_eq!(output["image_base64"], BASE64_STANDARD.encode(bytes));
        }
        let file = std::fs::File::options().write(true).open(path).unwrap();
        file.set_len(MAX_IMAGE_BYTES).unwrap();
        assert!(read_file("file.txt").is_ok());
        file.set_len(MAX_IMAGE_BYTES + 1).unwrap();
        let error = read_file("file.txt").unwrap_err();
        assert!(error.to_string().contains("Save a smaller image"));
    }

    #[test]
    fn patch_file_needs_a_unique_match_unless_told_otherwise() {
        if isolated_workspace_test("patch_file_needs_a_unique_match_unless_told_otherwise") {
            return;
        }
        let file = workspace_root().join("x.py");
        let patch = |old: &str, new: &str, replace_all: bool| {
            let args = serde_json::json!({
                "path": "x.py", "old": old, "new": new, "replace_all": replace_all
            });
            patch_file(&args.to_string())
        };
        let text = "a = 1\nb = 1\n";
        std::fs::write(&file, text).unwrap();
        for old in ["1", "missing", ""] {
            assert!(patch(old, "2", false).is_err());
            assert_eq!(std::fs::read_to_string(&file).unwrap(), text);
        }
        patch("a = 1", "a = 3", false).unwrap();
        patch(" = ", "=", true).unwrap();
        assert_eq!(std::fs::read_to_string(&file).unwrap(), "a=3\nb=1\n");
    }

    #[test]
    fn read_file_keeps_text_and_large_file_references() {
        if isolated_workspace_test("read_file_keeps_text_and_large_file_references") {
            return;
        }
        let path = workspace_root().canonicalize().unwrap().join("text.png");
        let text = "01234567890é\n";
        std::fs::write(&path, text).unwrap();
        assert_eq!(read_file("text.png").unwrap(), text);
        std::fs::write(&path, "a".repeat(1023) + "é").unwrap();
        let reference: serde_json::Value =
            serde_json::from_str(&read_file("text.png").unwrap()).unwrap();
        assert_eq!(reference["file"], serde_json::json!(path));
        assert_eq!(reference["bytes"], 1025);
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
