// SPDX-License-Identifier: MulanPSL-2.0
// Author: wheatfox <wheatfox17@icloud.com>
//
// Session transcripts: an append-only JSON-lines record of a session's
// conversation. History compaction drops old messages from what the model
// sees; the transcript keeps every one of them, and holds enough to rebuild the
// session's history and task state after Pilot restarts.

use crate::tasks::TaskTable;
use crate::vlm::Message;
use robonix_scribe::{ts_fmt, warn};
use serde_json::{Value, json};
use std::fs::{self, File, OpenOptions};
use std::io::{Read, Seek, SeekFrom, Write};
#[cfg(unix)]
use std::os::unix::fs::{DirBuilderExt, MetadataExt, OpenOptionsExt, PermissionsExt};
use std::path::{Path, PathBuf};

/// One session's transcript file, and how much of the session has already been
/// written to it.
///
/// The file is `<session dir>/<session_id>/transcript.jsonl`, one JSON record
/// per line, each with `ts` and `kind`. The session dir is
/// `$ROBONIX_SESSION_DIR` (`rbnx boot` sets `<deploy>/rbnx-boot/sessions`), or
/// `./sessions` when unset. Records:
///
/// - `session`: first line of the file, with `session_id` and `pilot_version`.
/// - `message`: one history message (`role`, `content`, ...). An image is
///   recorded by size only, as `image_bytes`.
/// - `task_state`: the session's task table after it changed (`task`).
/// - `compaction`: history was compacted; `history` is the full history that
///   replaced it, and the counts say what was evicted and pinned.
///
/// Replaying the file rebuilds the session: start from the last `compaction`'s
/// `history`, or from empty, and append each later `message`.
pub struct Transcript {
    path: PathBuf,
    session_id: String,
    /// History messages before this index are already in the file.
    written: usize,
    /// The task table last queued for the file.
    task: TaskTable,
    /// Records not yet on disk because a write failed; retried first.
    pending: Vec<Value>,
}

/// A session rebuilt from its transcript.
pub struct Restored {
    pub history: Vec<Message>,
    pub task: TaskTable,
}

impl Transcript {
    /// Bind the session to its first verified account before accepting input.
    pub fn authorize(session_id: &str, owner: Option<&str>) -> std::io::Result<bool> {
        authorize_at(&path_for(session_id), owner)
    }

    /// The transcript of a session whose current `history` and `task` are
    /// already on disk: a new, empty session, or one just restored from it.
    /// Keep one per session for as long as the session lives, so records a
    /// failed write left behind are retried by later turns.
    pub fn new(session_id: &str, history: &[Message], task: &TaskTable) -> Self {
        Self {
            path: path_for(session_id),
            session_id: session_id.to_string(),
            written: history.len(),
            task: task.clone(),
            pending: Vec::new(),
        }
    }

    /// Append every history message not yet in the file, then the task state
    /// if it changed. Clock failures return an error with records retained for retry.
    pub fn record(&mut self, history: &[Message], task: &TaskTable) -> std::io::Result<()> {
        // History only shrinks through compaction, which resets `written`;
        // clamp anyway so a shorter history never skips new messages.
        let start = self.written.min(history.len());
        self.pending
            .extend(history[start..].iter().map(message_record));
        self.written = history.len();
        if &self.task != task {
            self.pending
                .push(json!({ "kind": "task_state", "task": task }));
            self.task = task.clone();
        }
        self.flush()
    }

    /// Note a compaction. Call [`Transcript::record`] first so the evicted
    /// messages are already on disk; `history` is the compacted history.
    pub fn record_compaction(
        &mut self,
        history: &[Message],
        evicted: usize,
        pinned: usize,
        summarized: bool,
    ) -> std::io::Result<()> {
        let record = json!({
            "kind": "compaction",
            "evicted_messages": evicted,
            "pinned_messages": pinned,
            "summarized": summarized,
            "history": history.iter().map(message_fields).collect::<Vec<_>>(),
        });
        self.pending.push(record);
        self.written = history.len();
        self.flush()
    }

    /// Rebuild a session from its transcript, or `None` when it has none.
    ///
    /// A line that does not parse (such as a last line cut short by a crash)
    /// is skipped with a warning. Images are not restored.
    pub fn restore(session_id: &str) -> Option<Restored> {
        replay(&path_for(session_id))
    }

    /// Write the queued records, starting the file with its `session` line
    /// when it is empty.
    ///
    /// All records go out in one append. If it fails, the file is cut back to
    /// its previous length so no half-written line or duplicate is left, the
    /// failure is logged, and the records stay queued for the next call; a
    /// turn never stops for file I/O failures. Clock failures propagate without
    /// dropping pending records. A file that does not end in a newline (a crash
    /// mid-line) gets one first, so the fragment stays a line of its own that
    /// replay skips.
    fn flush(&mut self) -> std::io::Result<()> {
        if self.pending.is_empty() {
            return Ok(());
        }
        for record in &mut self.pending {
            if record.get("ts").is_none() {
                record["ts"] = Value::String(now()?);
            }
        }
        let header_time = now()?;
        let result = self.try_append(&header_time);
        match result {
            Ok(()) => self.pending.clear(),
            Err(error) => warn!(
                "[pilot/transcript] cannot write {} ({} records queued): {error}",
                self.path.display(),
                self.pending.len()
            ),
        }
        Ok(())
    }

    /// Append a complete batch and preserve the previous file length on write failure.
    fn try_append(&self, header_time: &str) -> std::io::Result<()> {
        private_session_dir(self.path.parent().expect("session directory"))?;
        let mut file = session_file(&self.path, true)?;
        let length = file.metadata()?.len();
        let mut text = String::new();
        if length == 0 {
            let header = json!({
                "ts": header_time,
                "kind": "session",
                "session_id": self.session_id,
                "pilot_version": env!("CARGO_PKG_VERSION"),
            });
            text.push_str(&header.to_string());
            text.push('\n');
        } else {
            let mut last = [0u8; 1];
            file.seek(SeekFrom::Start(length - 1))?;
            file.read_exact(&mut last)?;
            if last[0] != b'\n' {
                text.push('\n');
            }
        }
        for record in &self.pending {
            text.push_str(&record.to_string());
            text.push('\n');
        }
        file.write_all(text.as_bytes()).inspect_err(|_| {
            let _ = file.set_len(length);
        })
    }
}

/// Rebuild a session by replaying the transcript at `path`.
fn replay(path: &std::path::Path) -> Option<Restored> {
    let mut text = String::new();
    session_file(path, false)
        .ok()?
        .read_to_string(&mut text)
        .ok()?;
    let mut restored = Restored {
        history: Vec::new(),
        task: TaskTable::default(),
    };
    let mut skipped = 0usize;
    for line in text.lines().filter(|line| !line.trim().is_empty()) {
        let Ok(record) = serde_json::from_str::<Value>(line) else {
            skipped += 1;
            continue;
        };
        let applied = match record["kind"].as_str() {
            Some("session") => true,
            Some("message") => parse_message(&record)
                .map(|message| restored.history.push(message))
                .is_some(),
            // Null (no task yet) or a task table.
            Some("task_state") => match record["task"].clone() {
                Value::Null => {
                    restored.task = TaskTable::default();
                    true
                }
                task => TaskTable::from_record(task)
                    .map(|task| restored.task = task)
                    .is_some(),
            },
            Some("compaction") => record["history"]
                .as_array()
                .and_then(|messages| messages.iter().map(parse_message).collect())
                .map(|history| restored.history = history)
                .is_some(),
            _ => false,
        };
        if !applied {
            skipped += 1;
        }
    }
    if skipped > 0 {
        warn!(
            "[pilot/transcript] skipped {skipped} unreadable records in {}",
            path.display()
        );
    }
    Some(restored)
}

fn authorize_at(transcript: &std::path::Path, owner: Option<&str>) -> std::io::Result<bool> {
    let path = transcript.with_file_name("owner.json");
    let dir = path.parent().expect("session directory");
    private_session_dir(dir)?;
    let read_owner = || -> std::io::Result<bool> {
        let stored: Option<String> = serde_json::from_reader(session_file(&path, false)?)?;
        Ok(stored.as_deref() == owner)
    };
    match read_owner() {
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
        result => return result,
    }
    // Older transcripts carry no verified account. Only an anonymous session
    // can resume one, even when a signed-in caller supplies its exact id.
    let stored = if transcript.try_exists()? {
        None
    } else {
        owner
    };
    let mut record = tempfile::NamedTempFile::new_in(dir)?;
    serde_json::to_writer(&mut record, &stored)?;
    match record.persist_noclobber(&path) {
        Ok(_) => Ok(stored == owner),
        Err(error) if error.error.kind() == std::io::ErrorKind::AlreadyExists => read_owner(),
        Err(error) => Err(error.error),
    }
}

/// `<session dir>/<session_id>/transcript.jsonl`. Bytes of the session id
/// other than ASCII letters, digits, `-`, and `_` are percent-encoded, so
/// distinct session ids always get distinct directories.
fn path_for(session_id: &str) -> PathBuf {
    let mut dir_name = String::new();
    for byte in session_id.bytes() {
        if byte.is_ascii_alphanumeric() || matches!(byte, b'-' | b'_') {
            dir_name.push(byte as char);
        } else {
            dir_name.push_str(&format!("%{byte:02X}"));
        }
    }
    session_root().join(dir_name).join("transcript.jsonl")
}

fn session_root() -> PathBuf {
    std::env::var_os("ROBONIX_SESSION_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("sessions"))
}

/// Restrict transcripts left by previous releases, including idle sessions.
pub fn secure_existing_sessions() -> std::io::Result<()> {
    secure_sessions_in(&session_root())
}

fn secure_sessions_in(root: &Path) -> std::io::Result<()> {
    let entries = match fs::read_dir(root) {
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(()),
        result => result?,
    };
    for entry in entries {
        let entry = entry?;
        if !entry.file_type()?.is_dir() {
            continue;
        }
        let dir = entry.path();
        let mut secured = false;
        for name in ["transcript.jsonl", "owner.json"] {
            let path = dir.join(name);
            match fs::symlink_metadata(&path) {
                Err(error) if error.kind() == std::io::ErrorKind::NotFound => continue,
                result => result?,
            };
            if !secured {
                private_session_dir(&dir)?;
                secured = true;
            }
            session_file(&path, false)?;
        }
    }
    Ok(())
}

fn private_session_dir(dir: &Path) -> std::io::Result<()> {
    let mut builder = fs::DirBuilder::new();
    builder.recursive(true);
    #[cfg(unix)]
    builder.mode(0o700);
    builder.create(dir)?;
    #[cfg(unix)]
    {
        let directory = OpenOptions::new()
            .read(true)
            .custom_flags(libc::O_NOFOLLOW | libc::O_DIRECTORY)
            .open(dir)?;
        restrict_permissions(&directory, 0o700)?;
    }
    Ok(())
}

fn session_file(path: &Path, append: bool) -> std::io::Result<File> {
    let mut options = OpenOptions::new();
    options.read(true).create(append).append(append);
    #[cfg(unix)]
    options
        .mode(0o600)
        .custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK);
    let file = options.open(path)?;
    let metadata = file.metadata()?;
    if !metadata.is_file() {
        return Err(std::io::Error::other("expected a regular session file"));
    }
    #[cfg(unix)]
    {
        if metadata.nlink() != 1 {
            return Err(std::io::Error::other("expected an unshared session file"));
        }
        restrict_permissions(&file, 0o600)?;
    }
    Ok(file)
}

#[cfg(unix)]
fn restrict_permissions(file: &File, mode: u32) -> std::io::Result<()> {
    let metadata = file.metadata()?;
    // A different owner could restore broader access after chmod.
    if metadata.uid() != unsafe { libc::geteuid() } {
        return Err(std::io::Error::new(
            std::io::ErrorKind::PermissionDenied,
            "session path belongs to another system user",
        ));
    }
    if metadata.mode() & 0o7777 != mode {
        file.set_permissions(fs::Permissions::from_mode(mode))?;
    }
    Ok(())
}

/// A message's fields as stored in the transcript: the image, if any, becomes
/// its size in `image_bytes`.
fn message_fields(message: &Message) -> Value {
    let mut stored = message.clone();
    let image = stored.image_base64.take();
    let mut fields = serde_json::to_value(&stored).unwrap_or_else(|_| json!({}));
    if let (Some(image), Some(fields)) = (image, fields.as_object_mut()) {
        fields.insert("image_bytes".to_string(), json!(image.len()));
    }
    fields
}

/// Queue message fields; flush assigns timestamps before writing any records.
fn message_record(message: &Message) -> Value {
    let mut record = json!({ "kind": "message" });
    if let (Some(record), Value::Object(fields)) = (record.as_object_mut(), message_fields(message))
    {
        record.extend(fields);
    }
    record
}

/// A stored message back as a [`Message`]; bookkeeping fields are ignored.
fn parse_message(record: &Value) -> Option<Message> {
    serde_json::from_value(record.clone()).ok()
}

fn now() -> std::io::Result<String> {
    Ok(ts_fmt(robonix_chronos_clock::wall_timestamp_ns()?))
}

#[cfg(test)]
mod tests {
    #[cfg(target_os = "linux")]
    mod clock_faults {
        include!(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../chronos/clock/tests/support/mod.rs"
        ));
    }

    #[test]
    #[cfg(target_os = "linux")]
    /// Retain queued messages on clock errors and accept valid timestamps with poor quality.
    fn clock_errors_keep_transcript_records_for_retry() {
        clock_faults::run_case(
            "transcript::tests::clock_errors_keep_transcript_records_for_retry",
            || {
                for mode in [1, 2] {
                    clock_faults::mode(0);
                    let dir = tempfile::tempdir().unwrap();
                    let mut transcript = transcript_in(dir.path());
                    let history = vec![Message::user("preserve this message")];
                    clock_faults::mode(mode);
                    assert!(transcript.record(&history, &TaskTable::default()).is_err());
                    assert_eq!(transcript.pending.len(), 1);
                    assert!(!transcript.path.exists());
                    clock_faults::mode(0);
                    transcript.record(&history, &TaskTable::default()).unwrap();
                    assert!(transcript.pending.is_empty());
                    assert_eq!(
                        contents(&replay(&transcript.path).unwrap().history),
                        ["preserve this message"]
                    );
                    let text = std::fs::read_to_string(&transcript.path).unwrap();
                    assert_eq!(text.matches("preserve this message").count(), 1);
                }
                let dir = tempfile::tempdir().unwrap();
                let mut transcript = transcript_in(dir.path());
                clock_faults::mode(4);
                transcript
                    .record(&[Message::user("quality warning")], &TaskTable::default())
                    .unwrap();
                assert!(transcript.pending.is_empty());
                clock_faults::mode(0);
                assert_eq!(
                    contents(&replay(&transcript.path).unwrap().history),
                    ["quality warning"]
                );
            },
        );
    }

    use super::*;

    fn transcript_in(dir: &std::path::Path) -> Transcript {
        Transcript {
            path: dir.join("transcript.jsonl"),
            session_id: "s".to_string(),
            written: 0,
            task: TaskTable::default(),
            pending: Vec::new(),
        }
    }

    fn contents(history: &[Message]) -> Vec<String> {
        history
            .iter()
            .map(|m| m.content.clone().unwrap_or_default())
            .collect()
    }

    #[test]
    fn session_owner_survives_restart_and_concurrent_open() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("transcript.jsonl");
        let barrier = std::sync::Barrier::new(2);
        let open = |owner: &str| {
            barrier.wait();
            authorize_at(&path, Some(owner)).unwrap()
        };
        let (a, b) = std::thread::scope(|scope| {
            let first = scope.spawn(|| open("a"));
            let second = open("b");
            (first.join().unwrap(), second)
        });
        assert_ne!(a, b);
        assert_eq!(authorize_at(&path, Some("a")).unwrap(), a);
        assert!(!authorize_at(&path, None).unwrap());
    }

    #[cfg(unix)]
    #[test]
    fn new_and_existing_transcripts_are_private() {
        let root = tempfile::tempdir().unwrap();
        let dir = root.path().join("alice");
        let unrelated = root.path().join("unrelated");
        fs::create_dir(&unrelated).unwrap();
        fs::set_permissions(&unrelated, fs::Permissions::from_mode(0o755)).unwrap();
        let mut transcript = transcript_in(&dir);
        let owner = dir.join("owner.json");
        let mode = |path: &Path| fs::metadata(path).unwrap().mode() & 0o777;
        assert!(authorize_at(&transcript.path, Some("alice")).unwrap());
        transcript
            .record(&[Message::user("hello")], &TaskTable::default())
            .unwrap();
        assert_eq!(
            (mode(&dir), mode(&owner), mode(&transcript.path)),
            (0o700, 0o600, 0o600)
        );
        for (path, mode) in [(&dir, 0o755), (&owner, 0o644), (&transcript.path, 0o644)] {
            fs::set_permissions(path, fs::Permissions::from_mode(mode)).unwrap();
        }
        secure_sessions_in(root.path()).unwrap();
        assert_eq!(
            (mode(&dir), mode(&owner), mode(&transcript.path)),
            (0o700, 0o600, 0o600)
        );
        assert_eq!(mode(&unrelated), 0o755);
        assert!(authorize_at(&transcript.path, Some("alice")).unwrap());
        assert_eq!(
            contents(&replay(&transcript.path).unwrap().history),
            ["hello"]
        );
    }

    #[cfg(unix)]
    #[test]
    fn session_files_cannot_link_to_another_file() {
        let root = tempfile::tempdir().unwrap();
        let dir = root.path().join("session");
        fs::create_dir(&dir).unwrap();
        let external = root.path().join("external");
        fs::write(&external, "private").unwrap();
        fs::set_permissions(&external, fs::Permissions::from_mode(0o644)).unwrap();
        let path = dir.join("transcript.jsonl");
        std::os::unix::fs::symlink(&external, &path).unwrap();
        assert!(secure_sessions_in(root.path()).is_err());
        fs::remove_file(&path).unwrap();
        fs::hard_link(&external, &path).unwrap();
        assert!(session_file(&path, true).is_err());
        assert_eq!(fs::metadata(external).unwrap().mode() & 0o777, 0o644);
    }

    #[test]
    fn legacy_session_stays_anonymous() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("transcript.jsonl");
        std::fs::write(&path, "{}\n").unwrap();
        assert!(!authorize_at(&path, Some("user")).unwrap());
        assert!(authorize_at(&path, None).unwrap());
    }

    #[test]
    fn replaying_the_file_rebuilds_history_and_task_across_a_compaction() {
        let dir = tempfile::tempdir().unwrap();
        let mut transcript = transcript_in(dir.path());
        let mut task = TaskTable::default();
        task.receive("fetch the cup");

        let mut history = vec![Message::user("task"), Message::assistant("step 1")];
        transcript.record(&history, &task).unwrap();
        history.push(Message::user_with_image("look", "aGVsbG8=".to_string()));
        transcript.record(&history, &task).unwrap();
        transcript.record(&history, &task).unwrap();

        // Compaction replaces all but the last message with a summary.
        history = vec![Message::user("summary"), Message::user("look")];
        transcript.record_compaction(&history, 2, 0, true).unwrap();
        history.push(Message::assistant("step 2"));
        transcript.record(&history, &task).unwrap();

        let text = std::fs::read_to_string(&transcript.path).unwrap();
        let kinds: Vec<String> = text
            .lines()
            .map(|l| serde_json::from_str::<Value>(l).unwrap()["kind"].to_string())
            .collect();
        assert_eq!(
            kinds,
            [
                "\"session\"",
                "\"message\"",
                "\"message\"",
                "\"task_state\"",
                "\"message\"",
                "\"compaction\"",
                "\"message\""
            ]
        );
        // Every message ever sent is kept, the image only by size.
        assert!(text.contains("\"step 1\"") && text.contains("\"image_bytes\":8"));
        assert!(!text.contains("aGVsbG8="));

        std::fs::write(dir.path().join("s.jsonl"), text + "{\"kind\":\"mess").unwrap();
        let restored = replay(&transcript.path).unwrap();
        assert_eq!(contents(&restored.history), ["summary", "look", "step 2"]);
        assert_eq!(restored.task, task);
    }

    #[test]
    fn distinct_session_ids_get_distinct_files() {
        let names: Vec<PathBuf> = ["caf\u{e9}", "caf\u{e8}", "a/b", "a_b", "a%2Fb"]
            .iter()
            .map(|id| path_for(id))
            .collect();
        let unique: std::collections::HashSet<_> = names.iter().collect();
        assert_eq!(unique.len(), names.len());
        assert!(names.iter().all(|p| p.ends_with("transcript.jsonl")));
    }

    #[test]
    fn a_failed_write_is_retried_once_and_a_cut_line_stays_separate() {
        let dir = tempfile::tempdir().unwrap();
        // A file where the directory should be makes every write fail.
        let blocked = dir.path().join("blocked");
        std::fs::write(&blocked, "").unwrap();
        let mut transcript = Transcript {
            path: blocked.join("s.jsonl"),
            session_id: "s".to_string(),
            written: 0,
            task: TaskTable::default(),
            pending: Vec::new(),
        };
        let mut history = vec![Message::user("one")];
        transcript.record(&history, &TaskTable::default()).unwrap();
        history = vec![Message::user("summary")];
        transcript.record_compaction(&history, 1, 0, false).unwrap();
        assert_eq!(transcript.pending.len(), 2);

        // The disk recovers; an earlier crash left half a line behind.
        std::fs::remove_file(&blocked).unwrap();
        std::fs::create_dir(&blocked).unwrap();
        std::fs::write(&transcript.path, "{\"kind\":\"session\"}\n{\"kind\":\"mess").unwrap();
        history.push(Message::assistant("two"));
        transcript.record(&history, &TaskTable::default()).unwrap();
        assert!(transcript.pending.is_empty());

        let restored = replay(&transcript.path).unwrap();
        assert_eq!(contents(&restored.history), ["summary", "two"]);
        let text = std::fs::read_to_string(&transcript.path).unwrap();
        assert_eq!(text.matches("\"one\"").count(), 1);
    }
}
