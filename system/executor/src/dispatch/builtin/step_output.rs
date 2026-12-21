// SPDX-License-Identifier: MulanPSL-2.0
//! Output of one Python or shell step. It goes to files under the output
//! directory, which progress queries and the final result both read.

use crate::output_view::{self, PREVIEW_CHARS};
use serde_json::{Map, Value, json};
use std::fs;
use std::io::{self, Read, Seek, SeekFrom};
use std::path::{Path, PathBuf};
use std::sync::{Arc, OnceLock};
use tokio::io::AsyncWriteExt;

const STREAMS: [&str; 2] = ["stdout", "stderr"];

/// The step's stdout and stderr files, created when it starts.
#[derive(Clone, Default)]
pub(crate) struct StepOutput {
    paths: Arc<OnceLock<[PathBuf; 2]>>,
}

/// Writes one stream to its file. The first failure, such as a full disk, stops
/// the writing but not the step.
pub(super) struct Writer {
    file: tokio::fs::File,
    failure: Option<io::Error>,
}

impl Writer {
    pub(super) fn new(file: fs::File) -> Self {
        let (file, failure) = (file.into(), None);
        Self { file, failure }
    }

    pub(super) async fn write(&mut self, bytes: &[u8]) {
        if self.failure.is_none() {
            self.failure = self.file.write_all(bytes).await.err();
        }
    }

    /// Wait for pending writes and return the first failure.
    pub(super) async fn finish(mut self) -> Option<io::Error> {
        let flushed = self.file.flush().await;
        self.failure.or(flushed.err())
    }
}

impl StepOutput {
    /// Create the files of a starting step.
    pub(super) fn open(&self, dir: &Path) -> io::Result<[Writer; 2]> {
        let (stdout_path, stdout) = output_view::create(dir)?;
        let (stderr_path, stderr) = output_view::create(dir)?;
        let _ = self.paths.set([stdout_path, stderr_path]);
        Ok([Writer::new(stdout), Writer::new(stderr)])
    }

    /// Each non-empty file of a running step with its size and last bytes.
    pub(crate) fn progress(&self) -> Value {
        let mut output = Map::new();
        for (name, path) in STREAMS.iter().zip(self.paths.get().into_iter().flatten()) {
            // A step that just finished may have deleted its files.
            if let Ok((bytes @ 1.., tail)) = tail(path) {
                let value = json!({"file": path, "bytes": bytes, "tail": tail});
                output.insert((*name).into(), value);
            }
        }
        output.into()
    }

    /// The finished step's whole output: both streams as text, deleting the
    /// files, when they fit `inline` together, and otherwise a reference to the
    /// files with a `note`. A storage failure is always reported, because the
    /// files are then incomplete.
    pub(super) fn finish(
        &self,
        failure: Option<io::Error>,
        inline: usize,
    ) -> io::Result<Map<String, Value>> {
        let paths = self.paths.get().into_iter().flatten();
        let mut sizes = Vec::new();
        for path in paths.clone() {
            sizes.push(fs::metadata(path)?.len());
        }
        let mut output = Map::new();
        let short = failure.is_none() && sizes.iter().sum::<u64>() <= inline as u64;
        if !short {
            output.insert("observed_unix".into(), output_view::now_unix().into());
            output.insert("note".into(), output_view::SEARCH_NOTE.into());
        }
        if let Some(error) = failure {
            robonix_scribe::warn!("[executor] step output is incomplete: {error}");
            output.insert("storage_error".into(), error.to_string().into());
            output.insert("note".into(), output_view::STORAGE_NOTE.into());
        }
        for ((name, path), size) in STREAMS.iter().zip(paths).zip(sizes) {
            if short {
                let text = String::from_utf8_lossy(&fs::read(path)?).into_owned();
                output.insert((*name).into(), text.into());
            } else if size > 0 {
                output.insert((*name).into(), output_view::describe(path)?);
            }
            if short || size == 0 {
                let _ = fs::remove_file(path);
            }
        }
        Ok(output)
    }
}

/// Size of a file and its last [`PREVIEW_CHARS`] bytes as text.
fn tail(path: &Path) -> io::Result<(u64, String)> {
    let mut file = fs::File::open(path)?;
    let size = file.metadata()?.len();
    file.seek(SeekFrom::Start(size.saturating_sub(PREVIEW_CHARS as u64)))?;
    let mut bytes = Vec::new();
    file.take(PREVIEW_CHARS as u64).read_to_end(&mut bytes)?;
    Ok((size, String::from_utf8_lossy(&bytes).into_owned()))
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::output_view::tests::TempDir;

    impl StepOutput {
        /// A step that has printed `text` to stdout.
        pub(crate) async fn printed(dir: &Path, text: &str) -> Self {
            let output = Self::default();
            let [mut stdout, _] = output.open(dir).unwrap();
            stdout.write(text.as_bytes()).await;
            assert!(stdout.finish().await.is_none());
            output
        }
    }

    #[tokio::test]
    async fn progress_shows_the_end_and_the_result_has_all_of_it() {
        let dir = TempDir::new();
        let output = StepOutput::default();
        assert_eq!(output.progress(), json!({}));
        let [mut stdout, stderr] = output.open(&dir.0).unwrap();
        let text = format!("{}\r10%\r20%", "x".repeat(5000));
        stdout.write(text.as_bytes()).await;
        assert!(stdout.finish().await.or(stderr.finish().await).is_none());

        let progress = output.progress();
        assert_eq!(progress, output.progress());
        assert!(progress.get("stderr").is_none());
        assert_eq!(progress["stdout"]["bytes"], 5008);
        assert_eq!(progress["stdout"]["tail"], text[5008 - PREVIEW_CHARS..]);

        let long = output.finish(None, 100).unwrap();
        let path = long["stdout"]["file"].as_str().unwrap();
        assert_eq!(fs::read_to_string(path).unwrap(), text);
    }

    #[tokio::test]
    async fn storage_failure_keeps_what_was_written_and_tells_the_model() {
        let dir = TempDir::new();
        let output = StepOutput::printed(&dir.0, "partial\n").await;
        let failure = io::Error::from_raw_os_error(28);
        let result = output.finish(Some(failure), 1024).unwrap();
        assert!(!result["storage_error"].as_str().unwrap().is_empty());
        assert_eq!(result["stdout"]["bytes"], 8);
        assert!(Path::new(result["stdout"]["file"].as_str().unwrap()).exists());
    }
}
