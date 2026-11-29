// SPDX-License-Identifier: MulanPSL-2.0

use anyhow::{Context, Result, ensure};
use tokio::io::{AsyncBufRead, AsyncBufReadExt, AsyncReadExt};

const IPC_LINE_LIMIT: usize = 4096;

/// Bound helper lines while reading, including unterminated output; preserve UTF-8 framing.
pub(super) async fn read_ipc_line(
    reader: &mut (impl AsyncBufRead + Unpin),
) -> Result<Option<String>> {
    let mut line = Vec::with_capacity(IPC_LINE_LIMIT + 2);
    let count = (&mut *reader)
        .take((IPC_LINE_LIMIT + 2) as u64)
        .read_until(b'\n', &mut line)
        .await?;
    if count == 0 {
        return Ok(None);
    }
    if line.last() == Some(&b'\n') {
        line.pop();
        if line.last() == Some(&b'\r') {
            line.pop();
        }
    }
    ensure!(
        line.len() <= IPC_LINE_LIMIT,
        "collector output exceeded IPC size limit"
    );
    Ok(Some(
        String::from_utf8(line).context("collector output is not UTF-8")?,
    ))
}
