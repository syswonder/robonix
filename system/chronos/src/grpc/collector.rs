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

#[cfg(test)]
mod tests {
    use super::*;
    use tokio::io::AsyncWriteExt;

    #[tokio::test]
    async fn reads_maximum_payload_and_preserves_the_next_frame() {
        let payload = "x".repeat(IPC_LINE_LIMIT);
        let input = format!("{payload}\r\nlast");
        let mut input = input.as_bytes();
        assert_eq!(read_ipc_line(&mut input).await.unwrap(), Some(payload));
        assert_eq!(
            read_ipc_line(&mut input).await.unwrap().as_deref(),
            Some("last")
        );
        assert_eq!(read_ipc_line(&mut input).await.unwrap(), None);
    }

    #[tokio::test]
    async fn rejects_overlong_and_invalid_utf8_frames() {
        // Do not provide EOF or a delimiter after the oversized payload.
        let (input, mut writer) = tokio::io::duplex(IPC_LINE_LIMIT + 2);
        writer
            .write_all(&vec![b'x'; IPC_LINE_LIMIT + 2])
            .await
            .unwrap();
        let error = tokio::time::timeout(
            std::time::Duration::from_secs(1),
            read_ipc_line(&mut tokio::io::BufReader::new(input)),
        )
        .await
        .unwrap()
        .unwrap_err();
        assert!(error.to_string().contains("IPC size limit"));
        let mut input = &[0xff, b'\n'][..];
        assert!(
            read_ipc_line(&mut input)
                .await
                .unwrap_err()
                .to_string()
                .contains("UTF-8")
        );
    }
}
