// SPDX-License-Identifier: MulanPSL-2.0

use robonix_atlas::{
    pb,
    service::{AtlasRegistry, AtlasService},
};
use serde_json::Value;
use std::{fs, sync::Arc};
use tokio::{
    io::{AsyncBufReadExt, AsyncReadExt, AsyncWriteExt, BufReader},
    net::TcpListener,
    process::Command,
};
use tokio_stream::wrappers::TcpListenerStream;

async fn doctor(manifest: &str, args: &[&str]) -> (bool, Vec<Value>) {
    let dir = tempfile::tempdir().unwrap();
    fs::write(dir.path().join("robonix_manifest.yaml"), manifest).unwrap();
    let output = Command::new(env!("CARGO_BIN_EXE_rbnx"))
        .current_dir(dir.path())
        .env_clear()
        .env("HOME", dir.path())
        .args(["doctor", "--json"])
        .args(args)
        .output()
        .await
        .unwrap();
    assert!(!String::from_utf8_lossy(&output.stdout).contains("private-value"));
    (
        output.status.success(),
        serde_json::from_slice(&output.stdout).unwrap(),
    )
}

#[tokio::test]
async fn doctor_checks_only_required_providers_and_preserves_the_driver_error() {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let registry = Arc::new(AtlasRegistry::default());
    registry
        .register(
            "mapping",
            pb::Kind::Service,
            "robonix/service/mapping",
            "",
            "",
        )
        .await
        .unwrap();
    registry
        .set_lifecycle_state("mapping", pb::LifecycleState::StateError, "map not loaded")
        .await
        .unwrap();
    tokio::spawn(
        tonic::transport::Server::builder()
            .add_service(pb::atlas_server::AtlasServer::new(AtlasService::new(
                registry,
            )))
            .serve_with_incoming(TcpListenerStream::new(listener)),
    );
    let base = format!("system:\n  atlas: {{listen: {addr}}}\n  pilot: {{status: disabled}}\n");
    let (ok, checks) = doctor(&base, &[]).await;
    assert!(ok);
    assert_eq!(checks.len(), 2);
    let manifest = format!(
        "{base}service: [{{name: mapping}}, {{name: missing}}, {{name: unused, status: disabled}}]"
    );
    let (ok, checks) = doctor(&manifest, &[]).await;
    assert!(!ok);
    assert_eq!(checks.len(), 4);
    let error = checks[1]["reason"].as_str().unwrap();
    assert!(error.contains("map not loaded"));
    assert!(error.contains("/rbnx-boot/logs/mapping.log"));
    assert_eq!(checks[2]["category"], "NOT_AVAILABLE");
    assert!(checks[2]["fix"].is_string());
    let custom =
        format!("{base}  vitals: {{provider_id: '$VITALS_ID'}}\nenv: {{VITALS_ID: mapping}}");
    let (_, checks) = doctor(&custom, &[]).await;
    assert_eq!(checks[1]["name"], "mapping");
    assert!(
        checks[1]["reason"]
            .as_str()
            .unwrap()
            .contains("/rbnx-boot/logs/vitals.log")
    );
}

#[tokio::test]
async fn doctor_sends_one_small_chat_only_after_the_model_is_listed() {
    let server = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = server.local_addr().unwrap();
    let manifest = format!(
        "system:\n  atlas: {{listen: 127.0.0.1:0}}\n  pilot:\n    vlm: {{upstream: http://{addr}/v1, model: local, api_key: private-value}}"
    );
    let requests = tokio::spawn(async move {
        let mut methods = Vec::new();
        loop {
            let (socket, _) = server.accept().await.unwrap();
            let mut reader = BufReader::new(socket);
            let mut header = String::new();
            let mut length = 0;
            while reader.read_line(&mut header).await.unwrap() > 0 {
                if header.ends_with("\r\n\r\n") {
                    length = header
                        .lines()
                        .find_map(|line| line.strip_prefix("content-length: "))
                        .unwrap_or("0")
                        .parse()
                        .unwrap();
                    break;
                }
            }
            if header.is_empty() {
                continue; // TCP probe
            }
            assert!(header.contains("Bearer private-value"));
            let mut body = vec![0; length];
            reader.read_exact(&mut body).await.unwrap();
            methods.push(header.lines().next().unwrap().to_string());
            let (status, reply) = match methods.len() {
                1 | 2 => ("200 OK", r#"{"data":[{"id":"local"}]}"#),
                3 => {
                    let request: Value = serde_json::from_slice(&body).unwrap();
                    assert_eq!(request["model"], "local");
                    assert_eq!(request["max_tokens"], 16);
                    ("200 OK", r#"{"choices":[{"message":{"content":"{}"}}]}"#)
                }
                _ => ("401 Unauthorized", "private-value"),
            };
            let response = format!(
                "HTTP/1.1 {status}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{reply}",
                reply.len()
            );
            reader
                .get_mut()
                .write_all(response.as_bytes())
                .await
                .unwrap();
            if methods.len() == 4 {
                return methods;
            }
        }
    });
    let (_, skipped) = doctor(&manifest, &["--no-model-request"]).await;
    assert_eq!(skipped.last().unwrap()["status"], "PASS");
    let (_, full) = doctor(&manifest, &[]).await;
    assert_eq!(full.len(), skipped.len() + 1);
    assert_eq!(full.last().unwrap()["status"], "PASS");
    let (_, rejected) = doctor(&manifest, &[]).await;
    assert_eq!(rejected.last().unwrap()["category"], "AUTH_OR_CONFIG");
    let get = "GET /v1/models HTTP/1.1";
    assert_eq!(
        requests.await.unwrap(),
        [get, get, "POST /v1/chat/completions HTTP/1.1", get]
    );
}
