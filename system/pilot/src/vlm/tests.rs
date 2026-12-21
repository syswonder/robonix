// SPDX-License-Identifier: MulanPSL-2.0
//! Unit tests for the streaming model client and its protocol adapters.

#[test]
fn claude_breakpoints_mark_the_system_prompt_and_the_two_newest_messages() {
    let mut body = serde_json::json!({"messages": [
        {"role": "system", "content": "sys"},
        {"role": "user", "content": "old"},
        {"role": "assistant", "content": "plan"},
        {"role": "user", "content": [{"type": "text", "text": "board"}, {"type": "image_url", "image_url": {"url": "x"}}]}
    ]});
    let other = body.clone();
    add_claude_cache_breakpoints("anthropic/claude-sonnet-5.5", &mut body);
    let m = &body["messages"];
    assert_eq!(m[0]["content"][0]["cache_control"]["type"], "ephemeral");
    assert_eq!(m[1]["content"], "old");
    assert_eq!(m[2]["content"][0]["cache_control"]["type"], "ephemeral");
    assert_eq!(m[3]["content"][0]["cache_control"]["type"], "ephemeral");
    assert!(m[3]["content"][1].get("cache_control").is_none());
    let mut body = other.clone();
    add_claude_cache_breakpoints("openai/gpt-6.1-sol", &mut body);
    assert_eq!(body, other);
}

use super::chat::{
    add_claude_cache_breakpoints, downgrade_response_format, process_stream_line,
    rejects_optional_request_fields, response_format_for,
};
use super::stream::{
    AccumulatedToolCall, EventParser, MAX_CONNECTION_RETRIES, open_retry_delay, parse_usage,
};
use super::{
    ReplyShape, VlmStreamItem, VlmUsage, context_window_from_metadata,
    context_window_match_from_model_list,
};
use async_openai::types::chat::ResponseFormat;
use robonix_llm_metrics::Call;
use serde_json::json;
use std::collections::BTreeMap;
use std::time::Duration;

#[test]
fn reads_context_window_from_common_provider_metadata_shapes() {
    assert_eq!(
        context_window_from_metadata(&json!({"context_window": 131_072})),
        Some(131_072)
    );
    assert_eq!(
        context_window_from_metadata(&json!({"data": {"context_length": 32_768}})),
        Some(32_768)
    );
    assert_eq!(
        context_window_from_metadata(&json!({"object": "list", "data": []})),
        None
    );
}

#[test]
fn reads_only_the_selected_model_from_a_provider_model_list() {
    let metadata = json!({"data": [
        {"id": "small", "context_window": 8_192},
        {"id": "planner", "capabilities": {"context_length": 131_072}}
    ]});
    assert_eq!(
        context_window_match_from_model_list(&metadata, "planner").map(|matched| matched.tokens),
        Some(131_072)
    );
    assert_eq!(
        context_window_match_from_model_list(&metadata, "absent"),
        None
    );
}

#[test]
fn uniquely_matches_a_namespaced_provider_model_by_canonical_name() {
    let metadata = json!({"data": [
        {"id": "openai/gpt-5.6-terra", "context_length": 1_050_000}
    ]});
    assert_eq!(
        context_window_match_from_model_list(&metadata, "gpt-5.6-terra"),
        Some(super::ModelListContextMatch {
            tokens: 1_050_000,
            matched_model_id: "openai/gpt-5.6-terra".to_string(),
            canonical: true,
        })
    );
}

#[test]
fn does_not_guess_when_canonical_model_names_are_ambiguous() {
    let metadata = json!({"data": [
        {"id": "provider-a/planner", "context_length": 128_000},
        {"id": "provider-b/planner", "context_length": 64_000}
    ]});
    assert_eq!(
        context_window_match_from_model_list(&metadata, "planner"),
        None
    );
}

#[test]
fn transient_open_errors_use_bounded_backoff() {
    assert_eq!(
        open_retry_delay(reqwest::StatusCode::TOO_MANY_REQUESTS, None, 0),
        Some(Duration::from_secs(1))
    );
    assert_eq!(
        open_retry_delay(reqwest::StatusCode::SERVICE_UNAVAILABLE, Some("7"), 1),
        Some(Duration::from_secs(7))
    );
    assert_eq!(
        open_retry_delay(reqwest::StatusCode::BAD_REQUEST, None, 0),
        None
    );
    assert_eq!(
        open_retry_delay(
            reqwest::StatusCode::TOO_MANY_REQUESTS,
            None,
            MAX_CONNECTION_RETRIES
        ),
        None
    );
}

#[test]
fn usage_includes_provider_prompt_cache_tokens() {
    let usage = parse_usage(&json!({
        "choices": [],
        "usage": {
            "prompt_tokens": 1200,
            "completion_tokens": 80,
            "total_tokens": 1280,
            "prompt_tokens_details": {"cached_tokens": 900}
        }
    }));
    assert_eq!(
        usage,
        Some(VlmUsage {
            prompt_tokens: 1200,
            completion_tokens: 80,
            cached_tokens: Some(900),
            model: None,
        })
    );
}

#[test]
fn prose_replies_carry_no_response_format() {
    // The chat API rejects json_object unless the messages themselves
    // mention JSON, so the compaction prompt, which asks for prose, must
    // not carry it.
    assert!(response_format_for(ReplyShape::Text).is_none());
}

#[test]
fn a_planning_reply_carries_the_rtdl_schema() {
    let Some(ResponseFormat::JsonSchema { json_schema }) =
        response_format_for(ReplyShape::RtdlEnvelope)
    else {
        panic!("planning replies must carry a schema");
    };
    assert_eq!(json_schema.name, "rtdl_envelope");
    // Strict would require every object to close, and an RTDL `do` node's
    // `args` is open by construction: its keys come from the called
    // capability's contract.
    assert_eq!(json_schema.strict, Some(false));
    let schema = json_schema.schema.expect("schema body");
    let node = &schema["$defs"]["node"];
    assert_eq!(node["properties"]["op"]["enum"][0], "sequence");
    assert_eq!(
        node["properties"]["children"]["items"]["$ref"],
        "#/$defs/node"
    );
    // A plan-control meta op replaces the whole tree and carries none of a
    // node's fields; leaving it out would describe cancelling a running
    // plan as malformed.
    let meta = &schema["$defs"]["meta"];
    let ops = meta["anyOf"].as_array().expect("one schema per meta op");
    assert_eq!(ops.len(), 2);
    let required = |name: &str| -> Vec<&str> {
        ops.iter()
            .find(|op| op["properties"]["op"]["enum"][0] == name)
            .unwrap_or_else(|| panic!("no schema for {name}"))["required"]
            .as_array()
            .expect("required list")
            .iter()
            .map(|field| field.as_str().expect("field name"))
            .collect()
    };
    assert_eq!(required("cancel_plan"), ["op", "plan_id"]);
    assert_eq!(required("cancel_all"), ["op"]);
    let alternatives = schema["properties"]["rtdl"]["anyOf"]
        .as_array()
        .expect("rtdl accepts a node or a meta op");
    assert_eq!(alternatives.len(), 2);
}

#[test]
fn a_rejected_response_format_steps_down_to_json_object_then_none() {
    // Dropping the format outright would let one rejection turn every later
    // planning reply into prose.
    assert!(rejects_optional_request_fields(
        reqwest::StatusCode::BAD_REQUEST,
        "Invalid schema for response_format 'rtdl_envelope'"
    ));
    let mut body = serde_json::json!({
        "response_format": {"type": "json_schema", "json_schema": {"name": "rtdl_envelope"}}
    });
    assert_eq!(downgrade_response_format(&mut body), Some("json_object"));
    assert_eq!(body["response_format"]["type"], "json_object");
    // Already downgraded, or never schema-shaped: nothing to do.
    // Anthropic's endpoint refuses json_object too: drop the format.
    assert_eq!(downgrade_response_format(&mut body), Some("none"));
    assert!(body.get("response_format").is_none());
    assert_eq!(downgrade_response_format(&mut body), None);
}

#[test]
fn optional_field_fallback_does_not_mask_unrelated_client_errors() {
    assert!(rejects_optional_request_fields(
        reqwest::StatusCode::BAD_REQUEST,
        "unknown field prompt_cache_key"
    ));
    assert!(rejects_optional_request_fields(
        reqwest::StatusCode::UNPROCESSABLE_ENTITY,
        "stream_options is not permitted"
    ));
    assert!(!rejects_optional_request_fields(
        reqwest::StatusCode::BAD_REQUEST,
        "invalid model name"
    ));
    assert!(!rejects_optional_request_fields(
        reqwest::StatusCode::UNAUTHORIZED,
        "prompt_cache_key"
    ));
}

#[test]
fn optional_field_fallback_recognizes_camel_case_cache_option_errors() {
    // Aliyun/DashScope reports the Pydantic model name, not the JSON key.
    assert!(rejects_optional_request_fields(
        reqwest::StatusCode::BAD_REQUEST,
        "validation error for PromptCacheOptions: ttl must be 5m or 1h",
    ));
}

#[tokio::test]
async fn a_thinking_chunk_without_content_still_reaches_the_consumer() {
    // Thinking must refresh the idle timer without entering the reply text.
    for field in ["reasoning_content", "reasoning"] {
        let (tx, mut rx) = tokio::sync::mpsc::channel(1);
        let mut calls = BTreeMap::<u32, AccumulatedToolCall>::new();
        let mut finish = String::new();
        process_stream_line(
            format!(r#"data: {{"choices":[{{"delta":{{"{field}":"weighing the options"}}}}]}}"#)
                .as_bytes(),
            &mut calls,
            &mut finish,
            &tx,
            &mut Call::start(None, "test", "test", "", "", true),
        )
        .await
        .unwrap();
        let Some(Ok(VlmStreamItem::ReasoningDelta(delta))) = rx.recv().await else {
            panic!("{field}: expected a reasoning delta");
        };
        assert_eq!(delta, "weighing the options");
        assert!(rx.try_recv().is_err());
    }
}

#[tokio::test]
async fn choice_less_usage_chunk_reaches_the_consumer() {
    let (tx, mut rx) = tokio::sync::mpsc::channel(1);
    let mut calls = BTreeMap::<u32, AccumulatedToolCall>::new();
    let mut finish = String::new();
    process_stream_line(
        br#"data: {"choices":[],"usage":{"prompt_tokens":1200,"completion_tokens":80,"prompt_tokens_details":{"cached_tokens":900}}}"#,
        &mut calls,
        &mut finish,
        &tx,
        &mut Call::start(None, "test", "test", "", "", true),
    )
    .await
    .unwrap();
    assert!(matches!(
        rx.recv().await,
        Some(Ok(VlmStreamItem::Usage(VlmUsage {
            prompt_tokens: 1200,
            completion_tokens: 80,
            cached_tokens: Some(900),
            model: None,
        })))
    ));
}

/// Exercise the real HTTP receiver with deliberately fragmented response bytes.
async fn receive_http_chunks(chunks: Vec<Vec<u8>>) -> Vec<anyhow::Result<VlmStreamItem>> {
    receive_http_chunks_with_effort(chunks, None).await
}

async fn receive_http_chunks_with_effort(
    chunks: Vec<Vec<u8>>,
    effort: Option<&str>,
) -> Vec<anyhow::Result<VlmStreamItem>> {
    use futures_util::StreamExt;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let address = listener.local_addr().unwrap();
    let expected_effort = effort.map(str::to_owned);
    let server = tokio::spawn(async move {
        let (mut socket, _) = listener.accept().await.unwrap();
        let mut request = Vec::new();
        let mut bytes = [0; 4096];
        loop {
            let count = socket.read(&mut bytes).await.unwrap();
            assert!(count > 0, "client closed before sending its request");
            request.extend_from_slice(&bytes[..count]);
            if let Some(end) = request.windows(4).position(|w| w == b"\r\n\r\n") {
                let headers = std::str::from_utf8(&request[..end]).unwrap();
                let length: usize = headers
                    .lines()
                    .find_map(|line| {
                        let (name, value) = line.split_once(':')?;
                        name.eq_ignore_ascii_case("content-length")
                            .then(|| value.trim().parse().unwrap())
                    })
                    .unwrap();
                if request.len() >= end + 4 + length {
                    let body: serde_json::Value =
                        serde_json::from_slice(&request[end + 4..end + 4 + length]).unwrap();
                    assert_eq!(
                        body.get("reasoning_effort")
                            .and_then(serde_json::Value::as_str),
                        expected_effort.as_deref()
                    );
                    if expected_effort.is_none() {
                        assert!(body.get("reasoning_effort").is_none());
                    }
                    break;
                }
            }
        }
        socket.write_all(b"HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\nTransfer-Encoding: chunked\r\nConnection: close\r\n\r\n").await.unwrap();
        for chunk in chunks {
            socket
                .write_all(format!("{:x}\r\n", chunk.len()).as_bytes())
                .await
                .unwrap();
            socket.write_all(&chunk).await.unwrap();
            socket.write_all(b"\r\n").await.unwrap();
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        socket.write_all(b"0\r\n\r\n").await.unwrap();
    });
    let client = super::VlmClient {
        inner: reqwest::Client::builder().no_proxy().build().unwrap(),
        api_base: format!("http://{address}"),
        api_key: "local-test".into(),
        model: "local-test".into(),
        protocol: crate::config::Protocol::OpenAiChat,
        reasoning_effort: effort.map(str::to_owned),
        configured_context_window_tokens: None,
        prompt_cache_key: "local-test".into(),
        metrics_dir: None,
    };
    let stream = client
        .chat_stream(
            &[super::Message::user("test")],
            &[],
            None,
            ReplyShape::Text,
            "test",
            None,
            &mut super::ConnectionRetries {
                used: 0,
                report: &|_| {},
            },
        )
        .await
        .unwrap();
    let items = tokio::time::timeout(Duration::from_secs(10), stream.collect::<Vec<_>>())
        .await
        .unwrap();
    server.await.unwrap();
    items
}

#[tokio::test]
async fn http_request_forwards_reasoning_effort() {
    let items =
        receive_http_chunks_with_effort(vec![b"data: [DONE]\n\n".to_vec()], Some("high")).await;
    assert!(matches!(items.last(), Some(Ok(VlmStreamItem::Finish))));
}

/// UTF-8 content must survive splits inside every Chinese and emoji character.
#[tokio::test]
async fn http_stream_preserves_fragmented_utf8() {
    let text = r#"{"content":"按顺序完成🤖","args":{"name":"厨房"}}"#; // i18n-ok: multibyte UTF-8 test fixture
    let body = format!(
        "data: {}\r\n\r\ndata: [DONE]",
        json!({"choices":[{"delta":{"content":text}}]})
    );
    let items = receive_http_chunks(body.bytes().map(|b| vec![b]).collect()).await;
    assert_eq!(items.len(), 2);
    assert!(matches!(&items[0], Ok(VlmStreamItem::TextDelta(value)) if value == text));
    assert!(matches!(&items[1], Ok(VlmStreamItem::Finish)));
}

/// Invalid or truncated UTF-8 fails explicitly instead of mutating model output.
#[tokio::test]
async fn http_stream_rejects_invalid_utf8() {
    for suffix in [b"\n".as_slice(), b"".as_slice()] {
        let mut body = b"data: {\"choices\":[{\"delta\":{\"content\":\"".to_vec();
        body.push(0xe4);
        body.extend_from_slice(suffix);
        let items = receive_http_chunks(vec![body]).await;
        assert_eq!(items.len(), 1);
        assert!(matches!(&items[0], Err(error) if error.to_string().contains("invalid UTF-8")));
    }
}

/// A final SSE line without a newline still retains split multibyte text.
#[tokio::test]
async fn http_stream_preserves_utf8_at_eof() {
    let body = format!(
        "data: {}",
        json!({"choices":[{"delta":{"content":"中文"}}]}) // i18n-ok: multibyte UTF-8 test fixture
    );
    let split = body.find('文').unwrap() + 1; // i18n-ok: multibyte UTF-8 test fixture
    let items = receive_http_chunks(vec![
        body.as_bytes()[..split].to_vec(),
        body.as_bytes()[split..].to_vec(),
    ])
    .await;
    assert_eq!(items.len(), 2);
    assert!(matches!(&items[0], Ok(VlmStreamItem::TextDelta(value)) if value == "中文")); // i18n-ok: multibyte UTF-8 test fixture
    assert!(matches!(&items[1], Ok(VlmStreamItem::CutOff)));
}

/// Answer one request with a canned HTTP reply, holding the socket open
/// when `hold` so the client keeps waiting for more of the body.
async fn canned(response: Vec<u8>, hold: bool) -> (String, tokio::task::JoinHandle<()>) {
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let address = listener.local_addr().unwrap();
    let handle = tokio::spawn(async move {
        let (mut socket, _) = listener.accept().await.unwrap();
        let mut request = Vec::new();
        let mut buf = [0; 4096];
        while !request.windows(4).any(|window| window == b"\r\n\r\n") {
            let count = socket.read(&mut buf).await.unwrap();
            assert!(count > 0, "client closed before sending its request");
            request.extend_from_slice(&buf[..count]);
        }
        socket.write_all(&response).await.unwrap();
        if hold {
            tokio::time::sleep(Duration::from_secs(30)).await;
        }
    });
    (format!("http://{address}"), handle)
}

/// A canned HTTP reply carrying `body` as the whole SSE stream.
fn chat_response(status: &str, body: &str) -> Vec<u8> {
    format!(
        "HTTP/1.1 {status}\r\nContent-Type: text/event-stream\r\n\
         Content-Length: {}\r\nConnection: close\r\n\r\n{body}",
        body.len()
    )
    .into_bytes()
}

fn test_client(base: &str, metrics_dir: &std::path::Path) -> super::VlmClient {
    super::VlmClient {
        inner: reqwest::Client::builder().no_proxy().build().unwrap(),
        api_base: base.to_string(),
        api_key: "local-test".into(),
        model: "local-test".into(),
        protocol: crate::config::Protocol::OpenAiChat,
        reasoning_effort: None,
        configured_context_window_tokens: None,
        prompt_cache_key: "local-test".into(),
        metrics_dir: Some(metrics_dir.to_path_buf()),
    }
}

/// Open a text stream for `operation` against `base`.
async fn open(
    base: &str,
    metrics_dir: &std::path::Path,
    operation: &str,
    open_timeout: Option<Duration>,
) -> anyhow::Result<super::VlmStream> {
    test_client(base, metrics_dir)
        .chat_stream(
            &[super::Message::user("test")],
            &[],
            None,
            ReplyShape::Text,
            operation,
            open_timeout,
            &mut super::ConnectionRetries {
                used: 0,
                report: &|_| {},
            },
        )
        .await
}

/// Records written under `directory` for `operation`, waiting for the
/// background reader to write one when `wait` is set.
async fn records(
    directory: &std::path::Path,
    operation: &str,
    wait: bool,
) -> Vec<serde_json::Value> {
    let path = directory.join(format!("pilot-{}.jsonl", std::process::id()));
    for _ in 0..100 {
        let text = std::fs::read_to_string(&path).unwrap_or_default();
        let found: Vec<serde_json::Value> = text
            .lines()
            .map(|line| serde_json::from_str::<serde_json::Value>(line).unwrap())
            .filter(|record| record["operation"] == operation)
            .collect();
        if !found.is_empty() || !wait {
            return found;
        }
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    Vec::new()
}

/// Every exit path writes one record with the outcome it really had.
#[tokio::test]
async fn chat_stream_records_each_outcome() {
    use futures_util::StreamExt;

    let directory = tempfile::tempdir().unwrap();
    let dir = directory.path();

    let complete = format!(
        "data: {}\n\ndata: [DONE]\n\n",
        json!({
            "choices": [{"delta": {"content": "hi"}}],
            "usage": {"prompt_tokens": 3, "completion_tokens": 1},
        })
    );
    let (base, server) = canned(chat_response("200 OK", &complete), false).await;
    let stream = open(&base, dir, "done", None).await.unwrap();
    let _: Vec<_> = stream.collect().await;
    server.await.unwrap();
    let [record] = records(dir, "done", true).await.try_into().unwrap();
    assert_eq!(record["status"], "ok");
    assert_eq!(record["input_tokens"], 3);
    assert_eq!(record["attempts"], 1);

    // The connection closes before [DONE] or a finish reason.
    let cut = "data: {\"choices\":[{\"delta\":{\"content\":\"h\"}}]}\n\n";
    let (base, server) = canned(chat_response("200 OK", cut), false).await;
    let stream = open(&base, dir, "cut", None).await.unwrap();
    let items: Vec<_> = stream.collect().await;
    assert!(matches!(items.last(), Some(Ok(VlmStreamItem::CutOff))));
    server.await.unwrap();
    let [record] = records(dir, "cut", true).await.try_into().unwrap();
    assert_eq!(
        (record["status"].as_str(), record["http_status"].as_u64()),
        (Some("transport_error"), Some(200))
    );

    let rejected = chat_response("400 Bad Request", r#"{"error":"bad model"}"#);
    let (base, server) = canned(rejected, false).await;
    let error = open(&base, dir, "rejected", None)
        .await
        .err()
        .expect("a 400 must fail the request");
    assert_eq!(
        error.downcast_ref::<reqwest::StatusCode>(),
        Some(&reqwest::StatusCode::BAD_REQUEST)
    );
    assert!(!format!("{error:#}").contains("bad model"));
    server.await.unwrap();
    let [record] = records(dir, "rejected", false).await.try_into().unwrap();
    assert_eq!(
        (record["status"].as_str(), record["http_status"].as_u64()),
        (Some("http_error"), Some(400))
    );

    // Content-Length larger than the body keeps the reply in flight.
    let pending = format!(
        "HTTP/1.1 200 OK\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
        "data: {\"choices\":[]}\n\n".len() + 4096,
        "data: {\"choices\":[]}\n\n"
    );
    for (operation, idle) in [("abandoned", false), ("idle", true)] {
        let (base, server) = canned(pending.clone().into_bytes(), true).await;
        let stream = open(&base, dir, operation, None).await.unwrap();
        if idle {
            stream.mark_timed_out();
        }
        drop(stream);
        let [record] = records(dir, operation, true).await.try_into().unwrap();
        server.abort();
        let expected = if idle { "timeout" } else { "cancelled" };
        assert_eq!(record["status"], expected, "{operation}");
    }

    // A refused optional field is dropped and the request sent again.
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let base = format!("http://{}", listener.local_addr().unwrap());
    let replies = [
        chat_response("400 Bad Request", r#"{"error":"unknown stream_options"}"#),
        chat_response("200 OK", &complete),
    ];
    let server = tokio::spawn(async move {
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        for reply in replies {
            let (mut socket, _) = listener.accept().await.unwrap();
            let mut request = Vec::new();
            let mut buf = [0; 4096];
            while !request.windows(4).any(|window| window == b"\r\n\r\n") {
                let count = socket.read(&mut buf).await.unwrap();
                request.extend_from_slice(&buf[..count]);
            }
            socket.write_all(&reply).await.unwrap();
        }
    });
    let stream = open(&base, dir, "fallback", None).await.unwrap();
    let _: Vec<_> = stream.collect().await;
    server.await.unwrap();
    let [record] = records(dir, "fallback", true).await.try_into().unwrap();
    assert_eq!(
        (record["status"].as_str(), record["attempts"].as_u64()),
        (Some("ok"), Some(2))
    );

    // The first connection closes before any response; the next one answers.
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let base = format!("http://{}", listener.local_addr().unwrap());
    let reply = chat_response("200 OK", &complete);
    let server = tokio::spawn(async move {
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        drop(listener.accept().await.unwrap());
        let (mut socket, _) = listener.accept().await.unwrap();
        let mut request = Vec::new();
        let mut buf = [0; 4096];
        while !request.windows(4).any(|window| window == b"\r\n\r\n") {
            let count = socket.read(&mut buf).await.unwrap();
            request.extend_from_slice(&buf[..count]);
        }
        socket.write_all(&reply).await.unwrap();
    });
    let stream = open(&base, dir, "reconnect", None).await.unwrap();
    let _: Vec<_> = stream.collect().await;
    server.await.unwrap();
    let [record] = records(dir, "reconnect", true).await.try_into().unwrap();
    assert_eq!(
        (record["status"].as_str(), record["attempts"].as_u64()),
        (Some("ok"), Some(2))
    );

    // A silent server must exhaust the same budget as connection failures.
    let silent = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let base = format!("http://{}", silent.local_addr().unwrap());
    let error = open(&base, dir, "silent", Some(Duration::from_millis(200)))
        .await
        .err()
        .expect("a silent upstream must time out");
    assert!(format!("{error:#}").contains("no response"), "{error:#}");
    let [record] = records(dir, "silent", false).await.try_into().unwrap();
    assert_eq!(record["status"], "timeout");
    assert_eq!(record["attempts"], 4);
    drop(silent);
}

#[test]
fn protocol_parse_accepts_catalog_names_and_legacy_aliases() {
    use crate::config::Protocol;
    assert_eq!(Protocol::parse("openai").unwrap(), Protocol::OpenAiChat);
    assert_eq!(
        Protocol::parse("openai-chat").unwrap(),
        Protocol::OpenAiChat
    );
    assert_eq!(
        Protocol::parse("openai-responses").unwrap(),
        Protocol::OpenAiResponses
    );
    assert_eq!(
        Protocol::parse("anthropic-messages").unwrap(),
        Protocol::AnthropicMessages
    );
    assert_eq!(
        Protocol::parse("gemini-generate-content").unwrap(),
        Protocol::GeminiGenerateContent
    );
    assert!(Protocol::parse("openrouter-decisions").is_err());
}

#[test]
fn responses_input_keeps_system_images_and_tool_results() {
    let messages = vec![
        super::Message::system("sys"),
        super::Message::user_with_image("look", "QUJD".into()),
    ];
    let (instructions, input) = super::responses::build_responses_input(&messages).unwrap();
    assert_eq!(instructions.as_deref(), Some("sys"));
    assert_eq!(input[0]["role"], "user");
    assert_eq!(input[0]["content"][0]["type"], "input_text");
    assert_eq!(input[0]["content"][1]["type"], "input_image");
    assert!(
        input[0]["content"][1]["image_url"]
            .as_str()
            .unwrap()
            .contains("data:image/jpeg;base64,QUJD")
    );
}

#[test]
fn anthropic_messages_use_content_blocks_and_parsed_tool_input() {
    let mut assistant = super::Message::assistant("");
    assistant.tool_calls = Some(vec![super::ToolCall {
        id: "call-1".into(),
        kind: "function".into(),
        function: super::FnCall {
            name: "navigate".into(),
            arguments: "{\"room\":\"kitchen\"}".into(),
        },
    }]);
    let messages = vec![
        super::Message::system("sys"),
        super::Message::user("go"),
        assistant,
        super::Message::tool_result("call-1", "{\"ok\":true}"),
    ];
    let (system, out) = super::anthropic::build_anthropic_messages(&messages).unwrap();
    assert_eq!(system.as_deref(), Some("sys"));
    assert_eq!(out[1]["role"], "assistant");
    assert_eq!(out[1]["content"][0]["type"], "tool_use");
    assert_eq!(out[1]["content"][0]["input"]["room"], "kitchen");
    assert_eq!(out[2]["role"], "user");
    assert_eq!(out[2]["content"][0]["type"], "tool_result");
}

#[test]
fn gemini_contents_map_tool_results_back_to_function_names() {
    let mut assistant = super::Message::assistant("");
    assistant.tool_calls = Some(vec![super::ToolCall {
        id: "call-1".into(),
        kind: "function".into(),
        function: super::FnCall {
            name: "navigate".into(),
            arguments: "{\"room\":\"kitchen\"}".into(),
        },
    }]);
    let messages = vec![
        super::Message::system("sys"),
        super::Message::user("go"),
        assistant,
        super::Message::tool_result("call-1", "{\"ok\":true}"),
    ];
    let (system, contents) = super::gemini::build_gemini_contents(&messages).unwrap();
    assert_eq!(system.as_deref(), Some("sys"));
    assert_eq!(contents[1]["role"], "model");
    assert_eq!(contents[1]["parts"][0]["functionCall"]["name"], "navigate");
    assert_eq!(contents[2]["role"], "user");
    assert_eq!(
        contents[2]["parts"][0]["functionResponse"]["name"],
        "navigate"
    );
    assert_eq!(
        contents[2]["parts"][0]["functionResponse"]["response"]["ok"],
        true
    );
}

#[tokio::test]
async fn responses_parser_reads_text_tool_call_and_usage() {
    let mut parser = super::responses::ResponsesParser::default();
    let mut call = Call::start(None, "test", "test", "", "", true);
    let step = parser
        .push_line(
            &format!(
                "data: {}",
                json!({"type": "response.output_text.delta", "delta": "hi"})
            ),
            &mut call,
        )
        .unwrap();
    assert!(matches!(&step.items[0], VlmStreamItem::TextDelta(text) if text == "hi"));
    parser
        .push_line(
            &format!(
                "data: {}",
                json!({
                    "type": "response.output_item.added",
                    "item": {
                        "id": "item-1",
                        "type": "function_call",
                        "call_id": "call-1",
                        "name": "navigate",
                        "arguments": "",
                    },
                })
            ),
            &mut call,
        )
        .unwrap();
    parser
        .push_line(
            &format!(
                "data: {}",
                json!({
                    "type": "response.function_call_arguments.delta",
                    "item_id": "item-1",
                    "delta": "{\"room\":\"kitchen\"}",
                })
            ),
            &mut call,
        )
        .unwrap();
    let step = parser
        .push_line(
            &format!(
                "data: {}",
                json!({
                    "type": "response.completed",
                    "response": {
                        "model": "m",
                        "usage": {"input_tokens": 10, "output_tokens": 2},
                    },
                })
            ),
            &mut call,
        )
        .unwrap();
    assert!(step.done);
    assert!(matches!(
        &step.items[0],
        VlmStreamItem::Usage(usage)
            if usage.prompt_tokens == 10 && usage.completion_tokens == 2
    ));
    let finish = parser.finish();
    assert!(matches!(
        &finish.items[0],
        VlmStreamItem::ToolCall(call)
            if call.id == "call-1" && call.function.arguments == "{\"room\":\"kitchen\"}"
    ));
    assert!(finish.complete);
}

#[tokio::test]
async fn anthropic_parser_reads_text_usage_and_tool_use() {
    let mut parser = super::anthropic::AnthropicParser::default();
    let mut call = Call::start(None, "test", "test", "", "", true);
    let mut items = Vec::new();
    for event in [
        json!({
            "type": "message_start",
            "message": {
                "model": "claude",
                "usage": {
                    "input_tokens": 10,
                    "output_tokens": 1,
                    "cache_read_input_tokens": 4,
                },
            },
        }),
        json!({
            "type": "content_block_start",
            "index": 0,
            "content_block": {"type": "text", "text": ""},
        }),
        json!({
            "type": "content_block_delta",
            "index": 0,
            "delta": {"type": "text_delta", "text": "hi"},
        }),
        json!({
            "type": "content_block_start",
            "index": 1,
            "content_block": {"type": "tool_use", "id": "call-1", "name": "navigate", "input": {}},
        }),
        json!({
            "type": "content_block_delta",
            "index": 1,
            "delta": {"type": "input_json_delta", "partial_json": "{\"room\":\"kitchen\"}"},
        }),
        json!({
            "type": "message_delta",
            "delta": {"stop_reason": "tool_use"},
            "usage": {"output_tokens": 2},
        }),
        json!({"type": "message_stop"}),
    ] {
        let step = parser
            .push_line(&format!("data: {event}"), &mut call)
            .unwrap();
        if event.get("type") == Some(&json!("message_stop")) {
            assert!(step.done);
        }
        items.extend(step.items);
    }
    let finish = parser.finish();
    items.extend(finish.items);
    assert!(finish.complete);
    assert!(matches!(
        &items[0],
        VlmStreamItem::TextDelta(text) if text == "hi"
    ));
    assert!(matches!(
        &items[1],
        VlmStreamItem::Usage(usage)
            if usage.prompt_tokens == 14
                && usage.completion_tokens == 2
                && usage.cached_tokens == Some(4)
    ));
    assert!(matches!(
        &items[2],
        VlmStreamItem::ToolCall(call)
            if call.id == "call-1" && call.function.arguments == "{\"room\":\"kitchen\"}"
    ));
}

#[tokio::test]
async fn gemini_parser_reads_text_usage_and_function_call() {
    let mut parser = super::gemini::GeminiParser::default();
    let mut call = Call::start(None, "test", "test", "", "", true);
    let step = parser
        .push_line(
            &format!(
                "data: {}",
                json!({
                    "modelVersion": "gemini",
                    "candidates": [{
                        "content": {"parts": [{"text": "hi"}]},
                    }],
                    "usageMetadata": {
                        "promptTokenCount": 10,
                        "candidatesTokenCount": 2,
                    },
                })
            ),
            &mut call,
        )
        .unwrap();
    assert!(matches!(&step.items[0], VlmStreamItem::TextDelta(text) if text == "hi"));
    assert!(matches!(
        &step.items[1],
        VlmStreamItem::Usage(usage)
            if usage.prompt_tokens == 10 && usage.completion_tokens == 2
    ));
    let step = parser
        .push_line(
            &format!(
                "data: {}",
                json!({
                    "candidates": [{
                        "content": {"parts": [{
                            "functionCall": {"name": "navigate", "args": {"room": "kitchen"}},
                        }]},
                        "finishReason": "STOP",
                    }],
                })
            ),
            &mut call,
        )
        .unwrap();
    assert!(step.done);
    let finish = parser.finish();
    assert!(finish.complete);
    assert!(matches!(
        &finish.items[0],
        VlmStreamItem::ToolCall(call)
            if call.function.name == "navigate"
                && call.function.arguments.contains("\"room\":\"kitchen\"")
    ));
}

#[tokio::test]
async fn responses_stream_runs_over_http() {
    use futures_util::StreamExt;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let address = listener.local_addr().unwrap();
    let server = tokio::spawn(async move {
        let (mut socket, _) = listener.accept().await.unwrap();
        let mut request = Vec::new();
        let mut buf = [0; 4096];
        loop {
            let count = socket.read(&mut buf).await.unwrap();
            assert!(count > 0, "client closed before sending its request");
            request.extend_from_slice(&buf[..count]);
            if let Some(end) = request.windows(4).position(|w| w == b"\r\n\r\n") {
                let headers = std::str::from_utf8(&request[..end]).unwrap();
                let length: usize = headers
                    .lines()
                    .find_map(|line| {
                        let (name, value) = line.split_once(':')?;
                        name.eq_ignore_ascii_case("content-length")
                            .then(|| value.trim().parse().unwrap())
                    })
                    .unwrap();
                if request.len() >= end + 4 + length {
                    let body: serde_json::Value =
                        serde_json::from_slice(&request[end + 4..end + 4 + length]).unwrap();
                    assert_eq!(body["store"], false);
                    assert_eq!(body["stream"], true);
                    assert_eq!(body["model"], "local-test");
                    assert_eq!(body["input"][0]["content"][0]["type"], "input_text");
                    let request_line = headers.lines().next().unwrap();
                    assert!(request_line.contains("/responses"), "{request_line}");
                    break;
                }
            }
        }
        let body = [
            format!(
                "data: {}\n\n",
                json!({"type": "response.output_text.delta", "delta": "hi"})
            ),
            format!(
                "data: {}\n\n",
                json!({
                    "type": "response.completed",
                    "response": {
                        "model": "m",
                        "usage": {"input_tokens": 3, "output_tokens": 1},
                    },
                })
            ),
        ]
        .concat();
        socket
            .write_all(
                format!(
                    "HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\n\
                     Content-Length: {}\r\nConnection: close\r\n\r\n{body}",
                    body.len()
                )
                .as_bytes(),
            )
            .await
            .unwrap();
    });
    let client = super::VlmClient {
        inner: reqwest::Client::builder().no_proxy().build().unwrap(),
        api_base: format!("http://{address}"),
        api_key: "local-test".into(),
        model: "local-test".into(),
        protocol: crate::config::Protocol::OpenAiResponses,
        reasoning_effort: None,
        configured_context_window_tokens: None,
        prompt_cache_key: "local-test".into(),
        metrics_dir: None,
    };
    let stream = client
        .chat_stream(
            &[super::Message::user("test")],
            &[],
            None,
            ReplyShape::Text,
            "test",
            None,
            &mut super::ConnectionRetries {
                used: 0,
                report: &|_| {},
            },
        )
        .await
        .unwrap();
    let items: Vec<_> = stream.collect().await;
    server.await.unwrap();
    assert!(
        items
            .iter()
            .any(|item| matches!(item, Ok(VlmStreamItem::TextDelta(text)) if text == "hi"))
    );
    assert!(items.iter().any(|item| matches!(
        item,
        Ok(VlmStreamItem::Usage(usage)) if usage.prompt_tokens == 3
    )));
    assert!(matches!(items.last(), Some(Ok(VlmStreamItem::Finish))));
}

fn sse(value: serde_json::Value) -> String {
    format!("data: {value}\n\n")
}

async fn responses_stream_items(body: String) -> Vec<anyhow::Result<VlmStreamItem>> {
    use futures_util::StreamExt;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let address = listener.local_addr().unwrap();
    let server = tokio::spawn(async move {
        let (mut socket, _) = listener.accept().await.unwrap();
        let mut request = Vec::new();
        let mut buf = [0; 4096];
        loop {
            let count = socket.read(&mut buf).await.unwrap();
            assert!(count > 0, "client closed before sending its request");
            request.extend_from_slice(&buf[..count]);
            if let Some(end) = request.windows(4).position(|w| w == b"\r\n\r\n") {
                let headers = std::str::from_utf8(&request[..end]).unwrap();
                let length: usize = headers
                    .lines()
                    .find_map(|line| {
                        let (name, value) = line.split_once(':')?;
                        name.eq_ignore_ascii_case("content-length")
                            .then(|| value.trim().parse().unwrap())
                    })
                    .unwrap();
                if request.len() >= end + 4 + length {
                    break;
                }
            }
        }
        socket
            .write_all(
                format!(
                    "HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\n\
                     Content-Length: {}\r\nConnection: close\r\n\r\n{body}",
                    body.len()
                )
                .as_bytes(),
            )
            .await
            .unwrap();
    });
    let client = super::VlmClient {
        inner: reqwest::Client::builder().no_proxy().build().unwrap(),
        api_base: format!("http://{address}"),
        api_key: "local-test".into(),
        model: "local-test".into(),
        protocol: crate::config::Protocol::OpenAiResponses,
        reasoning_effort: None,
        configured_context_window_tokens: None,
        prompt_cache_key: "local-test".into(),
        metrics_dir: None,
    };
    let stream = client
        .chat_stream(
            &[super::Message::user("test")],
            &[],
            None,
            ReplyShape::Text,
            "test",
            None,
            &mut super::ConnectionRetries {
                used: 0,
                report: &|_| {},
            },
        )
        .await
        .unwrap();
    let items = stream.collect().await;
    server.await.unwrap();
    items
}

fn partial_function_call() -> Vec<String> {
    vec![
        sse(json!({
            "type": "response.output_item.added",
            "item": {
                "type": "function_call",
                "id": "item-1",
                "call_id": "call-1",
                "name": "navigate",
                "arguments": "",
            },
        })),
        sse(json!({
            "type": "response.function_call_arguments.delta",
            "item_id": "item-1",
            "delta": "{",
        })),
    ]
}

#[tokio::test]
async fn responses_incomplete_discards_partial_tool_call() {
    let body = partial_function_call()
        .into_iter()
        .chain([sse(json!({
            "type": "response.incomplete",
            "response": {
                "status": "incomplete",
                "incomplete_details": {"reason": "max_output_tokens"},
            },
        }))])
        .collect::<String>();
    let items = responses_stream_items(body).await;
    assert!(
        !items
            .iter()
            .any(|item| matches!(item, Ok(VlmStreamItem::ToolCall(_))))
    );
    assert!(
        !items
            .iter()
            .any(|item| matches!(item, Ok(VlmStreamItem::Finish)))
    );
    assert!(items.iter().any(|item| matches!(
        item,
        Err(error)
            if error.to_string().contains("incomplete")
                && error.to_string().contains("max_output_tokens")
    )));
}

#[tokio::test]
async fn responses_eof_discards_partial_tool_call() {
    let body = partial_function_call().concat();
    let items = responses_stream_items(body).await;
    assert!(
        !items
            .iter()
            .any(|item| matches!(item, Ok(VlmStreamItem::ToolCall(_))))
    );
    assert!(
        !items
            .iter()
            .any(|item| matches!(item, Ok(VlmStreamItem::Finish)))
    );
    assert!(items.iter().any(|item| matches!(
        item,
        Err(error) if error.to_string().contains("finish marker")
    )));
}

#[tokio::test]
async fn responses_completed_emits_valid_tool_call() {
    let body = partial_function_call()
        .into_iter()
        .enumerate()
        .map(|(index, line)| {
            if index == 1 {
                sse(json!({
                    "type": "response.function_call_arguments.delta",
                    "item_id": "item-1",
                    "delta": "{}",
                }))
            } else {
                line
            }
        })
        .chain([sse(json!({
            "type": "response.completed",
            "response": {
                "model": "m",
                "usage": {"input_tokens": 3, "output_tokens": 1},
            },
        }))])
        .collect::<String>();
    let items = responses_stream_items(body).await;
    assert!(items.iter().all(|item| item.is_ok()));
    assert!(items.iter().any(|item| matches!(
        item,
        Ok(VlmStreamItem::ToolCall(call))
            if call.id == "call-1" && call.function.arguments == "{}"
    )));
    assert!(matches!(items.last(), Some(Ok(VlmStreamItem::Finish))));
}

#[tokio::test]
async fn responses_completed_rejects_invalid_tool_arguments() {
    let body = partial_function_call()
        .into_iter()
        .chain([sse(json!({
            "type": "response.completed",
            "response": {"model": "m"},
        }))])
        .collect::<String>();
    let items = responses_stream_items(body).await;
    assert!(
        !items
            .iter()
            .any(|item| matches!(item, Ok(VlmStreamItem::ToolCall(_))))
    );
    assert!(
        !items
            .iter()
            .any(|item| matches!(item, Ok(VlmStreamItem::Finish)))
    );
    assert!(items.iter().any(|item| matches!(
        item,
        Err(error) if error.to_string().contains("invalid JSON arguments")
    )));
}
