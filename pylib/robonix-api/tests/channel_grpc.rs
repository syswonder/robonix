// SPDX-License-Identifier: MulanPSL-2.0
//! Cross-process coverage driven by robonix-api's shared provider fixture.

#[allow(
    dead_code,
    unused_imports,
    unused_variables,
    clippy::all,
    rustdoc::broken_intra_doc_links,
    rustdoc::invalid_html_tags
)]
mod pb {
    include!(concat!(env!("OUT_DIR"), "/contract_proto_modules.rs"));
}

use anyhow::Result;
use pb::asr::{AsrAudioChunk, ServiceSpeechAsrStream};
use pb::audio::{AudioChunk, PrimitiveAudioMic, PrimitiveAudioSpeaker};
use pb::map::ServiceMapGetMode;
use pb::navigation::ServiceNavigationNavigate;
use pb::speech::ServiceSpeechWakeWord;
use pb::tts::ServiceSpeechTtsStream;
use robonix_atlas::client::AtlasClient;
use robonix_atlas::client::channel::{Channel, ChannelContract, validate_contract};
use robonix_atlas::pb::Transport;
use std::path::Path;
use std::time::Duration;
use tokio_stream::StreamExt;

async fn wait_for_trace(control: &str, event: &str) -> Result<()> {
    let trace = Path::new(control).with_extension("grpc-trace");
    let event = format!("\"{event}\"");
    tokio::time::timeout(Duration::from_secs(2), async {
        loop {
            if std::fs::read_to_string(&trace).is_ok_and(|log| log.contains(&event)) {
                break;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await?;
    Ok(())
}

async fn connect<C: ChannelContract>(atlas: &AtlasClient) -> Result<Channel<C>> {
    atlas
        .connect_channel::<C>("rust-channel-test", "grpc-test", C::ID, Transport::Grpc)
        .await
}

#[tokio::test]
async fn grpc_channels() -> Result<()> {
    let atlas = AtlasClient::connect(std::env::var("ROBONIX_TEST_ATLAS")?).await?;
    let control = std::env::var("ROBONIX_TEST_CONTROL")?;
    let configure = |value: &str| {
        let pending = Path::new(&control).with_extension("pending");
        std::fs::write(&pending, value)?;
        std::fs::rename(pending, &control)
    };
    let ch = connect::<ServiceMapGetMode>(&atlas).await?;
    let mut descriptor = atlas
        .clone()
        .query_contract(ServiceMapGetMode::ID)
        .await?
        .unwrap();
    validate_contract::<ServiceMapGetMode>(&descriptor)?;
    descriptor.mode = "rpc_server_stream".to_owned();
    assert!(validate_contract::<ServiceMapGetMode>(&descriptor).is_err());
    descriptor.mode = ServiceMapGetMode::MODE.to_owned();
    descriptor.io_srv_type = "navigation/srv/Navigate".to_owned();
    assert!(validate_contract::<ServiceMapGetMode>(&descriptor).is_err());
    descriptor.io_srv_type = ServiceMapGetMode::IDL.to_owned();
    descriptor.id = "robonix/service/map/another_get_mode".to_owned();
    assert!(validate_contract::<ServiceMapGetMode>(&descriptor).is_err());
    descriptor.id = "robonix/skill/channel_test/driver".to_owned();
    descriptor.io_srv_type = pb::lifecycle::LifecycleDriver::IDL.to_owned();
    validate_contract::<pb::lifecycle::LifecycleDriver>(&descriptor)?;
    descriptor.io_srv_type = ServiceMapGetMode::IDL.to_owned();
    assert!(validate_contract::<pb::lifecycle::LifecycleDriver>(&descriptor).is_err());
    descriptor.io_srv_type = pb::lifecycle::LifecycleDriver::IDL.to_owned();
    descriptor.id = pb::lifecycle::LifecycleDriver::ID.to_owned();
    validate_contract::<pb::lifecycle::LifecycleDriver>(&descriptor)?;
    assert!(
        atlas
            .get_channel::<ServiceNavigationNavigate>(&ch.channel_id)
            .is_err()
    );
    assert_eq!(ch.call(pb::map::GetModeRequest {}).await?.mode, "mapping");
    assert_eq!(ch.call(pb::map::GetModeRequest {}).await?.mode, "mapping");
    assert!(ch.status().await.is_err());
    ch.close().await?;
    assert!(
        atlas
            .get_channel::<ServiceMapGetMode>(&ch.channel_id)?
            .is_none()
    );
    assert!(
        atlas
            .connect_channel::<ServiceMapGetMode>(
                "rust-channel-test",
                "grpc-test",
                ServiceNavigationNavigate::ID,
                Transport::Grpc,
            )
            .await
            .is_err()
    );
    assert!(
        atlas
            .connect_channel::<ServiceMapGetMode>(
                "rust-channel-test",
                "grpc-test",
                ServiceMapGetMode::ID,
                Transport::Mcp,
            )
            .await
            .is_err()
    );

    let ch = connect::<ServiceNavigationNavigate>(&atlas).await?;
    assert!(
        ch.call(pb::navigation::NavigateRequest::default())
            .await?
            .accepted
    );
    assert_eq!(ch.run_id().as_deref(), Some("grpc-run"));
    assert_eq!(ch.status().await?.state, "RUNNING");
    assert!(ch.call(Default::default()).await.is_err());
    assert!(ch.cancel().await?.accepted);
    assert_eq!(ch.status().await?.state, "CANCELED");
    configure(r#"{"run_id": "grpc-next"}"#)?;
    assert!(ch.call(Default::default()).await?.accepted);
    assert_eq!(ch.run_id().as_deref(), Some("grpc-next"));
    ch.close().await?;

    configure(r#"{"reject": true}"#)?;
    let ch = connect::<ServiceNavigationNavigate>(&atlas).await?;
    assert!(!ch.call(Default::default()).await?.accepted);
    assert!(ch.is_terminal());
    ch.close().await?;
    configure(r#"{"run_id": ""}"#)?;
    let ch = connect::<ServiceNavigationNavigate>(&atlas).await?;
    ch.call(Default::default()).await?;
    assert_eq!(ch.run_id().as_deref(), Some(""));
    assert!(ch.cancel().await?.accepted);
    assert_eq!(ch.status().await?.state, "CANCELED");
    ch.close().await?;

    configure(r#"{"ignore_cancel": true}"#)?;
    let ch = connect::<ServiceNavigationNavigate>(&atlas).await?;
    ch.call(Default::default()).await?;
    assert!(
        ch.close_with_timeout(Duration::from_millis(100))
            .await
            .is_err()
    );
    assert!(!ch.is_closed());
    let ch = atlas
        .clone()
        .get_channel::<ServiceNavigationNavigate>(&ch.channel_id)?
        .unwrap();
    configure(r#"{"status_state": "INVALID"}"#)?;
    assert!(ch.status().await.is_err());
    assert!(!ch.is_terminal());
    configure(r#"{"status_error": true}"#)?;
    assert!(ch.status().await.is_err());
    assert!(!ch.is_terminal());
    configure(r#"{"finish": true}"#)?;
    assert_eq!(ch.status().await?.state, "SUCCEEDED");
    ch.close().await?;
    configure("{}")?;

    let ch = connect::<ServiceSpeechTtsStream>(&atlas).await?;
    let mut responses = ch
        .call(pb::tts::SynthesizeStreamRequest {
            text: "hello".to_owned(),
            ..Default::default()
        })
        .await?;
    let mut count = 0;
    while let Some(response) = responses.next().await {
        let chunk = response?.chunk.unwrap();
        assert_eq!(chunk.sequence, count);
        assert_eq!(chunk.data, [1, 2]);
        count += 1;
    }
    assert_eq!(count, 3);
    ch.close().await?;

    let chunks = || {
        tokio_stream::iter([4, 7].map(|sequence| AudioChunk {
            sequence,
            ..Default::default()
        }))
    };
    let ch = connect::<ServiceSpeechWakeWord>(&atlas).await?;
    let response = ch.call(Box::pin(chunks())).await?;
    assert_eq!(response.keyword, "[4, 7]");
    configure(r#"{"early_return": true}"#)?;
    let early = ch
        .call(Box::pin(chunks().chain(tokio_stream::pending())))
        .await?;
    assert_eq!(early.keyword, "early");
    configure("{}")?;
    assert_eq!(ch.call(Box::pin(chunks())).await?.keyword, "[4, 7]");
    ch.close().await?;
    let ch = connect::<ServiceSpeechAsrStream>(&atlas).await?;
    let asr_chunks = || chunks().map(|chunk| AsrAudioChunk { chunk: Some(chunk) });
    let mut responses = ch.call(Box::pin(asr_chunks())).await?;
    assert_eq!(responses.next().await.unwrap()?.text, "4");
    assert_eq!(responses.next().await.unwrap()?.text, "7");
    assert!(responses.next().await.is_none());
    configure(r#"{"early_return": true}"#)?;
    let mut early = ch
        .call(Box::pin(asr_chunks().chain(tokio_stream::pending())))
        .await?;
    assert_eq!(early.next().await.unwrap()?.text, "4");
    assert!(early.next().await.is_none());
    configure("{}")?;
    let mut reused = ch.call(Box::pin(asr_chunks())).await?;
    assert_eq!(reused.next().await.unwrap()?.text, "4");
    assert_eq!(reused.next().await.unwrap()?.text, "7");
    assert!(reused.next().await.is_none());
    ch.close().await?;

    let ch = connect::<PrimitiveAudioMic>(&atlas).await?;
    drop(ch.call(()).await?);
    ch.close().await?;
    let ch = connect::<PrimitiveAudioSpeaker>(&atlas).await?;
    ch.call(Box::pin(chunks())).await?;
    ch.close().await?;

    configure(r#"{"stream_count": 40}"#)?;
    let ch = connect::<PrimitiveAudioMic>(&atlas).await?;
    let responses = ch.call(()).await?;
    ch.close().await?;
    drop(responses);
    assert!(ch.is_closed());

    configure(r#"{"endless_stream": "idle"}"#)?;
    let ch = connect::<PrimitiveAudioMic>(&atlas).await?;
    let mut metadata = tonic::metadata::MetadataMap::new();
    metadata.insert("x-robonix-barge-in", "true".parse()?);
    let mut responses = ch.call_with_metadata((), metadata).await?;
    let overlap = ch
        .call(())
        .await
        .err()
        .expect("a second stream must be rejected");
    assert!(overlap.to_string().contains("active call"));
    let parallel = connect::<PrimitiveAudioMic>(&atlas).await?;
    let mut other = parallel.call(()).await?;
    assert!(other.next().await.transpose()?.is_some());
    drop(other);
    assert!(responses.next().await.transpose()?.is_some());
    wait_for_trace(&control, "MicStarted:idle:true").await?;
    ch.close_with_timeout(Duration::from_secs(1)).await?;
    assert!(responses.next().await.is_none());
    wait_for_trace(&control, "MicCanceled:idle").await?;
    parallel.close().await?;
    assert!(
        atlas
            .get_channel::<PrimitiveAudioMic>(&ch.channel_id)?
            .is_none()
    );

    configure(r#"{"endless_stream": "full"}"#)?;
    let ch = connect::<PrimitiveAudioMic>(&atlas).await?;
    let responses = ch.call(()).await?;
    wait_for_trace(&control, "MicSentPastBuffer").await?;
    ch.close_with_timeout(Duration::from_secs(1)).await?;
    drop(responses);
    wait_for_trace(&control, "MicCanceled:full").await?;

    configure(r#"{"endless_stream": "no_headers"}"#)?;
    let ch = connect::<PrimitiveAudioMic>(&atlas).await?;
    let caller = ch.clone();
    let opening = tokio::spawn(async move { caller.call(()).await });
    wait_for_trace(&control, "MicStarted:no_headers:").await?;
    ch.close_with_timeout(Duration::from_secs(1)).await?;
    assert!(opening.await?.is_err());
    wait_for_trace(&control, "MicCanceled:no_headers").await?;

    configure(r#"{"endless_stream": "idle"}"#)?;
    let ch = connect::<ServiceSpeechTtsStream>(&atlas).await?;
    let mut responses = ch.call(Default::default()).await?;
    assert!(responses.next().await.transpose()?.is_some());
    ch.close_with_timeout(Duration::from_secs(1)).await?;
    assert!(responses.next().await.is_none());
    wait_for_trace(&control, "SynthesizeStreamCanceled:idle").await?;
    assert!(ch.is_closed());

    configure(r#"{"endless_stream": "idle"}"#)?;
    let ch = connect::<ServiceSpeechAsrStream>(&atlas).await?;
    let (producer, input) = tokio::sync::mpsc::channel(1);
    producer
        .send(AsrAudioChunk {
            chunk: Some(AudioChunk::default()),
        })
        .await?;
    let mut dropped = ch
        .call(Box::pin(tokio_stream::wrappers::ReceiverStream::new(input)))
        .await?;
    assert!(dropped.next().await.transpose()?.is_some());
    let input = tokio_stream::once(AsrAudioChunk {
        chunk: Some(AudioChunk::default()),
    })
    .chain(tokio_stream::pending());
    let parallel = connect::<ServiceSpeechAsrStream>(&atlas).await?;
    let mut responses = parallel.call(Box::pin(input)).await?;
    assert!(responses.next().await.transpose()?.is_some());
    drop(dropped);
    tokio::time::timeout(Duration::from_secs(1), producer.closed()).await?;
    ch.close().await?;
    assert!(!parallel.is_terminal());
    parallel.close_with_timeout(Duration::from_secs(1)).await?;
    assert!(responses.next().await.is_none());
    wait_for_trace(&control, "RecognizeStreamCanceled").await?;
    assert!(parallel.is_closed());

    configure(r#"{"grpc_error": true}"#)?;
    let ch = connect::<ServiceMapGetMode>(&atlas).await?;
    assert!(ch.call(Default::default()).await.is_err());
    assert!(!ch.is_terminal());
    ch.close_with_timeout(Duration::from_secs(1)).await?;
    assert!(ch.is_closed());

    configure(r#"{"block_unary": true}"#)?;
    let ch = connect::<ServiceMapGetMode>(&atlas).await?;
    let caller = ch.clone();
    let waiter = tokio::spawn(async move { caller.call(Default::default()).await });
    wait_for_trace(&control, "GetModeWaiting").await?;
    waiter.abort();
    assert!(waiter.await.unwrap_err().is_cancelled());
    assert!(
        tokio::time::timeout(Duration::from_secs(1), ch.call(Default::default()))
            .await?
            .unwrap_err()
            .to_string()
            .contains("active call")
    );
    configure("{}")?;
    let parallel = connect::<ServiceMapGetMode>(&atlas).await?;
    assert_eq!(parallel.call(Default::default()).await?.mode, "mapping");
    parallel.close().await?;
    assert!(
        atlas
            .clone()
            .get_channel::<ServiceMapGetMode>(&ch.channel_id)?
            .is_some()
    );
    ch.close_with_timeout(Duration::from_secs(1)).await?;
    wait_for_trace(&control, "GetModeCanceled").await?;
    assert!(ch.is_closed());

    let listener = std::net::TcpListener::bind("127.0.0.1:0")?;
    let endpoint = listener.local_addr()?.to_string();
    let mut registration = atlas.clone();
    registration
        .register_service("grpc-bad-binding", "robonix/service/map", "")
        .await?;
    registration
        .declare_capability(
            "grpc-bad-binding",
            ServiceMapGetMode::ID,
            Transport::Grpc,
            &endpoint,
            robonix_atlas::client::grpc_params(
                "robonix_contracts.proto",
                "wrong.Service",
                "GetMode",
            ),
        )
        .await?;
    let error = atlas
        .connect_channel::<ServiceMapGetMode>(
            "rust-channel-test",
            "grpc-bad-binding",
            ServiceMapGetMode::ID,
            Transport::Grpc,
        )
        .await
        .err()
        .unwrap();
    assert!(format!("{error:#}").contains("gRPC service does not match channel binding"));
    registration.unregister("grpc-bad-binding").await?;
    Ok(())
}
