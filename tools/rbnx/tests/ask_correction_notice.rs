// SPDX-License-Identifier: MulanPSL-2.0

use robonix_atlas::client::{AtlasClient, grpc_params};
use robonix_atlas::contract_registry::ContractRegistry;
use robonix_atlas::pb::{Transport, atlas_server::AtlasServer};
use robonix_atlas::service::{AtlasRegistry, AtlasService};
use robonix_liaison::pb::contracts::robonix_system_pilot_server::{
    RobonixSystemPilot, RobonixSystemPilotServer,
};
use robonix_liaison::pb::pilot::{PilotEvent, Task};
use std::sync::Arc;
use std::time::Duration;
use tokio::net::TcpListener;
use tokio_stream::wrappers::TcpListenerStream;
use tonic::{Request, Response, Status};

const ANSWER: &str = "Here is the answer.";
const NARRATION: &str = "Reading the notes.";
const NOTICE: &str = "Correction candidate living_room: /rules/living_room.yaml";

struct StubPilot(tokio::sync::mpsc::UnboundedSender<String>);

#[tonic::async_trait]
impl RobonixSystemPilot for StubPilot {
    type SubmitTaskStream = tokio_stream::Iter<std::vec::IntoIter<Result<PilotEvent, Status>>>;

    async fn submit_task(
        &self,
        request: Request<Task>,
    ) -> Result<Response<Self::SubmitTaskStream>, Status> {
        let task = request.into_inner();
        if task.text.is_empty() {
            let context: serde_json::Value = serde_json::from_str(&task.context_json).unwrap();
            assert_eq!(context["correction_notice_ack"], serde_json::json!(["p1"]));
            self.0.send(task.session_id).unwrap();
            return Ok(Response::new(tokio_stream::iter(vec![])));
        }
        let mut events = Vec::new();
        if matches!(task.text.as_str(), "narrate" | "repeated") {
            events.push(Ok(PilotEvent {
                session_id: task.session_id.clone(),
                text_chunk: NARRATION.into(),
                ..Default::default()
            }));
        }
        let answer = if task.text == "repeated" {
            NARRATION
        } else {
            ANSWER
        };
        events.push(Ok(PilotEvent {
            event_kind: 4,
            session_id: task.session_id,
            final_text: format!("{answer}\n\n{NOTICE}"),
            correction_notice_ids: vec!["p1".into()],
            ..Default::default()
        }));
        Ok(Response::new(tokio_stream::iter(events)))
    }
}

#[tokio::test]
#[cfg_attr(
    not(target_os = "linux"),
    ignore = "real Atlas registration requires Linux Chronos clocks"
)]
async fn ask_prints_the_final_answer_and_candidate_notice_once() {
    let atlas_listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let atlas_addr = atlas_listener.local_addr().unwrap();
    let contracts = ContractRegistry::load_from_capabilities_dir(
        &std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../capabilities/system"),
    )
    .unwrap();
    tokio::spawn(
        tonic::transport::Server::builder()
            .add_service(AtlasServer::new(AtlasService::new(Arc::new(
                AtlasRegistry::with_contracts(contracts),
            ))))
            .serve_with_incoming(TcpListenerStream::new(atlas_listener)),
    );
    let pilot_listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let pilot_addr = pilot_listener.local_addr().unwrap();
    let (ack, mut received) = tokio::sync::mpsc::unbounded_channel();
    tokio::spawn(
        tonic::transport::Server::builder()
            .add_service(RobonixSystemPilotServer::new(StubPilot(ack)))
            .serve_with_incoming(TcpListenerStream::new(pilot_listener)),
    );

    let mut atlas = AtlasClient::connect(format!("http://{atlas_addr}"))
        .await
        .unwrap();
    let contract = "robonix/system/pilot";
    atlas.register_service("pilot", contract, "").await.unwrap();
    atlas
        .declare_capability(
            "pilot",
            contract,
            Transport::Grpc,
            &pilot_addr.to_string(),
            grpc_params(
                "pilot.proto",
                "robonix.contracts.RobonixSystemPilot",
                "/robonix.contracts.RobonixSystemPilot/SubmitTask",
            ),
        )
        .await
        .unwrap();

    let home = tempfile::tempdir().unwrap();
    for (prompt, expected) in [
        ("no narration", vec![ANSWER, NOTICE]),
        ("narrate", vec![NARRATION, ANSWER, NOTICE]),
        ("repeated", vec![NARRATION, NOTICE]),
    ] {
        let mut cmd = tokio::process::Command::new(env!("CARGO_BIN_EXE_rbnx"));
        cmd.args([
            "ask",
            "--server",
            &atlas_addr.to_string(),
            "--session",
            prompt,
            prompt,
        ])
        .env("ROBONIX_HOME", home.path())
        .kill_on_drop(true);
        let result = tokio::time::timeout(Duration::from_secs(15), cmd.output())
            .await
            .unwrap()
            .unwrap();
        assert!(
            result.status.success(),
            "{}",
            String::from_utf8_lossy(&result.stderr)
        );
        let stdout = String::from_utf8(result.stdout).unwrap();
        let lines: Vec<_> = stdout
            .lines()
            .filter(|line| !line.is_empty())
            .map(|line| line.strip_prefix("[agent] ").unwrap_or(line))
            .collect();
        assert_eq!(lines, expected);
        assert_eq!(received.try_recv().unwrap(), prompt);
    }
}
