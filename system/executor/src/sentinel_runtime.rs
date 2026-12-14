// SPDX-License-Identifier: MulanPSL-2.0
//! Resolve the plan caller through Keystone and open a Sentinel stream per capability call.

use crate::dispatch::async_poll::AsyncPoll;
use crate::pb::contracts::robonix_system_sentinel_check_call_client::RobonixSystemSentinelCheckCallClient;
use crate::pb::keystone::{GetProfileRequest, SystemKeystoneGetProfile};
use crate::pb::pilot::{CapabilityCall, CapabilityCallResult};
use crate::pb::sentinel::{
    CheckCallDecision, CheckCallInput, check_call_decision::CheckCallDecisionEnum as Effect,
    check_call_input::CheckCallInputEnum as Timing, dispatch_state::DispatchStateEnum,
};
use anyhow::{Context, Result, bail, ensure};
use robonix_atlas::client::AtlasClient;
use robonix_atlas::client::channel::{Channel, ChannelContract};
use robonix_atlas::pb::Transport;
use robonix_scribe::warn;
use std::time::{Duration, SystemTime, UNIX_EPOCH};
use tokio::sync::{mpsc, oneshot};
use tokio::time::timeout;
use tokio_stream::wrappers::ReceiverStream;
use tonic::{Status, Streaming};

const CHECK_TIMEOUT: Duration = Duration::from_secs(5);
const ATLAS_CONTROL_TIMEOUT: Duration = Duration::from_millis(250);
const ADMIN_RPC_TIMEOUT: Duration = Duration::from_secs(2);

/// Identity Keystone authenticated when the plan was admitted.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SentinelIdentity {
    /// Whether Keystone authenticated the caller.
    pub known: bool,
    /// Stable account ID, empty for an anonymous caller.
    pub user_id: String,
    /// Account roles at authentication time.
    pub roles: Vec<String>,
}

impl SentinelIdentity {
    pub fn is_admin(&self) -> bool {
        self.known && self.roles.iter().any(|role| role == "admin")
    }
}

pub(crate) async fn resolve_session_identity(
    atlas: &AtlasClient,
    consumer_id: &str,
    token: &str,
) -> Result<SentinelIdentity, Status> {
    if token.is_empty() {
        return Err(Status::unauthenticated("login session is required"));
    }
    let provider_id =
        std::env::var("ROBONIX_KEYSTONE_PROVIDER_ID").unwrap_or_else(|_| "keystone".into());
    let channel = tokio::time::timeout(
        ATLAS_CONTROL_TIMEOUT,
        atlas.connect_channel::<SystemKeystoneGetProfile>(
            consumer_id,
            &provider_id,
            SystemKeystoneGetProfile::ID,
            Transport::Grpc,
        ),
    )
    .await
    .map_err(|_| Status::deadline_exceeded("resolve Keystone timed out"))?
    .map_err(|error| Status::unavailable(format!("resolve Keystone: {error:#}")))?;
    let response = call_bounded(
        channel,
        GetProfileRequest {
            session_token: token.to_owned(),
        },
        ADMIN_RPC_TIMEOUT,
    )
    .await;
    let user = response
        .map_err(|error| {
            if error.is::<tokio::time::error::Elapsed>() {
                return Status::deadline_exceeded("Keystone profile lookup timed out");
            }
            error.downcast::<Status>().unwrap_or_else(|error| {
                Status::unavailable(format!("Keystone profile lookup failed: {error:#}"))
            })
        })?
        .user
        .filter(|user| !user.user_id.is_empty())
        .ok_or_else(|| Status::internal("Keystone returned an empty profile"))?;
    Ok(SentinelIdentity {
        known: true,
        user_id: user.user_id,
        roles: user.roles,
    })
}

async fn call_bounded<C: ChannelContract>(
    channel: Channel<C>,
    request: C::Input,
    timeout: Duration,
) -> Result<C::Output> {
    // A dropped policy request must still release its Channel.
    tokio::spawn(async move {
        let response = tokio::time::timeout(timeout, channel.call(request)).await;
        let id = &channel.channel_id;
        match tokio::time::timeout(ATLAS_CONTROL_TIMEOUT, channel.close()).await {
            Ok(Ok(())) => {}
            Ok(Err(error)) => warn!("[sentinel] close Atlas channel '{id}' failed: {error:#}"),
            Err(_) => warn!("[sentinel] close Atlas channel '{id}' is still pending"),
        }
        response?
    })
    .await?
}

pub(crate) async fn disconnect_bounded(atlas: &mut AtlasClient, channel_id: &str) {
    match timeout(
        ATLAS_CONTROL_TIMEOUT,
        atlas.disconnect_capability(channel_id),
    )
    .await
    {
        Ok(Ok(_)) => {}
        Ok(Err(error)) => warn!("disconnect Atlas channel '{channel_id}' failed: {error:#}"),
        Err(_) => warn!("disconnect Atlas channel '{channel_id}' timed out"),
    }
}

/// The channel is shared across calls. Each invocation owns its own stream.
#[derive(Clone)]
pub struct SentinelClient {
    /// Generated gRPC binding for the selected Sentinel.
    client: RobonixSystemSentinelCheckCallClient<tonic::transport::Channel>,
}

/// An allowed invocation for which Sentinel requested follow-up events.
pub struct Checks {
    /// Distinguishes repeated executions of the same plan node.
    id: String,
    /// Sends the start and completion notifications without waiting on the reader.
    input: mpsc::Sender<CheckCallInput>,
    /// Decisions for this invocation only.
    decisions: Streaming<CheckCallDecision>,
    /// None for calls that only require completion notification.
    max_silence: Option<Duration>,
}

impl SentinelClient {
    pub fn new(channel: tonic::transport::Channel) -> Self {
        Self {
            client: RobonixSystemSentinelCheckCallClient::new(channel),
        }
    }

    async fn open(&self, input: CheckCallInput) -> Result<Checks> {
        let id = input.execution_id.clone();
        let (tx, rx) = mpsc::channel(3);
        tx.try_send(input)?;
        let decisions = self
            .client
            .clone()
            .check_call(ReceiverStream::new(rx))
            .await?
            .into_inner();
        Ok(Checks {
            id,
            input: tx,
            decisions,
            max_silence: None,
        })
    }

    pub async fn on_arrival(
        &self,
        plan_id: &str,
        call: &CapabilityCall,
        identity: &SentinelIdentity,
        detail: &mut String,
    ) -> Result<Option<Checks>> {
        let input = CheckCallInput {
            execution_id: uuid::Uuid::new_v4().to_string(),
            timing: Timing::Before as u32,
            plan_id: plan_id.to_owned(),
            call: Some(call.clone()),
            identity_known: identity.known,
            user_id: identity.user_id.clone(),
            roles: identity.roles.clone(),
            ..Default::default()
        };
        let (mut checks, decision) = timeout(CHECK_TIMEOUT, async {
            let mut checks = self.open(input).await?;
            let decision = read_decision(&mut checks.decisions, &checks.id).await?;
            Ok::<_, anyhow::Error>((checks, decision))
        })
        .await
        .context("Sentinel BEFORE timed out")??;
        ensure!(
            decision.timing == Timing::Before as u32,
            "expected Sentinel BEFORE"
        );
        *detail = decision.messages.join("\n");
        if decision.effect == Effect::Deny as u32 {
            let rules = decision.rule_ids.join(", ");
            bail!("Sentinel denied capability call by rule '{rules}': {detail}");
        }
        ensure!(
            decision.effect == Effect::Allow as u32,
            "invalid Sentinel BEFORE decision"
        );
        if decision.while_check {
            ensure!(
                decision.after_check && decision.max_silence_ms > 0,
                "invalid Sentinel monitoring settings"
            );
            checks.max_silence = Some(Duration::from_millis(decision.max_silence_ms.into()));
        }
        Ok(decision.after_check.then_some(checks))
    }
}

async fn read_decision(
    stream: &mut Streaming<CheckCallDecision>,
    id: &str,
) -> Result<CheckCallDecision> {
    let decision = stream
        .message()
        .await?
        .context("Sentinel stream ended early")?;
    ensure!(
        decision.execution_id == id,
        "Sentinel execution_id mismatch"
    );
    Ok(decision)
}

fn while_stop(decision: &CheckCallDecision) -> Result<Option<String>> {
    match Effect::try_from(decision.effect as i32) {
        Ok(Effect::Allow) => Ok(None),
        Ok(Effect::Stop) => Ok(Some(decision.messages.join("\n"))),
        _ => bail!("invalid Sentinel WHILE decision"),
    }
}

impl Checks {
    pub async fn on_execution(&mut self, detail: &mut String) -> Result<()> {
        let Some(limit) = self.max_silence else {
            return std::future::pending().await;
        };
        self.input.try_send(CheckCallInput {
            execution_id: self.id.clone(),
            timing: Timing::While as u32,
            started_at_ns: SystemTime::now()
                .duration_since(UNIX_EPOCH)?
                .as_nanos()
                .try_into()?,
            ..Default::default()
        })?;
        loop {
            let decision = timeout(limit, read_decision(&mut self.decisions, &self.id))
                .await
                .context("Sentinel WHILE timed out")??;
            ensure!(
                decision.timing == Timing::While as u32,
                "expected Sentinel WHILE"
            );
            if !decision.messages.is_empty() {
                *detail = decision.messages.join("\n");
            }
            if let Some(reason) = while_stop(&decision)? {
                bail!("Sentinel requested STOP: {reason}");
            }
        }
    }

    pub async fn on_complete(
        self,
        client: &SentinelClient,
        result: &CapabilityCallResult,
        state: u32,
        mut dispatch_state: DispatchStateEnum,
        poll: Option<AsyncPoll>,
        stop: oneshot::Sender<String>,
    ) -> Option<String> {
        if dispatch_state == DispatchStateEnum::TerminationUnconfirmed
            && poll.as_ref().is_some_and(|p| p.channel.is_terminal())
        {
            dispatch_state = DispatchStateEnum::TerminationConfirmed;
        }
        let input = CheckCallInput {
            execution_id: self.id.clone(),
            timing: Timing::After as u32,
            state,
            result: Some(result.clone()),
            dispatch_state: dispatch_state as u32,
            ..Default::default()
        };
        let outcome = timeout(CHECK_TIMEOUT, async {
            if self.input.try_send(input.clone()).is_err() {
                return client.open(input.clone()).await?.finish(None).await;
            }
            self.finish(Some(stop)).await
        })
        .await
        .context("Sentinel AFTER timed out")
        .and_then(|r| r);
        let detail = match outcome {
            Ok(messages) => (!messages.is_empty()).then(|| messages.join("\n")),
            Err(error) => {
                warn!(
                    "Sentinel AFTER failed for {}: {error:#}",
                    input.execution_id
                );
                Some(format!("Sentinel AFTER failed: {error}"))
            }
        };
        if let Some(poll) = poll.filter(|p| {
            dispatch_state == DispatchStateEnum::TerminationUnconfirmed
                && p.channel.is_async()
                && p.channel.run_id().is_some_and(|id| !id.is_empty())
        }) {
            let client = client.clone();
            tokio::spawn(async move {
                if let Err(error) = confirm_termination(&client, poll, input).await {
                    warn!("Sentinel termination confirmation failed: {error:#}");
                }
            });
        }
        detail
    }

    async fn finish(mut self, mut stop: Option<oneshot::Sender<String>>) -> Result<Vec<String>> {
        drop(self.input);
        loop {
            let reply = read_decision(&mut self.decisions, &self.id).await?;
            // Cancel parallel work immediately, even if the AFTER reply is delayed.
            if reply.timing == Timing::While as u32 && self.max_silence.is_some() {
                if let Some(reason) = while_stop(&reply)?
                    && let Some(tx) = stop.take()
                {
                    let _ = tx.send(reason);
                }
                continue;
            }
            ensure!(
                reply.timing == Timing::After as u32 && reply.effect == Effect::Unspecified as u32,
                "expected Sentinel AFTER acknowledgement"
            );
            return Ok(reply.messages);
        }
    }
}

/// Local failure can precede the provider's terminal status. The Atlas channel
/// retains its execution slot until confirmation, bounding outstanding polls.
async fn confirm_termination(
    client: &SentinelClient,
    mut poll: AsyncPoll,
    mut input: CheckCallInput,
) -> Result<()> {
    let mut delay = Duration::from_secs(2);
    while !poll.channel.is_terminal() {
        tokio::time::sleep(delay).await;
        if !poll.channel.is_terminal()
            && let Err(error) = poll.status().await
        {
            warn!(
                "Sentinel awaiting termination of {}: {error:#}",
                input.execution_id
            );
        }
        delay = (delay * 2).min(Duration::from_secs(30));
    }
    if let Err(error) = poll.channel.close().await {
        warn!("Sentinel channel cleanup failed: {error:#}");
    }
    input.dispatch_state = DispatchStateEnum::TerminationConfirmed as u32;
    timeout(CHECK_TIMEOUT, async {
        client.open(input).await?.finish(None).await
    })
    .await??;
    Ok(())
}

#[cfg(test)]
pub(crate) fn test_client() -> SentinelClient {
    use crate::pb::contracts::robonix_system_sentinel_check_call_server::{
        RobonixSystemSentinelCheckCall, RobonixSystemSentinelCheckCallServer,
    };
    use tonic::{Request, Response};

    /// Exercise the actual client and reject cancellation of the protected plan.
    struct TestSentinel;

    #[tonic::async_trait]
    impl RobonixSystemSentinelCheckCall for TestSentinel {
        type CheckCallStream = tokio_stream::Once<Result<CheckCallDecision, Status>>;

        async fn check_call(
            &self,
            request: Request<Streaming<CheckCallInput>>,
        ) -> Result<Response<Self::CheckCallStream>, Status> {
            let input = request.into_inner().message().await?.unwrap();
            let call = input.call.unwrap();
            let mut decision = CheckCallDecision {
                execution_id: input.execution_id,
                timing: input.timing,
                effect: Effect::Allow as u32,
                ..Default::default()
            };
            if call.contract_id == "robonix/system/executor/builtin/cancel_plan"
                && serde_json::from_str::<serde_json::Value>(&call.args_json).unwrap()["plan_id"]
                    == "protected"
            {
                decision.effect = Effect::Deny as u32;
                decision.rule_ids.push("protect-plan".into());
                decision.messages.push("matched protected plan".into());
            }
            Ok(Response::new(tokio_stream::once(Ok(decision))))
        }
    }
    let listener =
        tonic::transport::server::TcpIncoming::bind("127.0.0.1:0".parse().unwrap()).unwrap();
    let endpoint = format!("http://{}", listener.local_addr().unwrap());
    tokio::spawn(
        tonic::transport::Server::builder()
            .add_service(RobonixSystemSentinelCheckCallServer::new(TestSentinel))
            .serve_with_incoming(listener),
    );
    SentinelClient::new(
        tonic::transport::Endpoint::from_shared(endpoint)
            .unwrap()
            .connect_lazy(),
    )
}
