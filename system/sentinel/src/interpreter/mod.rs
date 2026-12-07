// SPDX-License-Identifier: MulanPSL-2.0

//! SRDL interpretation and enforcement decisions.

pub mod adapter;
pub mod enforcer;
pub mod evaluator;
mod exclusion;
mod logging;
pub mod trigger_matcher;
pub mod type_checker;

use std::{
    sync::{
        Arc,
        atomic::{AtomicU64, Ordering},
    },
    time::Duration,
};

use futures::{Stream, StreamExt, stream};
use tokio::{
    sync::{Semaphore, mpsc, watch},
    time::Instant,
};

use robonix_atlas::client::AtlasClient;
use robonix_scribe::Level;
use serde_json::Value;

use self::{
    adapter::{
        InputAdapter,
        strategy::{Strategies, StrategyConfig},
    },
    enforcer::{Effect, EnforcementBuilder, EnforcementResult, Enforcer, HookRuntime},
    evaluator::RuleEvaluator,
    exclusion::ExclusionChecker,
    trigger_matcher::TriggerMatcher,
    type_checker::{TypeChecker, TypeError},
};
use crate::srdl::{self, ast::TriggerTiming};

static NEXT_CHECK_ID: AtomicU64 = AtomicU64::new(1);

/// Trusted invocation data for SRDL rule evaluation, exclusions, and enforcement.
#[derive(Clone, Copy)]
pub struct CheckContext<'a> {
    /// Plan containing the capability invocation.
    pub plan_id: &'a str,
    /// Call identity used for cancellation and feedback correlation.
    pub call_id: &'a str,
    /// Contract whose requirements are being checked.
    pub capability: &'a str,
    /// Atlas consumer used for acquiring rule inputs.
    pub consumer_id: &'a str,
    /// Immutable arguments and verified identity supplied by the embedding runtime.
    pub values: &'a Value,
}

impl CheckContext<'_> {
    /// Write a final denial or stop directly to Scribe, even when the diagnostic queue is full.
    pub fn warn_decision(
        &self,
        timing: TriggerTiming,
        effect: Effect,
        check_id: Option<u64>,
        messages: &[String],
        failures: &[String],
    ) {
        let identity = &self.values["identity"];
        let user_id = if identity["known"] == true {
            &identity["user_id"]
        } else {
            &Value::Null
        };
        let id = check_id
            .map(|id| format!("check_id={id} "))
            .unwrap_or_default();
        robonix_scribe::warn!(
            "[sentinel] {id}decision={effect:?} timing={timing:?} plan_id={:?} call_id={:?} capability={:?} user_id={user_id} messages={messages:?} failures={failures:?}",
            self.plan_id,
            self.call_id,
            self.capability
        );
    }
}

/// A rule or strategy configuration failure that prevents executable checks.
#[derive(Debug, thiserror::Error)]
pub enum LoadError {
    #[error(transparent)]
    Parse(#[from] srdl::Error),
    #[error(transparent)]
    Type(#[from] TypeError),
    #[error("strategy initialization failed: {0:#}")]
    Strategy(#[from] anyhow::Error),
}

/// Interprets an immutable, statically checked SRDL program for capability-call decisions.
pub struct SrdlInterpreter {
    /// Submission channel and capacity shared with the RuleEvaluator worker.
    evaluator: (mpsc::Sender<evaluator::Check>, Arc<Semaphore>),
    /// Capability lifetime restrictions, independent of the rule pool.
    exclusions: ExclusionChecker,
    /// Bound built-ins executed in the submitting task after the pool finishes evaluation.
    enforcer: Enforcer,
    /// Parsed triggers shared with the evaluator for invocation-local scheduling.
    program: Arc<srdl::ast::Program>,
}

impl SrdlInterpreter {
    /// Parse and check the entire source before any provider discovery or acquisition.
    /// Requires an active Tokio runtime to start the pool worker during construction.
    pub fn load(
        source: &str,
        client: AtlasClient,
        strategy_config: StrategyConfig,
    ) -> Result<Self, LoadError> {
        Self::load_using(source, client, || Strategies::initialize(strategy_config))
    }

    /// Load SRDL with strategy implementations supplied by the embedding runtime.
    pub fn load_with_strategies(
        source: &str,
        client: AtlasClient,
        strategies: Strategies,
    ) -> Result<Self, LoadError> {
        Self::load_using(source, client, || Ok(strategies))
    }

    fn load_using(
        source: &str,
        client: AtlasClient,
        strategies: impl FnOnce() -> anyhow::Result<Strategies>,
    ) -> Result<Self, LoadError> {
        let program = Arc::new(srdl::parse(source)?);
        TypeChecker::check(&program)?;
        let strategies = strategies()?;
        strategies.validate(&program)?;
        let adapter = InputAdapter::new(client).with_strategies(strategies);
        Ok(Self {
            exclusions: ExclusionChecker::new(&program.excludes),
            evaluator: RuleEvaluator::start(adapter, program.clone()),
            enforcer: Enforcer::new(&program),
            program,
        })
    }

    /// Admit an arriving capability after exclusion and before-rule checks.
    pub async fn on_arrival(
        &self,
        context: CheckContext<'_>,
        runtime: &dyn HookRuntime,
    ) -> EnforcementResult {
        let mut builder = EnforcementBuilder::default();
        // Reserve before asynchronous work can admit a conflicting call.
        let admission = self.exclusions.begin(
            context.plan_id,
            context.call_id,
            context.capability,
            &mut builder,
        );
        if builder.effect() != Effect::Allow {
            return Self::finish_decision(&context, TriggerTiming::Before, None, builder);
        }
        let check_id = self
            .check_matching(&context, runtime, TriggerTiming::Before, &mut builder)
            .await;

        // Corrective calls may have changed admission; commit only the final decision.
        // Commit also releases denied or cancelled reservations explicitly.
        if let Some(id) = admission {
            self.exclusions
                .commit(context.plan_id, context.call_id, id, &mut builder);
        }
        Self::finish_decision(&context, TriggerTiming::Before, check_id, builder)
    }

    /// Whether this invocation has a while trigger, including one targeting `always`.
    pub fn has_while_rules(&self, capability: &str) -> bool {
        self.program
            .triggers
            .iter()
            .any(|trigger| TriggerMatcher::matches(trigger, capability, TriggerTiming::While))
    }

    /// Yield interval checks throughout one capability invocation, ending on stop or cancellation.
    /// Each stream owns its schedule and recovery history; await active hooks before dropping it.
    pub fn on_execution<'a>(
        &'a self,
        context: CheckContext<'a>,
        runtime: &'a dyn HookRuntime,
    ) -> impl Stream<Item = EnforcementResult> + Send + 'a {
        let start = Instant::now();
        let (stopping, _) = watch::channel(None);
        let rules = self
            .program
            .rules
            .iter()
            .enumerate()
            .filter_map(|(index, rule)| {
                let trigger = self.program.triggers.iter().find(|trigger| {
                    TriggerMatcher::matches(trigger, context.capability, TriggerTiming::While)
                        && trigger.rules.contains(&rule.name)
                })?;
                Some(
                    self.while_rule(
                        context,
                        runtime,
                        index,
                        trigger.interval,
                        start,
                        stopping.clone(),
                    )
                    .boxed(),
                )
            });
        stream::select_all(rules)
    }

    fn while_rule<'a>(
        &'a self,
        context: CheckContext<'a>,
        runtime: &'a dyn HookRuntime,
        index: usize,
        interval: Duration,
        start: Instant,
        stopping: watch::Sender<Option<usize>>,
    ) -> impl Stream<Item = EnforcementResult> + Send + 'a {
        stream::unfold(Some((start, false)), move |schedule| {
            let stopping = stopping.clone();
            async move {
                let (next, mut violated) = schedule?;
                let mut stop = stopping.subscribe();
                tokio::select! {
                    biased;
                    _ = stop.wait_for(Option::is_some) => return None,
                    _ = runtime.cancelled() => return None,
                    () = tokio::time::sleep_until(next) => {}
                }
                let timing = TriggerTiming::While;
                let mut builder = EnforcementBuilder::for_while_rule(index, stopping.clone());
                let check_id = tokio::select! {
                    biased;
                    _ = stop.wait_for(Option::is_some) => return None,
                    id = self.evaluate(&context, runtime, timing, vec![index], &mut violated, &mut builder) => id?,
                };
                if runtime.execution_completed() {
                    return None;
                }
                // A dispatched hook must finish its admission and channel cleanup.
                runtime.execute(&mut builder, timing).await;
                if runtime.execution_completed() {
                    return None;
                }
                let now = Instant::now();
                let elapsed = now.duration_since(next);
                let remainder = Duration::from_nanos_u128(elapsed.as_nanos() % interval.as_nanos());
                let next = now.checked_add(interval - remainder);
                if next.is_none() && stopping.borrow().is_none() {
                    builder.error(
                        evaluator::Error::Pool("Sentinel while interval cannot be represented"),
                        timing,
                    );
                    runtime.stop().await;
                }
                let schedule = match *stopping.borrow() {
                    Some(owner) if owner != index => return None,
                    Some(_) => None,
                    None => next.map(|next| (next, violated)),
                };
                let decision = Self::finish_decision(&context, timing, Some(check_id), builder);
                Some((decision, schedule))
            }
        })
    }

    /// Bind a remote execution to its exclusion before dispatching it to the provider.
    pub fn track_channel(
        &self,
        plan_id: &str,
        call_id: &str,
        id: u64,
        channel: &robonix_atlas::client::channel::Channel,
    ) {
        self.exclusions.track_channel(plan_id, call_id, id, channel);
    }

    /// Finish admissions owned by a failed task, including its corrective calls.
    pub fn release_failed_task(&self, plan_id: &str, task: tokio::task::Id) {
        self.exclusions.finish_task(plan_id, task);
    }

    /// Finish local execution and check after rules only on success.
    pub async fn on_complete(
        &self,
        context: CheckContext<'_>,
        runtime: &dyn HookRuntime,
        admission_id: Option<u64>,
        succeeded: bool,
    ) -> EnforcementResult {
        if let Some(id) = admission_id {
            self.exclusions.finish(context.plan_id, context.call_id, id);
        }
        if !succeeded {
            return EnforcementBuilder::default().finish();
        }
        let mut builder = EnforcementBuilder::default();
        let check_id = self
            .check_matching(&context, runtime, TriggerTiming::After, &mut builder)
            .await;
        Self::finish_decision(&context, TriggerTiming::After, check_id, builder)
    }

    async fn check_matching(
        &self,
        context: &CheckContext<'_>,
        runtime: &dyn HookRuntime,
        timing: TriggerTiming,
        builder: &mut EnforcementBuilder,
    ) -> Option<u64> {
        let rules = TriggerMatcher::match_indices(&self.program, context.capability, timing);
        if rules.is_empty() {
            return None;
        }
        let check_id = self
            .evaluate(context, runtime, timing, rules, &mut false, builder)
            .await;
        runtime.execute(builder, timing).await;
        check_id
    }

    /// Acquire and enforce predicates, leaving corrective calls and admission to the caller.
    async fn evaluate(
        &self,
        context: &CheckContext<'_>,
        runtime: &dyn HookRuntime,
        timing: TriggerTiming,
        rules: Vec<usize>,
        violated: &mut bool,
        builder: &mut EnforcementBuilder,
    ) -> Option<u64> {
        let check_id = NEXT_CHECK_ID.fetch_add(1, Ordering::Relaxed);
        logging::log(
            Level::Debug,
            format!(
                "[sentinel] check_id={check_id} plan_id={:?} call_id={:?} timing={timing:?} capability={:?} consumer={:?} triggered_rules={:?}",
                context.plan_id,
                context.call_id,
                context.capability,
                context.consumer_id,
                rules
                    .iter()
                    .map(|index| self.program.rules[*index].name.0.as_str())
                    .collect::<Vec<_>>()
            ),
        );
        let evaluated = tokio::select! {
            biased;
            _ = runtime.cancelled() => {
                if timing == TriggerTiming::While {
                    return None;
                }
                Err(evaluator::Error::Pool("Sentinel check cancelled"))
            }
            result = RuleEvaluator::check(&self.evaluator, check_id, context, timing, rules) => result,
        };
        match evaluated {
            Ok(results) => self.enforcer.enforce(results, timing, builder, violated),
            Err(error) => builder.error(error, timing),
        }
        Some(check_id)
    }

    /// Correlate lifecycle reports without logging bound strings.
    fn finish_decision(
        context: &CheckContext<'_>,
        timing: TriggerTiming,
        check_id: Option<u64>,
        builder: EnforcementBuilder,
    ) -> EnforcementResult {
        let decision = builder.finish();
        if check_id.is_none() && decision.effect == Effect::Allow {
            return decision;
        }
        let id = check_id
            .map(|id| format!("check_id={id} "))
            .unwrap_or_default();
        for report in &decision.reports {
            match &report.evaluation {
                Ok(result) => logging::log(
                    if matches!(report.enforcement, Some(Err(_))) {
                        Level::Warn
                    } else {
                        Level::Debug
                    },
                    format!(
                        "[sentinel] {id}rule={:?} timing={:?} result={} requirements={:?} enforcement={:?}",
                        report.rule,
                        report.timing,
                        if result.passed() {
                            "passed"
                        } else {
                            "violated"
                        },
                        result.requirements,
                        report
                            .enforcement
                            .as_ref()
                            .map(|result| result.as_ref().map_err(|_| "hook execution failed"))
                    ),
                ),
                Err(error) => logging::log(
                    Level::Warn,
                    format!(
                        "[sentinel] {id}rule={:?} timing={:?} result=error error={:?}",
                        report.rule,
                        report.timing,
                        error.summary()
                    ),
                ),
            }
        }
        if decision.effect == Effect::Allow {
            logging::log(
                if decision.messages.is_empty() {
                    Level::Debug
                } else {
                    Level::Info
                },
                format!(
                    "[sentinel] {id}decision=Allow messages={:?}",
                    decision.messages
                ),
            );
        } else {
            let failures: Vec<_> = decision
                .reports
                .iter()
                .filter_map(|report| match &report.evaluation {
                    Err(error) => Some(error.summary()),
                    Ok(result) if !result.passed() => Some(report.rule.clone()),
                    _ => None,
                })
                .collect();
            context.warn_decision(
                timing,
                decision.effect,
                check_id,
                &decision.messages,
                &failures,
            );
        }
        decision
    }
}
