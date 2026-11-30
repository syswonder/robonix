// SPDX-License-Identifier: MulanPSL-2.0

use super::*;
use crate::srdl::ast::TriggerTiming;
use robonix_atlas::{
    client::AtlasClient,
    service::{AtlasRegistry, serve_atlas},
};
use tokio::{
    sync::Semaphore,
    time::{Duration, timeout},
};

async fn adapter() -> (InputAdapter, tokio::task::JoinHandle<anyhow::Result<()>>) {
    let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    let address = listener.local_addr().unwrap();
    drop(listener);
    let server = tokio::spawn(serve_atlas(Arc::new(AtlasRegistry::default()), address));
    let atlas =
        AtlasClient::connect_with_retry(format!("http://{address}"), 50, Duration::from_millis(10))
            .await
            .unwrap();
    (InputAdapter::new(atlas), server)
}

fn register(
    evaluator: &mut RuleEvaluator<'_>,
    key: &CallKey,
    check_id: u64,
    permits: &Arc<Semaphore>,
) -> (
    watch::Sender<()>,
    oneshot::Receiver<Result<Evaluation, Error>>,
) {
    let (owner, cancel) = watch::channel(());
    let (reply, receive) = oneshot::channel();
    evaluator.register(Check {
        key: key.clone(),
        check_id,
        deadline: Instant::now() + RULE_TIMEOUT,
        capability: "robot/pick".into(),
        rules: None,
        consumer: "test".into(),
        context: Arc::new(Value::Null),
        cancel,
        reply,
        permit: permits.clone().try_acquire_owned().unwrap(),
    });
    (owner, receive)
}

fn snapshot(rule: &crate::srdl::ast::Rule, overall: Instant) -> Prepared {
    let mut deadline = Deadline::new(overall);
    let mut values = BTreeMap::new();
    for field in rule.inputs.iter().flat_map(|input| &input.selects) {
        deadline.record(
            Instant::now(),
            field.maxage.map(Duration::from_secs_f64),
            Arc::from(field.name.0.as_str()),
        );
        values.insert(
            field.name.0.clone(),
            Arc::new(crate::interpreter::adapter::InputValue::Number(1.0)),
        );
    }
    Prepared { values, deadline }
}

#[tokio::test]
async fn queued_expiry_retries_before_evaluating_predicates() {
    let (adapter, server) = adapter().await;
    tokio::time::pause();
    let program = crate::srdl::parse(
        r#"trigger a before always;
        rule a {
        input from "sensor/a" select number x maxage 1;
        require x / 0 > 0; enforce deny; }"#,
    )
    .unwrap();
    let mut evaluator = RuleEvaluator::new(&program, &adapter);
    let key = ("plan".into(), "call".into(), TriggerTiming::Before);
    let (_owner, receive) = register(&mut evaluator, &key, 1, &Arc::new(Semaphore::new(1)));
    evaluator.acquiring.clear();
    let overall = evaluator.calls[&key].deadline;
    let stale = snapshot(&program.rules[0], overall);
    tokio::time::advance(Duration::from_secs(2)).await;
    evaluator.evaluate(ReadyCheck {
        key: (key.clone(), 0),
        check_id: 1,
        data: Ok(stale),
    });
    assert_eq!(evaluator.calls[&key].rules[&0].retries, 1);
    assert!(evaluator.calls[&key].rules[&0].result.is_none());
    evaluator.acquiring.clear();
    evaluator.evaluate(ReadyCheck {
        key: (key.clone(), 0),
        check_id: 1,
        data: Ok(snapshot(&program.rules[0], overall)),
    });
    let result = receive.await.unwrap().unwrap();
    assert!(matches!(
        result.rules[&0],
        Err(Error::Expression {
            source: crate::interpreter::evaluator::expression::Error::DivisionByZero,
            ..
        })
    ));
    assert!(evaluator.calls.is_empty());
    server.abort();
}

#[tokio::test]
async fn retries_expired_results_at_the_combined_decision_and_bounds_attempts() {
    let (adapter, server) = adapter().await;
    tokio::time::pause();
    let program = crate::srdl::parse(
        r#"
        trigger [a, b] before always;
        trigger [a, b] after always;
        rule a { input from "sensor/a" select number x maxage 1;
            require x > 0; enforce deny; }
        rule b { input from "sensor/b" select number x;
            require x > 0; enforce deny; }
    "#,
    )
    .unwrap();
    let mut evaluator = RuleEvaluator::new(&program, &adapter);
    let key = ("plan".into(), "call".into(), TriggerTiming::Before);
    let (_owner, receive) = register(&mut evaluator, &key, 1, &Arc::new(Semaphore::new(1)));
    // Supply timestamped snapshots directly so network latency cannot affect expiry.
    evaluator.acquiring.clear();
    let deadline = evaluator.calls[&key].deadline;
    evaluator.evaluate(ReadyCheck {
        key: (key.clone(), 0),
        check_id: 1,
        data: Ok(snapshot(&program.rules[0], deadline)),
    });
    tokio::time::advance(Duration::from_secs(2)).await;
    evaluator.evaluate(ReadyCheck {
        key: (key.clone(), 1),
        check_id: 1,
        data: Ok(snapshot(&program.rules[1], deadline)),
    });
    assert_eq!(evaluator.calls[&key].rules[&0].retries, 1);
    assert!(evaluator.calls[&key].rules[&0].result.is_none());
    assert!(evaluator.calls[&key].rules[&1].result.is_some());
    assert_eq!(evaluator.calls[&key].deadline, deadline);
    evaluator.acquiring.clear();
    evaluator.evaluate(ReadyCheck {
        key: (key.clone(), 0),
        check_id: 1,
        data: Ok(snapshot(&program.rules[0], deadline)),
    });
    assert!(
        receive
            .await
            .unwrap()
            .unwrap()
            .rules
            .values()
            .all(|result| result.as_ref().unwrap().passed())
    );
    assert!(evaluator.calls.is_empty());

    let key = ("plan".into(), "call".into(), TriggerTiming::After);
    let (_after_owner, receive) = register(&mut evaluator, &key, 2, &Arc::new(Semaphore::new(1)));
    assert!(evaluator.calls[&key].deadline > deadline);
    assert_eq!(evaluator.calls[&key].rules[&0].retries, 0);
    evaluator.acquiring.clear();
    let deadline = evaluator.calls[&key].deadline;
    evaluator.evaluate(ReadyCheck {
        key: (key.clone(), 1),
        check_id: 2,
        data: Ok(snapshot(&program.rules[1], deadline)),
    });
    for attempt in 0..=MAX_FRESHNESS_RETRIES {
        evaluator.evaluate(ReadyCheck {
            key: (key.clone(), 0),
            check_id: 2,
            data: Err(Error::Expired {
                rule: "a".into(),
                input: "x".into(),
            }),
        });
        evaluator.acquiring.clear();
        if attempt < MAX_FRESHNESS_RETRIES {
            assert_eq!(evaluator.calls[&key].rules[&0].retries, attempt + 1);
            assert_eq!(evaluator.calls[&key].deadline, deadline);
        }
    }
    let result = receive.await.unwrap().unwrap();
    assert!(matches!(result.rules[&0], Err(Error::Expired { .. })));
    assert!(evaluator.calls.is_empty());
    server.abort();
}

#[tokio::test]
async fn cancelled_reuse_ignores_old_work_and_releases_capacity_after_checks() {
    let (adapter, server) = adapter().await;
    let program = crate::srdl::parse(
        r#"trigger a before always;
        rule a { input from "sensor/a" select number x; require x > 0; enforce deny; }"#,
    )
    .unwrap();
    let mut evaluator = RuleEvaluator::new(&program, &adapter);
    let permits = Arc::new(Semaphore::new(2));
    let key = ("plan".to_owned(), "call".to_owned(), TriggerTiming::Before);
    let (owner, old_receive) = register(&mut evaluator, &key, 1, &permits);
    evaluator.acquiring.clear();
    drop(owner);
    // Reuse happens before the cancellation stream has been polled.
    let (_owner, receive) = register(&mut evaluator, &key, 2, &permits);
    evaluator.acquiring.clear();
    assert!(old_receive.await.is_err());
    let deadline = evaluator.calls[&key].deadline;
    evaluator.evaluate(ReadyCheck {
        key: (key.clone(), 0),
        check_id: 1,
        data: Ok(snapshot(&program.rules[0], deadline)),
    });
    assert!(evaluator.calls[&key].rules[&0].result.is_none());
    evaluator.evaluate(ReadyCheck {
        key: (key.clone(), 0),
        check_id: 2,
        data: Ok(snapshot(&program.rules[0], deadline)),
    });
    assert!(evaluator.calls.is_empty());
    // Check completion releases capacity even while its submitting owner is alive.
    timeout(Duration::from_secs(1), async {
        while let Some(event) = evaluator.cancelled.next().await {
            assert!(event.is_none());
        }
    })
    .await
    .unwrap();
    assert_eq!(permits.available_permits(), 2);
    assert!(
        receive
            .await
            .unwrap()
            .unwrap()
            .rules
            .values()
            .all(|result| result.as_ref().unwrap().passed())
    );
    server.abort();
}

mod expression {
    use crate::interpreter::{
        adapter::InputValue,
        evaluator::expression::{Error, evaluate, evaluate_condition},
    };
    use crate::srdl::{
        ast::{BinaryOperator, Expression, InputType, Literal, UnaryOperator},
        parse,
    };
    use std::{collections::BTreeMap, sync::Arc};

    fn condition(source: &str) -> Expression {
        parse(&format!("rule r {{ require {source}; enforce deny; }}"))
            .unwrap()
            .rules
            .remove(0)
            .requires
            .remove(0)
            .expression
    }

    fn inputs() -> BTreeMap<String, Arc<InputValue>> {
        use InputValue::*;
        [
            ("x", Number(7.0)),
            ("y", Number(2.0)),
            ("ready", Boolean(true)),
            ("label", String("safe".into())),
        ]
        .into_iter()
        .map(|(name, value)| (name.into(), Arc::new(value)))
        .collect()
    }

    #[test]
    fn evaluates_basic_values_operators_and_precedence() {
        use InputValue::*;
        let inputs = inputs();
        for (source, expected) in [
            ("true", Boolean(true)),
            ("false", Boolean(false)),
            (r#""盘子\n""#, String("盘子\n".into())), // i18n-ok
            ("label", String("safe".into())),
            ("ready", Boolean(true)),
            ("x + y * 2", Number(11.0)),
            ("(x + y) * 2", Number(18.0)),
            ("x - y - y", Number(3.0)),
            ("x / y", Number(3.5)),
            ("x % y", Number(1.0)),
            ("-x", Number(-7.0)),
            ("!ready", Boolean(false)),
            ("x > y", Boolean(true)),
            ("x >= 7", Boolean(true)),
            ("y < x", Boolean(true)),
            ("y <= 2", Boolean(true)),
            ("x = 7.0", Boolean(true)),
            ("ready = false", Boolean(false)),
            (r#"label != "blocked""#, Boolean(true)),
            (r#"label = "safe""#, Boolean(true)),
            ("ready && x > y", Boolean(true)),
            ("false || ready", Boolean(true)),
        ] {
            assert_eq!(
                evaluate(&condition(source), &inputs).unwrap(),
                expected,
                "{source}"
            );
        }
    }

    #[test]
    fn short_circuits_only_unneeded_operands() {
        let inputs = inputs();
        for (source, expected) in [
            ("false && (1 / 0 > 0)", false),
            ("true || missing", true),
            ("!ready && missing", false),
            ("true && ready", true),
        ] {
            assert_eq!(
                evaluate_condition(&condition(source), &inputs).unwrap(),
                expected
            );
        }
        assert_eq!(
            evaluate_condition(&condition("true && (1 / 0 > 0)"), &inputs),
            Err(Error::DivisionByZero)
        );
        assert_eq!(
            evaluate_condition(&condition("false || missing"), &inputs),
            Err(Error::UnknownInput("missing".into()))
        );
    }

    #[test]
    fn reports_calculation_failures_without_coercion() {
        let mut inputs = inputs();
        for (source, expected) in [
            ("missing", Error::UnknownInput("missing".into())),
            ("1 / -0", Error::DivisionByZero),
            ("1 % 0", Error::RemainderByZero),
            ("1e308 * 1e308", Error::NonFiniteNumber),
            (
                "!x",
                Error::InvalidUnary {
                    operator: UnaryOperator::Not,
                    operand: InputType::Number,
                },
            ),
            (
                "-ready",
                Error::InvalidUnary {
                    operator: UnaryOperator::Negate,
                    operand: InputType::Boolean,
                },
            ),
            (
                "x + ready",
                Error::InvalidBinary {
                    operator: BinaryOperator::Add,
                    left: InputType::Number,
                    right: InputType::Boolean,
                },
            ),
            (
                "x = label",
                Error::InvalidBinary {
                    operator: BinaryOperator::Eq,
                    left: InputType::Number,
                    right: InputType::String,
                },
            ),
            (
                r#"label < "z""#,
                Error::InvalidBinary {
                    operator: BinaryOperator::Lt,
                    left: InputType::String,
                    right: InputType::String,
                },
            ),
            ("ready()", Error::UnsupportedExpression("function calls")),
            ("label.value", Error::UnsupportedExpression("field access")),
        ] {
            assert_eq!(
                evaluate(&condition(source), &inputs),
                Err(expected),
                "{source}"
            );
        }
        inputs.insert("x".into(), Arc::new(InputValue::Number(f64::NAN)));
        assert_eq!(
            evaluate_condition(&condition("x != x"), &inputs),
            Err(Error::NonFiniteNumber)
        );
        assert_eq!(
            evaluate(
                &Expression::Literal(Literal::Number(f64::INFINITY)),
                &inputs
            ),
            Err(Error::NonFiniteNumber)
        );
    }

    #[test]
    fn requires_boolean_results_and_preserves_false_as_a_violation() {
        let inputs = inputs();
        assert_eq!(evaluate_condition(&condition("false"), &inputs), Ok(false));
        assert_eq!(evaluate_condition(&condition("ready"), &inputs), Ok(true));
        for (source, actual) in [
            ("x + 1", InputType::Number),
            ("label", InputType::String),
            ("0 || ready", InputType::Number),
        ] {
            assert_eq!(
                evaluate_condition(&condition(source), &inputs),
                Err(Error::ExpectedBoolean(actual))
            );
        }
    }

    #[test]
    fn fallbacks_are_lazy_and_handle_only_optional_absence() {
        use InputValue::{Boolean, Number};
        let mut inputs = inputs();
        for (name, value) in [
            ("present", InputValue::Some(Box::new(Number(7.0)))),
            ("absent", InputValue::None(InputType::Number)),
            (
                "text",
                InputValue::Some(Box::new(InputValue::String("safe".into()))),
            ),
            ("missing_text", InputValue::None(InputType::String)),
            ("negative", InputValue::Some(Box::new(Boolean(false)))),
            ("missing_bool", InputValue::None(InputType::Boolean)),
        ] {
            inputs.insert(name.into(), Arc::new(value));
        }
        for (source, expected) in [
            ("present? | 1 / 0", Number(7.0)),
            ("present? < 0 | 1 / 0 > 0", Boolean(false)),
            ("absent? | present? | 90", Number(7.0)),
            ("absent? | absent? | 90", Number(90.0)),
            ("(absent? | absent?) | 90", Number(90.0)),
            ("(absent? | 90) <= 10", Boolean(false)),
            ("absent? <= 10 | true", Boolean(true)),
            (
                r#"missing_text? | text? | "unknown""#,
                InputValue::String("safe".into()),
            ),
            ("missing_bool? | negative? | true", Boolean(false)),
            ("true || absent? > 0 | false", Boolean(true)),
            ("false && absent? > 0 | true", Boolean(false)),
            ("(absent? | 1) + 2", Number(3.0)),
            (
                "match present { some(v) => v, none => absent? } | 90",
                Number(7.0),
            ),
        ] {
            assert_eq!(
                evaluate(&condition(source), &inputs),
                Ok(expected),
                "{source}"
            );
        }
        for source in ["present? / 0 | 90", "absent? | 1 / 0"] {
            assert_eq!(
                evaluate(&condition(source), &inputs),
                Err(Error::DivisionByZero)
            );
        }
        assert_eq!(
            evaluate(&condition("missing + present? | 90"), &inputs),
            Err(Error::UnknownInput("missing".into()))
        );
        assert_eq!(
            evaluate_condition(&condition("absent? > 0"), &inputs),
            Err(Error::AbsentOption)
        );
    }
}

#[tokio::test(start_paused = true)]
async fn queue_contention_uses_the_rule_deadline() {
    let (tx, _rx) = mpsc::channel(1);
    let queue = (tx, Arc::new(Semaphore::new(0)));
    let start = Instant::now();
    let result = RuleEvaluator::check(
        &queue,
        "plan",
        "call",
        "capability",
        "consumer",
        &Value::Null,
        TriggerTiming::Before,
        None,
    )
    .await;
    assert!(matches!(result, Err(Error::Pool(_))));
    assert_eq!(Instant::now() - start, RULE_TIMEOUT);
}
