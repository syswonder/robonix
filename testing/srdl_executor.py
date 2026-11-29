# SPDX-License-Identifier: MulanPSL-2.0
"""Executor checks shared by the SRDL simulator tests."""

import json
from uuid import uuid4


def execute(executor, pilot, record_event, timeout, case, provider, contract, args):
    plan = pilot.Plan(plan_id=f"srdl-{case}-{uuid4().hex}", nodes=[pilot.RtdlNode(
        node_kind=2, op_id=case, description=f"Verify SRDL {case}",
        call=pilot.CapabilityCall(call_id=case, provider_id=provider, contract_id=contract,
                                  args_json=json.dumps(args)),
    )])
    nodes, complete = [], None
    for event in executor.Execute(plan, timeout=timeout):
        record_event(case, event)
        if event.HasField("node_state"):
            nodes.append(event.node_state)
        if event.HasField("plan_complete"):
            complete = event.plan_complete
    leaves = [node for node in nodes if node.HasField("leaf_result")]
    if complete is None or len(leaves) != 1:
        raise RuntimeError(f"{case} expected plan completion and one terminal leaf, got {len(leaves)} leaves")
    return nodes, leaves[0], complete.any_failed


def expect_feedback(nodes, rule, timing, effect, message, violation=1):
    for node in nodes:
        if not node.operator_detail.startswith("{"):
            continue
        detail = json.loads(node.operator_detail)
        for report in detail.get("reports", []):
            if (report["rule"], report["timing"]) != (rule, timing):
                continue
            error = report["evaluation_error"] or report["enforcement_error"]
            if error:
                raise RuntimeError(f"{rule}: {error}")
            if detail["effect"] == effect and message in detail["messages"]:
                if report["violations"] != [violation]:
                    raise RuntimeError(f"{rule} expected violation {violation}, got {report['violations']}")
                return
    raise RuntimeError(f"Missing {timing} report for {rule} ({effect})")
