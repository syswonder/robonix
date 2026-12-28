#!/usr/bin/env python3
"""Call Nova2 grasp through Executor. Default status is read-only."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'primitives/nova2_arm/rbnx-build/codegen/proto_gen'))
import grpc
import pilot_pb2
import robonix_contracts_pb2_grpc


def call_grasp(name, args=None, executor="127.0.0.1:50061", timeout=600):
    ident = "nova2-grasp-"+uuid.uuid4().hex
    leaf = pilot_pb2.RtdlNode(node_kind=2, op_id=name, description="Nova2 grasp "+name,
        call=pilot_pb2.CapabilityCall(call_id=ident, provider_id="pick",
            contract_id="robonix/skill/pick/"+name, args_json=json.dumps(args or {})))
    plan = pilot_pb2.Plan(plan_id=ident, session_id=ident, round=1, root_index=0, nodes=[leaf])
    with grpc.insecure_channel(executor) as channel:
        for event in robonix_contracts_pb2_grpc.RobonixSystemExecutorExecuteStub(channel).Execute(plan, timeout=timeout):
            result = event.node_state.leaf_result
            if event.event_kind != 1 or result.call_id != ident:
                continue
            if not result.success:
                raise RuntimeError(result.error or result.output)
            response = json.loads(result.output)
            if not response.get("ok"):
                raise RuntimeError(response.get("message", "Skill call failed"))
            return json.loads(response["result_json"])
    raise RuntimeError("Executor returned no skill result")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--executor', default='127.0.0.1:50061')
    parser.add_argument('--action', default='status', choices=('status', 'destinations', 'pick', 'place', 'home', 'cancel'))
    parser.add_argument('--args', default='{}', help='JSON tool arguments; explicit actions may move hardware')
    parser.add_argument('--wait', action='store_true', help='Wait for diagnostic cancellation to settle; Executor already waits for pick/place/home')
    args = parser.parse_args()
    payload = json.loads(args.args)
    if args.action in ('status', 'cancel'):
        payload.setdefault('operation_id', '')
    elif args.action != 'destinations':
        payload.setdefault('request_id', uuid.uuid4().hex)
        if args.action == 'home':
            payload.setdefault('pose_name', '')
        else:
            payload.setdefault('profile_id', '')
        if args.action == 'place':
            payload.setdefault('pose_json', '')
            payload.setdefault('destination', '')
    result = call_grasp(args.action, payload, args.executor)
    print(json.dumps(result, ensure_ascii=False, indent=2))
    if args.wait and result.get('operation_id'):
        operation_id = result['operation_id']
        while result['state'] in ('QUEUED', 'RUNNING', 'CANCELING'):
            time.sleep(.5)
            result = call_grasp('status', {'operation_id': operation_id}, args.executor)
            print(result['state'], result.get('stage'), flush=True)
        print(json.dumps(result, ensure_ascii=False, indent=2))
        if result['state'] != 'SUCCEEDED' and not (args.action == 'cancel' and result['state'] == 'CANCELED'):
            raise SystemExit(1)


if __name__=='__main__':main()
