#!/usr/bin/env python3
"""Read-only detector call through the running stack; no arm or tool capabilities."""
import argparse
import json
import sys
import time
import uuid
from check_camera import call_camera, grpc, pilot_pb2, robonix_contracts_pb2_grpc


def camera_time_diagnostic(executor):
    """Explain a rejected frame without changing its time or freshness limits."""
    try:
        frame = call_camera('snapshot', executor=executor, timeout=5)
        now = time.time()
        print('相机时间诊断：' + json.dumps({  # i18n-ok: retained deployment labels and fixtures
            'frame_id': frame.get('frame_id'),
            'received_frame_age_s': frame.get('age_s'),
            'capture_wall_age_s': now - frame['captured_at_unix_s'],
            'receipt_wall_age_s': now - frame['received_at_unix_s'],
            'source_to_receipt_delta_s': frame['received_at_unix_s'] - frame['captured_at_unix_s'],
            'source_clock_wall_age_s': now - frame.get('source_captured_at_unix_s', frame['captured_at_unix_s']),
            'timestamp_clock': frame.get('timestamp_clock', 'source_unix'),
        }, ensure_ascii=False), file=sys.stderr)
        print('若接收帧龄很小但采集时间落后数秒，请核对采集进程与本机时钟，'  # i18n-ok: retained deployment labels and fixtures
              '特别是 Windows SDK 与 WSL；也需排查传输积压。未放宽帧龄检查。', file=sys.stderr)  # i18n-ok: retained deployment labels and fixtures
    except (RuntimeError, grpc.RpcError, KeyError, TypeError) as error:
        print('无法读取相机时间诊断：' + str(error), file=sys.stderr)  # i18n-ok: retained deployment labels and fixtures


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('target', help='Exact target description or configured class alias')
    parser.add_argument('--provider', default='object_detect_for_arm')
    parser.add_argument('--executor', default='127.0.0.1:50061')
    args = parser.parse_args()
    ident = 'vision-' + uuid.uuid4().hex
    request = {'object_name': args.target, 'calibration': 'default', 'require_3d': False, 'not_before': 0}
    node = pilot_pb2.RtdlNode(node_kind=2, op_id=ident, description='Read-only object detection',
        call=pilot_pb2.CapabilityCall(call_id=ident, provider_id=args.provider,
            contract_id='robonix/service/perception/object_detect/detect_object',
            args_json=json.dumps(request, ensure_ascii=False)))
    plan = pilot_pb2.Plan(plan_id=ident, session_id=ident, round=1, root_index=0, nodes=[node])
    with grpc.insecure_channel(args.executor) as channel:
        try:
            grpc.channel_ready_future(channel).result(timeout=3)
        except grpc.FutureTimeoutError:
            raise RuntimeError(f'无法连接 Executor {args.executor}。请先在另一终端运行 '  # i18n-ok: retained deployment labels and fixtures
                               './scripts/boot.sh，等本体启动成功后再执行检测。') from None  # i18n-ok: retained deployment labels and fixtures
        stub = robonix_contracts_pb2_grpc.RobonixSystemExecutorExecuteStub(channel)
        for event in stub.Execute(plan, timeout=65):
            result = event.node_state.leaf_result
            if event.event_kind != 1 or result.call_id != ident:
                continue
            if not result.success:
                raise RuntimeError(result.error or result.output)
            response = json.loads(result.output)
            if not response.get('ok'):
                message = response.get('message', 'Detection failed')
                if 'STALE_OBSERVATION' in message or 'CAMERA_CLOCK_SKEW' in message:
                    camera_time_diagnostic(args.executor)
                raise RuntimeError(message)
            print(json.dumps(response, ensure_ascii=False, indent=2))
            return
    raise RuntimeError('No detector result')


if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, grpc.RpcError) as error:
        print('检测失败：' + str(error), file=sys.stderr)  # i18n-ok: retained deployment labels and fixtures
        sys.exit(1)
