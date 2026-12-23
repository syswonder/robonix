"""Local, map-aware implementation of the Pilot contract for Robonix Client.

Liaison supplies both text and final ASR transcripts. A turn owns one route
and stays open through cleanup. No direct velocity or chassis API here.
"""

import json
import logging
import os
import sys
from queue import Empty, Queue
from threading import Event, Lock, Thread
from types import SimpleNamespace

import route
from intent import Intent, control, parse
from paths import home, map_id
from staged_nav import Trial

# PilotEvent.msg encodes these as uint32, without generated enum names.
STATUS, FINAL_TEXT, TASK_STATE = 3, 4, 6

HELP = (
    "发送「有哪些地点」查看本图的目标点。"
    "例如「去房间」「依次去入口、转角和房间」「经过入口和转角，最后到房间」。"
    "只想看路线时，在开头加「预览」。用 Stop 或「取消导航」结束当前路线。"
)


class Turn:
    def __init__(self, session, intent, execute):
        self.session = session
        self.intent = intent
        self.execute = execute
        self.cancel = Event()
        self.finished = Event()
        self.events = Queue()
        self.length = 0.0
        self.arrivals = []
        self.result = ""
        self.status = "in_progress"
        self.progress = ""
        self.gait_note = ""

    def update(self, message):
        self.progress = message
        self.events.put(message)

    def observe(self, kind, data):
        if kind == "plan":
            self.length += data["length_m"]
        elif kind == "goal_accepted":
            name = self.intent.names[-1 if self.intent.through else len(self.arrivals)]
            self.update(f"正在前往{name}。")
        elif kind == "arrived":
            self.arrivals.append(data["name"])
            self.update(f"已到达{data['name']}。")
        elif kind == "near":
            self.update(f"经过{data['name']}附近。")
        elif kind == "classic_request":
            self.update("正在切换到经典步态。")
        elif kind == "classic_ready" and data["requested"]:
            self.update("已确认经典步态 2010。")
        elif kind == "classic_unconfirmed":
            self.gait_note = "底盘已解除控制，未确认恢复到经典步态 2010。"

    def work(self, runner, args, targets):
        try:
            code = runner(args, targets, cancel=self.cancel, observe=self.observe)
            if code == 130:
                self.status, self.result = "superseded", "已取消导航，后续地点不会下发。"
            elif code:
                self.status, self.result = "failed", f"路线执行失败，返回码 {code}。"
            elif not self.execute:
                self.status = "done"
                self.result = (
                    f"仅预览 · {self.intent.label} · {' → '.join(self.intent.names)}，"
                    f"规划约 {self.length:.2f} 米。没有下发行走指令。"
                )
            else:
                self.status = "done"
                self.result = (
                    f"已到达终点{self.intent.names[-1]}，已结束导航。"
                    if self.intent.through or len(self.intent.names) == 1
                    else f"已依次到达{'、'.join(self.arrivals)}，已结束导航。"
                )
                self.result += self.gait_note
        except Exception as exc:
            logging.exception("Indoor navigation stopped")
            self.status, self.result = "failed", f"导航中止。{exc}"
        finally:
            self.finished.set()
            self.events.put(None)


class NavigationTasks:
    def __init__(self, runner=route.run):
        self.runner = runner
        self.mid = None
        self.execute = False
        self.lock = Lock()
        self.active = None

    def init(self, config):
        with self.lock:
            self.mid = map_id(config["map_id"])
            self.execute = config.get("execute") is True

    def shutdown(self):
        with self.lock:
            self.mid = None
            turn = self.active
            if turn:
                turn.cancel.set()
        if turn:
            turn.finished.wait()

    def submit(self, session, text, context, rpc):
        """Yield (task status, human progress or final text) until the robot is released."""
        closing = context.get("abort_turn") or context.get("session_end")
        with self.lock:
            mid = self.mid
            active = self.active
        if not mid:
            yield "failed", "室内导航还没有准备好。"
            return
        try:
            # Stop stays available even if the waypoint file is unreadable.
            intent = Intent("stop") if closing else control(text)
            if not intent or intent.kind == "list":
                saved = route.waypoints(mid)
                if not intent:
                    intent = parse(text, saved) if saved else Intent("list")
        except (ValueError, OSError, KeyError) as exc:
            yield "failed", str(exc)
            return

        if intent.kind == "stop":
            if not active or active.finished.is_set() or active.session != session:
                yield "done", "当前会话没有正在执行的路线。"
            else:
                active.cancel.set()
                active.finished.wait()
                yield active.status, active.result
            return
        if intent.kind == "status":
            if active and not active.finished.is_set():
                yield "done", active.progress or "正在准备路线。"
            else:
                yield "done", "当前没有路线。"
            return
        if intent.kind == "help":
            yield "done", HELP
            return
        if intent.kind == "list":
            names = "、".join(saved)
            yield "done", (
                f"{mid} 的地点有{names}。"
                if names else f"还没有地点。用 ./go2 mark {mid} 名称 记录地点。"
            )
            return
        if context.get("steer") or context.get("interaction_mode") == "steer":
            yield "failed", "如需换路线，请先取消导航，再发送新目的地。"
            return

        targets = [(name, saved[name]) for name in intent.names]
        turn = Turn(session, intent, self.execute and not intent.preview)
        with self.lock:
            busy = self.mid != mid or self.active is not None
            if not busy:
                self.active = turn
        if busy:
            yield "failed", "当前路线尚未结束。新路线没有排队，请先查看导航状态。"
            return

        args = SimpleNamespace(map=mid, through=intent.through, execute=turn.execute, leg_timeout=None)
        worker = Thread(target=turn.work, args=(self.runner, args, targets), name="go2-route")
        try:
            if not rpc.add_callback(turn.cancel.set) or not rpc.is_active():
                return
            prefix = "仅预览 · " if not turn.execute else ""
            turn.update(f"{prefix}{intent.label} · {' → '.join(intent.names)}")
            worker.start()
            while True:
                try:
                    message = turn.events.get(timeout=0.2)
                except Empty:
                    if not rpc.is_active():
                        turn.cancel.set()
                    continue
                if message is None:
                    break
                yield "in_progress", message
        finally:
            if worker.ident is not None:
                if not turn.finished.is_set():
                    turn.cancel.set()
                worker.join()
            else:
                turn.status, turn.result = "superseded", "请求已取消。"
                turn.finished.set()
            with self.lock:
                self.active = None
        yield turn.status, turn.result


def serve(trial_type=Trial):
    bindings = str(home() / "services/robonix/services/navigation/rbnx-build/codegen/proto_gen")
    if bindings not in sys.path:
        sys.path.insert(0, bindings)
    import pilot_pb2 as pb
    import robonix_contracts_pb2_grpc as contracts
    from robonix_api import Ok, Service

    tasks = NavigationTasks(lambda *a, **kw: route.run(*a, trial_type=trial_type, **kw))

    class Pilot(contracts.RobonixSystemPilotServicer):
        def SubmitTask(self, request, context):
            session = request.session_id
            try:
                metadata = json.loads(request.context_json or "{}")
                if not isinstance(metadata, dict):
                    raise ValueError("无效的会话信息。")
                for status, message in tasks.submit(session, request.text, metadata, context):
                    task = pb.TaskSummary(
                        task_id=request.task_id,
                        goal=request.text,
                        status=status,
                        status_reason=message,
                        message_ids=[request.task_id],
                    )
                    yield pb.PilotEvent(
                        event_kind=TASK_STATE,
                        session_id=session,
                        task_state=pb.TaskStateEvent(
                            task_id=task.task_id, goal=task.goal, status=status, tasks=[task]
                        ),
                    )
                    if status == "in_progress":
                        yield pb.PilotEvent(
                            event_kind=STATUS,
                            session_id=session,
                            status=pb.SessionStatusEvent(
                                session_id=session, state=0, message=message
                            ),
                        )
                    else:
                        yield pb.PilotEvent(event_kind=FINAL_TEXT, session_id=session, final_text=message)
            except Exception as exc:
                logging.exception("Cannot process indoor task")
                yield pb.PilotEvent(event_kind=FINAL_TEXT, session_id=session, final_text=f"请求失败。{exc}")

    pilot = Service(id="indoor_pilot", namespace="robonix/system/pilot")
    pilot.attach_grpc_servicer("robonix/system/pilot", Pilot())
    config = {}

    @pilot.on_init
    def init(cfg):
        config.update(cfg)
        return Ok()

    @pilot.on_activate
    def activate():
        tasks.init(config)
        return Ok()

    @pilot.on_deactivate
    @pilot.on_shutdown
    def shutdown():
        tasks.shutdown()
        return Ok()

    pilot.run()


if __name__ == "__main__":
    os.umask(0o077)
    serve()
