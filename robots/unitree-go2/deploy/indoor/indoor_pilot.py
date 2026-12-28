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

import indoor_zh as zh

# PilotEvent.msg encodes these as uint32, without generated enum names.
STATUS, FINAL_TEXT, TASK_STATE = 3, 4, 6

HELP = zh.HELP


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
            self.update(zh.DEPARTURE.format(name))
        elif kind == "arrived":
            self.arrivals.append(data["name"])
            self.update(zh.ARRIVAL.format(data['name']))
        elif kind == "near":
            self.update(zh.PASSING.format(data['name']))
        elif kind == "classic_request":
            self.update(zh.SWITCHING_GAIT)
        elif kind == "classic_ready" and data["requested"]:
            self.update(zh.CLASSIC_READY)
        elif kind == "classic_unconfirmed":
            self.gait_note = zh.CLASSIC_UNCONFIRMED

    def work(self, runner, args, targets):
        try:
            code = runner(args, targets, cancel=self.cancel, observe=self.observe)
            if code == 130:
                self.status, self.result = "superseded", zh.CANCELLED
            elif code:
                self.status, self.result = "failed", zh.ROUTE_FAILED.format(code)
            elif not self.execute:
                self.status = "done"
                self.result = (
                    zh.PREVIEW.format(self.intent.label, ' → '.join(self.intent.names), self.length)
                )
            else:
                self.status = "done"
                self.result = (
                    zh.FINISHED.format(self.intent.names[-1])
                    if self.intent.through or len(self.intent.names) == 1
                    else zh.AT_STATIONS.format(zh.LIST_SEP.join(self.arrivals))
                )
                self.result += self.gait_note
        except Exception as exc:
            logging.exception("Indoor navigation stopped")
            self.status, self.result = "failed", zh.ABORTED.format(exc)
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
            yield "failed", zh.NOT_READY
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
                yield "done", zh.NO_ACTIVE_ROUTE
            else:
                active.cancel.set()
                active.finished.wait()
                yield active.status, active.result
            return
        if intent.kind == "status":
            if active and not active.finished.is_set():
                yield "done", active.progress or zh.PREPARING
            else:
                yield "done", zh.NO_ROUTE
            return
        if intent.kind == "help":
            yield "done", HELP
            return
        if intent.kind == "list":
            names = zh.LIST_SEP.join(saved)
            yield "done", (
                zh.SAVED_PLACES.format(mid, names)
                if names else zh.NO_PLACES.format(mid)
            )
            return
        if context.get("steer") or context.get("interaction_mode") == "steer":
            yield "failed", zh.CANCEL_BEFORE_CHANGE
            return

        targets = [(name, saved[name]) for name in intent.names]
        turn = Turn(session, intent, self.execute and not intent.preview)
        with self.lock:
            busy = self.mid != mid or self.active is not None
            if not busy:
                self.active = turn
        if busy:
            yield "failed", zh.BUSY
            return

        args = SimpleNamespace(map=mid, through=intent.through, execute=turn.execute, leg_timeout=None)
        worker = Thread(target=turn.work, args=(self.runner, args, targets), name="go2-route")
        try:
            if not rpc.add_callback(turn.cancel.set) or not rpc.is_active():
                return
            prefix = zh.PREVIEW_PREFIX if not turn.execute else ""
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
                turn.status, turn.result = "superseded", zh.CANCELLED_REQUEST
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
                    raise ValueError(zh.INVALID_SESSION)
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
                yield pb.PilotEvent(event_kind=FINAL_TEXT, session_id=session, final_text=zh.REQUEST_FAILED.format(exc))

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
