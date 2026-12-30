"""WebSocket bridge client for the Piper + LinkerHand MuJoCo sim.

Connects to the Robonix ROS bridge (sim/bridge_node.py,
WebSocket server on :8765) and exchanges the shared sim protocol:

  uplink    hello + 30Hz state frames (17 joints qpos/qvel + hand base pose)
  downlink  arm_joint_command (mapped by joint name to the 12 driven actuators),
            arm_pose_command (logged; when the body has no built-in IK, the
            upper-layer primitives decompose it),
            reset (invokes the simulation's own deterministic reset)

Design notes (aligned with the integration guide):
  - Shares the same model/data/lock with server.py -- the viewer, HTTP API,
    and bridge all see the same simulation;
  - The joint name -> ctrl index mapping is built dynamically from
    actuator_trnid at startup and does not depend on declaration order in
    the XML;
  - On disconnect, position actuators automatically hold their last targets
    (watchdog semantics) and resume after reconnection.

Started by server.py when the BRIDGE_WS_URL environment variable is set;
disabled by default.
"""
from __future__ import annotations

import asyncio
import json
import logging
import threading

import mujoco

log = logging.getLogger("bridge_client")

STATE_HZ = 30.0


class BridgeClient:
    def __init__(self, model, data, lock, reset_fn, url: str, objects_fn=None) -> None:
        self.model, self.data, self.lock, self.reset_fn = model, data, lock, reset_fn
        self.url = url
        self.objects_fn = objects_fn
        self.thread: threading.Thread | None = None

        # JointState publishes only the robot's own hinge/slide joints (6 arm
        # + 11 hand, including coupled joints). Task objects are free joints:
        # they have no one-to-one qpos/qvel mapping and are definitely not
        # joint angles. Previously every mjOBJ_JOINT entry was put into names
        # and paired with the full qpos/qvel, so the free poses of the three
        # objects were displayed as angles for task_*_free joints.
        self.joint_ids = [
            j for j in range(model.njnt)
            if int(model.jnt_type[j]) != int(mujoco.mjtJoint.mjJNT_FREE)
        ]
        self.joint_names = [
            mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j)
            for j in self.joint_ids
        ]
        # Each name must be paired with its own qpos/qvel addresses; never
        # guess them from joint ids or array prefixes.
        self.joint_qpos_adr = [int(model.jnt_qposadr[j]) for j in self.joint_ids]
        self.joint_dof_adr = [int(model.jnt_dofadr[j]) for j in self.joint_ids]
        # Driven joint name -> ctrl index (12 position actuators)
        self.ctrl_of: dict[str, int] = {}
        for a in range(model.nu):
            jid = int(model.actuator_trnid[a][0])
            name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, jid)
            if name is not None:
                self.ctrl_of[name] = a
        self.eef_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "rh_hand_base_link")

    # ----- State frames ------------------------------------------------------
    def build_state(self) -> dict:
        with self.lock:
            # scene_objects() reads the same lock-protected MuJoCo data and
            # includes live position and grasp state. Never publish a stale or
            # empty placeholder: ROS /sim/task_objects consumes this list.
            objects = self.objects_fn() if self.objects_fn is not None else []
            return {
                "type": "state",
                "simulationTime": float(self.data.time),
                "robot": {
                    "base": {  # fixed table base; protocol placeholder
                        "position": [0.0, 0.0, 0.0],
                        "quaternion": [1.0, 0.0, 0.0, 0.0],
                        "linearVelocity": [0.0, 0.0, 0.0],
                        "angularVelocity": [0.0, 0.0, 0.0],
                    },
                    "arm": {
                        "names": list(self.joint_names),
                        "positions": [float(self.data.qpos[i]) for i in self.joint_qpos_adr],
                        "velocities": [float(self.data.qvel[i]) for i in self.joint_dof_adr],
                        "endPose": {
                            "position": [float(x) for x in self.data.xpos[self.eef_bid]],
                            "quaternion": [float(q) for q in self.data.xquat[self.eef_bid]],
                        },
                    },
                    "objects": objects,
                },
            }

    # ----- Command handling --------------------------------------------------
    def apply_command(self, payload: dict) -> None:
        kind = payload.get("type")
        if kind == "arm_joint_command":
            names, positions = payload.get("names") or [], payload.get("positions") or []
            applied, skipped = [], []
            with self.lock:
                for name, value in zip(names, positions):
                    idx = self.ctrl_of.get(name)
                    if idx is None:
                        skipped.append(name)      # coupled joints etc.: follow via equality constraints
                    else:
                        self.data.ctrl[idx] = float(value)
                        applied.append(name)
            if skipped:
                log.debug("arm_joint_command skipped (not driven): %s", skipped)
            log.info("arm_joint_command applied %d joints", len(applied))
        elif kind == "arm_pose_command":
            log.info("arm_pose_command %s (no onboard IK; decompose upstream)",
                     payload.get("position"))
        elif kind == "reset":
            self.reset_fn()
            log.info("reset applied")
        elif kind == "emergency_stop":
            with self.lock:
                self.data.ctrl[:] = self.data.qpos[: self.model.nu] if self.model.nu else self.data.ctrl
            log.warning("emergency_stop: actuators set to hold current pose")
        else:
            log.debug("ignoring bridge message type=%r", kind)

    # ----- Connection loop ---------------------------------------------------
    async def run(self) -> None:
        import websockets

        while True:
            try:
                async with websockets.connect(self.url, ping_interval=10, ping_timeout=10) as ws:
                    await ws.send(json.dumps({
                        "type": "hello", "backend": "native",
                        "environment": "piper_linker_desktop",
                        "robot": "piper_linkerhand_o6_right",
                        "visualMode": "mesh",
                    }))
                    log.info("connected to bridge %s", self.url)

                    async def sender():
                        interval = 1.0 / STATE_HZ
                        while True:
                            await ws.send(json.dumps(self.build_state()))
                            await asyncio.sleep(interval)

                    send_task = asyncio.create_task(sender())
                    try:
                        async for raw in ws:
                            try:
                                self.apply_command(json.loads(raw))
                            except (json.JSONDecodeError, TypeError, ValueError) as e:
                                log.warning("bad bridge message: %s", e)
                    finally:
                        send_task.cancel()
            except Exception as e:  # noqa: BLE001
                log.info("bridge not reachable (%s); retrying in 2s", e)
                await asyncio.sleep(2.0)

    def _thread_main(self) -> None:
        asyncio.run(self.run())

    def start(self) -> None:
        self.thread = threading.Thread(target=self._thread_main, daemon=True,
                                       name="robonix-bridge-client")
        self.thread.start()
        log.info("bridge client thread started (%s @ %.0fHz)", self.url, STATE_HZ)


def start(model, data, lock, reset_fn, url: str, objects_fn=None) -> BridgeClient:
    client = BridgeClient(model, data, lock, reset_fn, url, objects_fn=objects_fn)
    client.start()
    return client
