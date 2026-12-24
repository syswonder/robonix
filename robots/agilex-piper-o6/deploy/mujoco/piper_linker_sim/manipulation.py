"""Piper + LinkerHand O6 pick/place backend.

Runs inside the MuJoCo simulation process and is driven frame by frame by the physics
loop in server.py, exposing capabilities over HTTP (/manipulation/*). The Robonix skill is only a thin wrapper around this layer --
corresponding to the real-robot deployment split: "skill calls SDK/driver (arm over CAN, right hand over Modbus), driver performs motion".

Kinematics
------
The 6-joint arm uses damped least squares (DLS) + line search + random restarts for IK, solving for the target
joint vector in one go, then interpolating it to the position actuators with velocity limiting. No Jacobian servoing: at the
home pose the wrist j4/j6 axes are collinear (singular), so pure servoing oscillates around the singularity.

Grasping
----
**Flat-palm horizontal enveloping grasp**, using the same sequence as direct_down in the real-robot
reference flat-grasp implementation: set the wrist to the flat-grasp orientation in place -> open the hand -> move above the grasp point -> descend vertically to grasp
height -> align the palm center (Cartesian closed loop compensating joint steady-state error) -> close the fist -> tactile check -> lift vertically in the same orientation.
With a dexterous hand at the end effector we cannot use a fingertips-down vertical pose; instead the wrist is fixed to the taught shape, the palm is parallel to the table,
and the hand approaches horizontally from the side, enclosing the object in the palm cavity before closing.

The grasp point is fixed in the hand base frame as (b, 0, a):

    p_grasp = p_hand + a * ez_hand + b * ex_hand

ez = fingertip direction (horizontal), ex = palm normal (pointing down). a/b are measured from the MJCF mesh (tools/fit_grasp.py):
the position where the fingers would sink 2~4mm into the object surface when closing freely -- this interference is what generates
the clamping force from the position servos.

**Grasping is finger friction clamping**: the fingers close along their real travel, get blocked by the object and stop partway, and the finger joint torque
limit of 0.1Nm (scene.xml, about 2.5N fingertip force) presses out normal force, with friction holding the object. Physics runs throughout
and object collision participates throughout; no "suction" or constraint helps -- whether the grasp holds is decided by contact points/contact forces
(tactile check, mirroring real-robot check_grasped()) and by whether "the object follows the hand after lifting".
A combination that cannot be grasped is a real failure, just like on the real robot.
"""
from __future__ import annotations

import logging
import math
import multiprocessing as mp
import os
import threading
import time
import uuid

import mujoco
import numpy as np

log = logging.getLogger("manipulation")

# Multi-process IK seed search. A single pick/place has many hard Cartesian waypoints; the original implementation
# scanned ~22 seeds serially per waypoint inside the physics loop, ~46ms per seed, using up the entire 1s budget exactly,
# which looked like pausing for a second after every segment. Seeds are independent, so they can go to a persistent forked process pool:
# the ~22 seeds scannable within the original 1s budget finish in ~0.2s in parallel. Forking happens when Kinematics
# is constructed (the service is still single-threaded then); each child process only reads its own MjData copy,
# never touching the parent process's real simulation data.
_IK_WORKER_KIN = None
_IK_POOL = None
_IK_POOL_SIZE = max(1, min(8, os.cpu_count() or 1))


def _ik_worker(task):
    idx, tp, tq, seed, wrot, iters = task
    kin = _IK_WORKER_KIN
    # Fix each seed's own random stream so results do not vary with which child process the task is assigned to.
    # (Only used when a candidate stalls for >20 iterations and triggers a random restart.)
    kin.rng = np.random.default_rng(0x5EED + idx)
    q, e = kin._solve_one(tp, tq, seed, wrot, iters, None)
    return idx, q, e

# -- Constants -----------------------------------------------------------------
HAND_BODY = "rh_hand_base_link"
ARM_DOF = 6
# Grasp geometry: all measured from MJCF (see tools/), corresponding to the
# "flat palm, horizontal enveloping grasp" of the real-robot reference flat-grasp implementation.
#   ez = fingertip direction    ex = palm normal (palm facing direction)
# The grasp point was scanned out (tools/fit_grasp.py): using the **freely closed fist** hand mesh vertex cloud, measure
# "how far the fingers would penetrate if an object were placed here and nothing blocked them". The criterion is neither "no penetration" nor "just
# touching" -- when just touching the clamping force is 0 and nothing lifts; what is wanted is fingers pressing in and clamping.
# Fingers and thumb must both engage: with the old constants (A=0.075/B=0.055) the thumb was 30mm+ away from the object;
# the four fingers pressing in only pushed the object outward, with no real "pinch" at all.
# Object vertical direction = palm normal direction, so when computing clearance the object half-height lies along the hand frame x axis.
A_FINGER = 0.105      # hand base -> grasp point, along fingertip direction
B_PALM = 0.060        # hand base -> grasp point, along palm normal
GRASP_UP = 0.015      # grasp point raised relative to object center (must == PLACE_CLEARANCE, see _place_target)
HEADING_OFFSET_DEG = 0.0   # flat-grasp heading = grasp point azimuth + this offset
                           # The real robot has a 4.2 deg "taught corridor offset" (linker_hand_flat_heading_offset_deg
                           # in the real-robot reference flat-grasp implementation), a real-machine parameter compensating the taught reference
                           # pose; in simulation object poses are ground truth, so it is not needed; set to 0
APPROACH_LIFT = 0.060      # approach/lift height (relative to grasp pose)
PLACE_LIFT = 0.140         # lift off the table when transferring above the placement point
PLACE_CLEARANCE = 0.012    # clearance between object bottom and table at release (see _place_target).
                           # Higher is safer (closed-loop alignment cannot converge that finely in z), lower is steadier
                           # -- a 9cm-tall cylinder dropped from 15mm tips over and rolls 6cm away once tipped

HAND_OPEN = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
# Closed fist = O6 official fist pose of real-robot hand.close_fist() (same set as the "Fist" preset
# on the server.py page). Thumb rotation must be ~1.3 -- at 0.15 the thumb sticks out entirely beyond the palm and the opposing grasp cannot close;
# the four fingers only push the object away (scanned by tools/fit_grasp.py --thumb).
# Fingers are blocked by the object and stop partway; the position servos press out the clamping force, so full travel is correct.
HAND_CLOSED = [1.30, 0.58, 1.60, 1.60, 1.60, 1.60]
# Tactile threshold for deciding "something is in the hand" after closing fingers (mirrors real-robot hand.check_grasped()):
# contact point count + total contact normal force. Measured when clamped: 3~17 points, total force 0.5~8N (square/box
# faces have many contact points, cylinder line contact has few, so take 3 to cover the worst case); when not clamped: 0~2 points,
# total force ~0 -- the real safety net is "does the object follow the hand after lifting"; these two only reject obvious misses early.
GRASP_CONTACT_MIN = 3
GRASP_FORCE_MIN = 0.3      # N (sum of hand-object contact normal forces)

ARM_VEL = 1.2         # joint command rate limit (rad/s, simulation time)
# Joint rate limit for carrying an object / returning home. The old value 0.14 wasted 6~10 extra seconds per transfer; with
# tactile check, lift verification and return-home verification all retained, six pick/place combinations of red/green blocks and
# the blue cylinder to the right were verified to hold stably. The cylinder still keeps strict alignment accuracy (see _pick_seq).
ARM_VEL_CARRY = 0.30
ARM_ACCEL = 4.0       # max joint acceleration for unloaded trajectories (rad/s^2)
ARM_ACCEL_CARRY = 1.2 # max joint acceleration for loaded trajectories, reducing impact at release/reversal
ARM_TRAJ_MIN_S = 0.30
HAND_VEL = 2.0

# Placement fine adjustment only needs to bring the object into the placement zone and ensure it settles stably after release; it does not pursue overspecified sub-
# millimeter repeated alignment. Once within this threshold, further idle rounds do not improve the landing point and only waste waiting time.
PLACE_ALIGN_STOP_M = 0.012

# Objects: keys are simulation names; aliases let the VLM refer to them in Chinese / short form
OBJECTS: dict[str, dict] = {
    "task_red_cube": {
        "label_zh": "红色方块", "color": "red", "shape": "cube",  # i18n-ok: Chinese label
        "aliases": ["红色方块", "红方块", "红色", "红的", "cube", "red", "red cube", "红色立方体"],  # i18n-ok: Chinese aliases
    },
    "task_green_box": {
        "label_zh": "绿色长方体", "color": "green", "shape": "box",  # i18n-ok: Chinese label
        "aliases": ["绿色长方体", "绿盒子", "绿色方块", "绿色", "绿的", "green", "green box", "绿色积木"],  # i18n-ok: Chinese aliases
    },
    "task_blue_cylinder": {
        "label_zh": "蓝色圆柱", "color": "blue", "shape": "cylinder",  # i18n-ok: Chinese label
        "aliases": ["蓝色圆柱", "蓝圆柱", "蓝瓶子", "蓝色", "蓝的", "cylinder", "blue", "blue cylinder"],  # i18n-ok: Chinese aliases
    },
}

# Placement zones: purely visual markers in the scene (place_left/center/right)
PLACES: dict[str, dict] = {
    "left":   {"label_zh": "左侧", "aliases": ["左", "左边", "左侧", "左手边", "left"]},  # i18n-ok: Chinese label/aliases
    "center": {"label_zh": "中间", "aliases": ["中间", "中央", "中", "center", "middle"]},  # i18n-ok: Chinese label/aliases
    "right":  {"label_zh": "右侧", "aliases": ["右", "右边", "右侧", "右手边", "right"]},  # i18n-ok: Chinese label/aliases
}


def _normalize(text: str) -> str:
    return "".join(ch for ch in (text or "").strip().lower() if ch not in " \t_-")


def resolve_object(text: str) -> str | None:
    """Resolve an object name given by the user/VLM into a simulation body name."""
    key = _normalize(text)
    if not key:
        return None
    for name, meta in OBJECTS.items():
        if key in (_normalize(name), _normalize(meta["label_zh"])):
            return name
        if any(key == _normalize(a) for a in meta["aliases"]):
            return name
    # Loose match: any occurrence of a color word
    for name, meta in OBJECTS.items():
        if meta["color"] in key:
            return name
    for name, meta in OBJECTS.items():
        if key and key in _normalize(meta["label_zh"]):
            return name
    return None


def resolve_place(text: str) -> str | None:
    """Resolve a placement location into a PLACES key."""
    key = _normalize(text)
    if not key:
        return None
    for name, meta in PLACES.items():
        if key == name or key == _normalize(meta["label_zh"]):
            return name
        if any(key == _normalize(a) for a in meta["aliases"]):
            return name
    for name, meta in PLACES.items():
        if key and (key in _normalize(meta["label_zh"]) or _normalize(meta["label_zh"]) in key):
            return name
    return None


# -- Kinematics ------------------------------------------------------------------
class Kinematics:
    """FK/IK for the 6-joint arm (for the embedded model in the equations; no third-party dependencies).

    IK is solved with a **separate MjData**: FK/Jacobian both modify qpos and call mj_forward,
    and doing that directly on the simulation data would corrupt the real state (we have been bitten before).
    """

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        self.m = model
        self.d = data                    # read-only: for live quantities such as objects/contacts
        self.kd = mujoco.MjData(model)   # scratch data used for solving
        # Jacobian buffers: one IK solve computes them thousands of times; allocating a new (3 x nv) array each time is costly
        self._jacp = np.zeros((3, model.nv))
        self._jacr = np.zeros((3, model.nv))
        # The IK hot loop is full of small 6x6 matrix operations; numpy's per-call overhead is the real bottleneck:
        # preallocate the J/A buffers to save two allocations+copies
        self._J = np.zeros((6, ARM_DOF))
        self._A = np.zeros((6, 6))
        self.hand = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, HAND_BODY)
        self.lo = model.jnt_range[:ARM_DOF, 0].copy()
        self.hi = model.jnt_range[:ARM_DOF, 1].copy()
        # Seeds must cover joint1 (base rotation): with all clustered near 0, targets off toward the y direction
        # have no solution (measured: red cube at y=-0.13 directly reported unreachable by 28mm)
        # Random restarts when IK stalls use an independent generator with a fixed seed: the same command sequence must follow the same
        # trajectory -- with global np.random, the same code produced different solutions on two runs, making audit
        # and reproduction a lottery
        self.rng = np.random.default_rng(0)
        self.seeds = [model.key("home").qpos[:ARM_DOF].copy()]
        for q1 in (-1.2, -0.6, 0.0, 0.6, 1.2):
            for q2, q3 in ((1.8, -1.2), (2.1, -1.5), (2.3, -1.7)):
                for q5 in (0.8, 0.0, -0.6):
                    self.seeds.append(np.array([q1, q2, q3, 0.0, q5, 0.0]))
        # Persistent child processes inherit this Kinematics instance (each copy-on-write has its own MjData).
        # Threads cannot be used: the DLS/numpy hot loop is GIL-bound, and measured concurrency was instead 4x slower.
        global _IK_WORKER_KIN, _IK_POOL
        want = int(os.environ.get("PIPER_IK_PROCESSES", str(_IK_POOL_SIZE)))
        if (want > 1 and _IK_POOL is None
                and not mp.current_process().daemon):
            _IK_WORKER_KIN = self
            try:
                _IK_POOL = mp.get_context("fork").Pool(want)
            except Exception as exc:       # noqa: BLE001
                log.warning("IK process pool unavailable, falling back to serial solving: %s", exc)
                _IK_POOL = None

    def fk(self, q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Compute only kinematics, without collision detection.

        mj_forward also runs collision detection (this model has 120 geoms including meshes), hundreds of microseconds per call;
        one IK solve computes FK thousands of times, so using mj_forward would push a single solve to several seconds and block
        the physics loop outright. mj_jacBody only needs xpos/xquat/xmat + cdof; these two functions suffice.
        """
        self.kd.qpos[:ARM_DOF] = q
        mujoco.mj_kinematics(self.m, self.kd)
        mujoco.mj_comPos(self.m, self.kd)
        return self.kd.xpos[self.hand].copy(), self.kd.xquat[self.hand].copy()

    def default_seeds(self) -> list:
        """Default seed table: current configuration / last solution (closer, prioritized) + fixed grid."""
        seeds = [self.d.qpos[:ARM_DOF].copy()]
        if self._last_q is not None:
            seeds.insert(0, self._last_q.copy())
        seeds.extend(self.seeds)
        return seeds

    def _err(self, q, tp, tq, wrot):
        p, qt = self.fk(q)
        e = np.zeros(6)
        e[:3] = tp - p
        r = np.zeros(3)
        mujoco.mju_subQuat(r, tq, qt)
        e[3:] = wrot * r
        return e

    def _err_kin_only(self, q, tp, tq, wrot):
        """Error using only mj_kinematics (for line search).

        mj_comPos (computing composite inertia, the cdof used by the Jacobian) is the biggest cost in IK;
        line search only compares "which step size is better" and does not need cdof -- one mj_comPos at the start of the next iteration
        after accepting a step suffices. Measured: this cuts a single solve from ~32ms to ~10ms.
        """
        self.kd.qpos[:ARM_DOF] = q
        mujoco.mj_kinematics(self.m, self.kd)
        e = np.zeros(6)
        e[:3] = tp - self.kd.xpos[self.hand]
        r = np.zeros(3)
        mujoco.mju_subQuat(r, tq, self.kd.xquat[self.hand])
        e[3:] = wrot * r
        return e

    # Cost for solution selection: position error (m) + ROT_TO_M * orientation error (rad).
    # Do not use the norm of the 6D error vector -- there 0.11rad equals 11cm, which would rank
    # "12cm position error but accurate rotation" as better, making the grasp miss entirely.
    ROT_TO_M = 0.08          # 0.1rad orientation error ~= 8mm position error
    LIMIT_MARGIN = 0.15      # penalize solutions closer than this many rad to a joint limit
    LIMIT_TO_M = 0.06        # cost of hugging a joint limit (m/rad): wrist j5 only has kp=10,
                             # when pinned at the limit the position servo cannot pull it, so residual error persists

    # Time budget for a single IK solve (seconds). Multi-seed search runs dozens of seeds x hundreds of iterations; targets
    # outside the table that are "just barely reachable" can run through the whole seed table -- measured worst case 4.2s,
    # and IK is called in the physics loop, stalling the entire simulation: window stutter, MJPEG dropped frames,
    # choppy recorded video. On timeout return the current best solution; MoveArm already judges reachability by error,
    # so a slightly off solution can still proceed (real-robot servos are also slightly off).
    SOLVE_BUDGET_S = 5.0
    # Upper bound for **all** IK solves combined in one update(), scaled by **simulation time**:
    # per 1ms of simulation time advanced, allow IK_BUDGET_RATIO ms of wall-clock IK solving.
    # A fixed wall-clock number does not work -- the server ticks every 2ms, offline replay every 10ms; with a fixed value
    # "how many seeds solved / how much simulation time advanced" differs 5x between the two rates, yielding 9/9 vs 7/9.
    IK_BUDGET_RATIO = 1000.0
    ROUND_BUDGET_S = 5.0       # fallback cap (at most this many seconds per round)

    def _solve_with_pool(self, tp, tq, wrot, iters, seeds, offset=0):
        """Evaluate in parallel the seeds the original one-second budget could scan, pick the best, then refine orientation.

        Each seed has its own random-restart sequence fixed by call order, so the same seed gives a deterministic
        result in the process pool. The caller passes only the first 22 seeds that the original could scan within the 1s
        budget; each seed originally took ~48ms, and with 8 cores in parallel the whole step drops from ~1s to ~0.2s.
        Results are written back as the warm seed and refined with orientation-weighted targets to keep subsequent Cartesian alignment accurate.
        """
        global _IK_POOL, _IK_WORKER_KIN
        best_q, best_e, best_score = None, None, float("inf")
        last_idx = offset - 1
        try:
            for start in range(0, len(seeds), _IK_POOL._processes):
                batch = list(enumerate(seeds, start=offset))[start:start + _IK_POOL._processes]
                tasks = [(i, tp, tq, s, wrot, iters) for i, s in batch]
                results = _IK_POOL.map(_ik_worker, tasks, chunksize=1)
                for idx, q, e in results:
                    last_idx = idx
                    margin = np.minimum(q - self.lo, self.hi - q)
                    penalty = float(np.maximum(0.0, self.LIMIT_MARGIN - margin).sum())
                    score = float(np.linalg.norm(e[:3]) + self.ROT_TO_M * np.linalg.norm(e[3:])
                                  + self.LIMIT_TO_M * penalty)
                    if score < best_score:
                        best_q, best_e, best_score = q, e, score
                # The first 22 seeds are what the old one-second budget usually covered; evaluate only this group first.
                # As long as this group's solution reaches 10mm position and within 0.14rad orientation error, it is enough for
                # all MoveArm uses (the tightest rtol is 0.15); later closed-loop alignment refines further.
                # Do not scan the remaining 24 seeds just to squeeze another 0.03rad of orientation --
                # measured, that drags per-waypoint blocking from ~0.23s to ~0.43s, adding seconds to a single pick
                # and making the live view stutter. Only when this group is truly poor fall back to scanning the full table,
                # preventing a half-finished solution from being reported as "unreachable" (26mm/0.13rad false unreachable occurred).
                if (start + _IK_POOL._processes >= 22 and best_e is not None
                        and np.linalg.norm(best_e[:3]) <= 0.010
                        and np.linalg.norm(best_e[3:]) <= 0.14):
                    break
        except Exception as exc:           # noqa: BLE001
            log.warning("IK process pool call failed, falling back to serial: %s", exc)
            try:
                _IK_POOL.terminate()
            except Exception:
                pass
            _IK_POOL = None
            _IK_WORKER_KIN = None
            self.rng = np.random.default_rng(0)
            return None
        # Parallel evaluation usually gives a good position, but orientation may stop at 0.03~0.06rad.
        # The original serial path does one orientation refinement after scanning/truncation; add the same stage here,
        # otherwise the palm-cavity-to-fingertip direction is off by a few degrees and the subsequent descent pushes the object away.
        if (best_q is not None and np.linalg.norm(best_e[3:]) > 3e-2):
            q2, e2 = self._solve_one(tp, tq, best_q, max(wrot, 4.0), 250)
            if (np.linalg.norm(e2[:3]) <= max(np.linalg.norm(best_e[:3]), 0.012)
                    and np.linalg.norm(e2[3:]) < np.linalg.norm(best_e[3:])):
                best_q, best_e = q2, e2
        self.last_seed_index = last_idx + 1
        # All candidates in this group are evaluated and refined; record the global best among them as the warm seed;
        # skipping this update causes precision drift at later waypoints (alignment/unreachable failures measured).
        self._last_q = best_q
        self.scan_complete = True
        self.last_truncated = False
        return best_q, float(np.linalg.norm(best_e[:3])), float(np.linalg.norm(best_e[3:]))

    def solve(self, tp, tq, wrot: float = 0.5, iters: int = 300,
              budget_s: float | None = None, seeds: list | None = None,
              seed_start: int = 0):
        """Return (q, pos_err_m, rot_err_rad). Best over multiple seeds, position prioritized.

        budget_s:   wall-clock budget for this solve; on expiry return the best solution so far.
        seeds:      seed table; when resuming across frames the caller passes a **fixed** one -- the default table's
                    first two entries are "current configuration/last solution" and change after every solve, desyncing the cursor.
        seed_start: index of the first seed to scan (with last_seed_index for "cross-frame resume":
                    spend only tens of ms per frame; if not solved, continue scanning next frame, keeping both frame rate and precision).
        """
        tp = np.asarray(tp, dtype=float)
        tq = np.asarray(tq, dtype=float)
        now = time.perf_counter()
        deadline = now + (self.SOLVE_BUDGET_S if budget_s is None else budget_s)
        if self.round_deadline is not None:
            deadline = min(deadline, self.round_deadline)
            if deadline <= now:
                deadline = now + 1e-4    # round budget exhausted: stop scanning, continue next frame
        # Order seeds by "close to current configuration": joint-space interpolation travels the straight line from first solution to target;
        # if the solved configuration is far from current, the interpolation path sweeps a wide arc in Cartesian space
        # (measured: it sweeps over the object and knocks it over). Try the current configuration first and stop on convergence.
        if seeds is None:
            seeds = self.default_seeds()
        if _IK_POOL is not None and seed_start == 0 and len(seeds) > 0:
            # Under the original 1s budget usually about the first 22 seeds were actually reached. Parallelism finishes this part in ~0.15s;
            # only if this group is still clearly poor continue evaluating the remaining seeds as a reliable fallback.
            parallel = self._solve_with_pool(tp, tq, wrot, iters, seeds)
            if parallel is not None:
                return parallel
        best_q, best_e, best_score = None, None, float("inf")
        self.last_seed_index = len(seeds)
        self.scan_complete = True
        if seed_start >= len(seeds):
            # Cursor is past the end of the table (previous round scanned it all): evaluate the current configuration as a result
            # so the caller sees the real error instead of receiving None and crashing
            best_q = np.clip(self.d.qpos[:ARM_DOF].copy(), self.lo, self.hi)
            best_e = self._err(best_q, tp, tq, wrot)
            self.last_truncated = False
            return best_q, float(np.linalg.norm(best_e[:3])), float(np.linalg.norm(best_e[3:]))
        for i in range(seed_start, len(seeds)):
            if time.perf_counter() > deadline:
                # Budget reached: **must not** count the current seed as scanned -- it has not run a single iteration.
                # If marked scanned, the next resume skips it, throwing a seed away (measured: several consecutive
                # budget-exhausted frames "scanned" the whole seed table without actually solving any, making the grasp miss entirely)
                self.last_seed_index = i
                self.scan_complete = False
                break
            seed = seeds[i]
            q, e = self._solve_one(tp, tq, seed, wrot, iters, deadline)
            self.last_seed_index = i + 1     # this seed is done (even if only partially solved)
            margin = np.minimum(q - self.lo, self.hi - q)
            penalty = float(np.maximum(0.0, self.LIMIT_MARGIN - margin).sum())
            score = float(np.linalg.norm(e[:3]) + self.ROT_TO_M * np.linalg.norm(e[3:])
                          + self.LIMIT_TO_M * penalty)
            if score < best_score:
                best_q, best_e, best_score = q, e, score
            if np.linalg.norm(e[:3]) < 6e-3 and np.linalg.norm(e[3:]) < 2.5e-2:
                break            # stop when good enough (MoveArm reachability is 22mm/0.30rad)

        # Orientation refinement: multi-seed search favors "accurate position" and sometimes returns a solution with very accurate position but orientation off
        # by 0.1rad+ -- palm orientation off by 7 deg puts fingertips off by 1cm, sliding right past the object.
        # Here, start from the previous solution and iterate again with an orientation-weighted objective; accept the position
        # as long as it does not degrade.
        if (best_q is not None and np.linalg.norm(best_e[3:]) > 3e-2
                and time.perf_counter() < deadline):
            q2, e2 = self._solve_one(tp, tq, best_q, max(wrot, 4.0), 250, deadline)
            if (np.linalg.norm(e2[:3]) <= max(np.linalg.norm(best_e[:3]), 0.012)
                    and np.linalg.norm(e2[3:]) < np.linalg.norm(best_e[3:])):
                best_q, best_e = q2, e2
        # Only a "fully scanned table" result is fit to be the warm seed for the next step: solutions returned on truncation are often only
        # half-converged; using one as the first seed biases every later step (measured drifting all the way to "unreachable")
        if self.scan_complete:
            self._last_q = best_q
        # Was this solve truncated by the budget? (MoveArm uses this to decide whether to continue solving next frame)
        self.last_truncated = time.perf_counter() >= deadline - 1e-9
        return best_q, float(np.linalg.norm(best_e[:3])), float(np.linalg.norm(best_e[3:]))

    _last_q: np.ndarray | None = None
    last_truncated = False                # whether the last solve() was truncated by the budget
    last_seed_index = 0                   # index of the last scanned seed (for cross-frame resume)
    round_deadline: float | None = None   # total IK deadline for this round's update()
    scan_complete = True                  # whether the last solve() finished scanning the seed table

    def _solve_one(self, tp, tq, seed, wrot, iters, deadline=None):
        q = np.clip(np.array(seed, dtype=float), self.lo, self.hi)
        e = self._err(q, tp, tq, wrot)
        cost = float(e @ e)
        best_q, best_cost = q.copy(), cost
        lam, stall = 0.08, 0
        for _iter in range(iters):
            if deadline is not None and (_iter & 7) == 0 and time.perf_counter() > deadline:
                break            # budget reached: return the best solution so far in this iteration
            # Line search only ran mj_kinematics; add mj_comPos here so cdof matches the current q
            mujoco.mj_comPos(self.m, self.kd)
            jacp, jacr = self._jacp, self._jacr
            mujoco.mj_jacBody(self.m, self.kd, jacp, jacr, self.hand)
            J = self._J
            J[:3, :] = jacp[:, :ARM_DOF]
            J[3:, :] = wrot * jacr[:, :ARM_DOF]
            A = self._A
            np.matmul(J, J.T, out=A)
            A[0, 0] += lam * lam; A[1, 1] += lam * lam; A[2, 2] += lam * lam
            A[3, 3] += lam * lam; A[4, 4] += lam * lam; A[5, 5] += lam * lam
            dq = J.T @ np.linalg.solve(A, e)
            n = float(np.linalg.norm(dq))
            if n > 0.3:
                dq *= 0.3 / n
            improved = False
            for alpha in (1.0, 0.5, 0.25, 0.1):
                qn = np.clip(q + alpha * dq, self.lo, self.hi)
                en = self._err_kin_only(qn, tp, tq, wrot)
                cn = float(en @ en)
                if cn < cost - 1e-12:
                    q, e, cost, improved = qn, en, cn, True
                    break
            if improved:
                if cost < best_cost:
                    best_q, best_cost = q.copy(), cost
                lam, stall = max(lam * 0.7, 0.02), 0
            else:
                lam = min(lam * 2, 5.0)
                stall += 1
                if stall > 20:
                    q = np.clip(best_q + self.rng.uniform(-0.8, 0.8, ARM_DOF), self.lo, self.hi)
                    e = self._err(q, tp, tq, wrot)
                    cost, lam, stall = float(e @ e), 0.08, 0
            if np.linalg.norm(e[:3]) < 5e-4 and np.linalg.norm(e[3:]) < 5e-3:
                return q, e
        return best_q, self._err(best_q, tp, tq, wrot)

    @staticmethod
    def grasp_frame(theta: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Flat-grasp frame: returns (quat, ez, ex).

        ez = fingertip direction (horizontal, along azimuth theta), ex = palm normal (vertical down).

        Corresponds to the real-robot "horizontal enveloping grasp" in the reference flat-grasp implementation: with a dexterous hand at the end effector
        we cannot use a fingertips-down vertical pose; instead J5/J6 are pinned to the taught values and the **palm lies flat (parallel to the table)**,
        and the hand approaches horizontally from the side, enclosing the object in the palm cavity before closing.
        """
        ex = np.array([0.0, 0.0, -1.0])
        ez = np.array([math.cos(theta), math.sin(theta), 0.0])
        ey = np.cross(ez, ex)
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, np.column_stack([ex, ey, ez]).flatten())
        return quat, ez, ex

    @staticmethod
    def heading_for(p_obj) -> float:
        """Flat-grasp heading = grasp point azimuth + taught offset (same rule as the real robot)."""
        p = np.asarray(p_obj, dtype=float)
        return math.atan2(p[1], p[0]) + math.radians(HEADING_OFFSET_DEG)

    def grasp_offset(self, obj: str | None = None) -> tuple[float, float]:
        """Grasp point for this object (A along fingertips, B along palm normal)."""
        if obj and obj in OBJECTS and "grasp" in OBJECTS[obj]:
            return OBJECTS[obj]["grasp"]
        return A_FINGER, B_PALM

    def hand_for_object(self, p_obj, lift: float = 0.0, grasp_up: float | None = None,
                        obj: str | None = None):
        """Inverse-solve the hand base target pose from the object position (flat-palm grasp pose).

        lift:     world-frame +Z lift (for approach/transfer points)
        grasp_up: how much to raise the grasp contact point relative to the object center; defaults to GRASP_UP;
                  pass 0 when placing -- the object should then be at resting height and not raised further.
        """
        p = np.asarray(p_obj, dtype=float)
        quat, ez, ex = self.grasp_frame(self.heading_for(p))
        up = GRASP_UP if grasp_up is None else grasp_up
        a, b = self.grasp_offset(obj)
        grasp_pt = p + np.array([0.0, 0.0, lift + up])
        return grasp_pt - a * ez - b * ex, quat


# -- Motion steps -----------------------------------------------------------------
class MotionError(RuntimeError):
    """Action cannot complete (target unreachable / timeout). Caught by update(), which sets the task to FAILED."""


class _Step:
    """One phase of the state machine: tick() returns True when complete."""

    name = "step"

    def __init__(self, timeout: float = 15.0) -> None:
        self.timeout = timeout
        self.t0 = None

    def tick(self, ctl: "Manipulator", dt: float, nsteps: int) -> bool:
        raise NotImplementedError

    def expired(self, ctl: "Manipulator", dt: float) -> bool:
        if self.t0 is None:
            self.t0 = ctl.sim_time
        return (ctl.sim_time - self.t0) > self.timeout


class MoveArm(_Step):
    # Cross-frame IK resume: the seed table has ~50 seeds at 30ms each -- if one frame cannot finish, the next frame **resumes
    # from the breakpoint**, and "do not accept the current result until the whole table is scanned", so precision is identical to unlimited time,
    # only this step starts tens of milliseconds later; the only limit is "max wall-clock time spent on IK per frame"
    SOLVE_TRIES = 120
    SOLVE_BUDGET = 0.10         # wall-clock budget for IK per frame (seconds)

    """Solve IK and interpolate the arm to the target hand base pose.

    Position actuators at the wrist (kp=10/40) have steady-state error: with only the proportional term, joints stop 0.03~0.07rad away from target.
    Here a slow integral term on joint error (anti-windup clamp +/-0.15rad) is added to the command, reducing steady-state error to <5mrad
    without modifying the official MJCF actuator parameters.
    """

    # Integral compensation: wrist j5 (kp=10) has ~0.05rad steady-state error with hand payload; compensating it brings the command
    # closer to target. But it is itself a slow limit-cycle source -- measured, joint velocity at rest stays at
    # 0.08~0.10rad/s (visible slight jitter). Landing accuracy is now guaranteed by post-grasp Cartesian closed-loop
    # alignment, not by this, so it is off by default (RATE=0). To re-enable, set RATE to 0.5.
    BIAS_LIMIT = 0.06
    BIAS_RATE = 0.0          # 1/s

    def __init__(self, pose_fn, tol: float = 0.010, rtol: float = 0.10,
                 timeout: float = 15.0, reach_tol: float = 0.022,
                 contact_stop_obj: str | None = None, soft: bool = False,
                 preset_q=None, plan_only: bool = False):
        super().__init__(timeout)
        self.pose_fn = pose_fn
        self.seed_list = None       # seed table fixed for this step
        self.seed_cursor = 0        # number of seeds scanned (cross-frame resume)
        self.cand_i = 0             # index of candidate pose currently being tried
        self.tries = 0
        self.tol, self.rtol = tol, rtol
        self.reach_tol = reach_tol
        self.contact_stop_obj = contact_stop_obj
        # soft: finishing actions (retract/lift); slightly short of target is not a task failure
        self.soft = soft
        self.q = None if preset_q is None else np.asarray(preset_q, dtype=float).copy()
        # plan_only: only solve the target configuration in the background, do not drive the arm; used for Cartesian straight-line
        # trajectories to solve the endpoint once; physics and HTTP loops keep running during solving.
        self.plan_only = plan_only
        self._ik_thread = None
        self._ik_result = None
        self._ik_candidates = []
        self._ik_best = None

    SOLVE_BUDGET = 1.0         # wall-clock limit for a single solve in the background thread (seconds); normally done in 30ms

    def _launch_ik(self, ctl):
        """Start a full solve in a background thread; the physics loop only polls and no longer waits for the process pool."""
        tp, tq = self._ik_candidates[self.cand_i]
        self._ik_result = None

        def _work():
            try:
                self._ik_result = ("ok", ctl.kin.solve(tp, tq))
            except BaseException as exc:  # noqa: BLE001
                self._ik_result = ("error", exc)

        self._ik_thread = threading.Thread(target=_work, name="piper-ik-request", daemon=True)
        self._ik_thread.start()

    def tick(self, ctl, dt, nsteps):
        if self.q is None:
            if self._ik_thread is None:
                cands = self.pose_fn()
                if not isinstance(cands, list):
                    cands = [cands]
                self._ik_candidates = [(np.asarray(tp, dtype=float), np.asarray(tq, dtype=float))
                                       for tp, tq in cands]
                self.cand_i = 0
                self._ik_best = None
                if not self._ik_candidates:
                    raise MotionError("IK returned no candidate poses")
                self._launch_ik(ctl)
                return False
            if self._ik_thread.is_alive():
                return False
            outcome = self._ik_result
            self._ik_thread = None
            if not outcome:
                raise MotionError("IK thread returned no result")
            if outcome[0] == "error":
                raise MotionError(f"IK failed: {outcome[1]}")
            q, pe, re = outcome[1]
            if self._ik_best is None or pe < self._ik_best[0]:
                self._ik_best = (pe, q, pe, re)
            if pe <= self.reach_tol and re <= self.rtol:
                self.q = np.asarray(q, dtype=float).copy()
            else:
                self.cand_i += 1
                if self.cand_i < len(self._ik_candidates):
                    self._launch_ik(ctl)
                    return False
                _, q_best, pe_best, re_best = self._ik_best
                if pe_best > self.reach_tol or re_best > self.rtol:
                    raise MotionError(
                        f"Target pose unreachable (position error {pe_best*1000:.0f}mm, orientation error {re_best:.2f}rad): "
                        f"the target point should be within the arm workspace")
                self.q = np.asarray(q_best, dtype=float).copy()
        if self.plan_only:
            return True
        # Motion execution is unified in the C2 trajectory: a quintic polynomial accelerates smoothly from rest to the rate limit, then smoothly
        # decelerates to the target, replacing the old slew's "instant full speed/instant stop". The endpoint is held while waiting for
        # physical joints to arrive (key point), but no longer chases point-by-point at constant speed or waits for qvel<0.03 at each point.
        if not hasattr(self, "_trajectory"):
            self._trajectory = ArmTrajectory(
                [ctl.d.qpos[:ARM_DOF].copy(), self.q],
                tol=min(0.050, self.tol), vtol=0.03, soft=self.soft)
        return self._trajectory.tick(ctl, dt, nsteps)


class ArmTrajectory(_Step):
    """C2 continuous joint trajectory: traverse multiple waypoints in one go, without forcing a full stop at intermediate waypoints.

    Differences from the old implementation:
      * Position commands no longer chase point-by-point with constant-speed slew or wait for qvel<0.03 at each point. The old way made every segment
        a square-wave velocity, with acceleration near an impulse at starts/stops, and a run stopped a dozen-plus times.
      * Both ends use quintic polynomial time scaling (v=a=0); multiple waypoints use a clamped cubic spline with zero end slopes,
        parameterized by joint arc length and composed with the same quintic time scaling. The whole
        q(t) is velocity/acceleration continuous at interior waypoints, with no acceleration jump at start/end.
      * First compute the minimum duration from the max joint velocity and max joint acceleration budgets, then issue q_ref(t).
        Intermediate waypoints are only passed through, not checked or waited for.

    The endpoint is still a key point: after the reference trajectory ends, hold the endpoint command and wait for physical joints to catch up before handing
    over to the next step (or the caller continues with closed-loop alignment).
    """

    def __init__(self, knots, speed=None, accel=None, tol=0.035,
                 vtol=0.03, soft=False):
        super().__init__(timeout=30.0)
        self.raw_knots = [np.asarray(q, dtype=float).copy() for q in knots]
        self.speed = speed
        self.accel = accel
        self.tol = tol
        self.vtol = vtol
        self.soft = soft
        self.started = False
        self.q_final = None
        self.T = 0.0

    @staticmethod
    def _quintic(tau):
        tau = float(np.clip(tau, 0.0, 1.0))
        s = tau * tau * tau * (10.0 + tau * (-15.0 + 6.0 * tau))
        ds = 30.0 * tau * tau * (1.0 - tau) * (1.0 - tau)
        dds = 60.0 * tau * (1.0 - tau) * (1.0 - 2.0 * tau)
        return s, ds, dds

    def _start(self, ctl):
        self.started = True
        self.t0 = ctl.sim_time
        qs = [np.asarray(ctl.d.qpos[:ARM_DOF], dtype=float).copy()]
        for q in self.raw_knots:
            q = np.asarray(q, dtype=float)
            if float(np.max(np.abs(q - qs[-1]))) > 1e-6:
                qs.append(q.copy())
        self.qs = qs
        self.q_final = qs[-1].copy()
        if self.speed is None:
            self.speed = ARM_VEL_CARRY if ctl.held else ARM_VEL
        if self.accel is None:
            self.accel = ARM_ACCEL_CARRY if ctl.held else ARM_ACCEL
        if len(qs) == 1:
            self.T = 0.0
            self.mode = "hold"
            self.timeout = 1.0
            return
        if len(qs) == 2:
            self.mode = "quintic"
            self.delta = qs[1] - qs[0]
            maxd = float(np.max(np.abs(self.delta)))
            # For 10t^3-15t^4+6t^5, |s'|max=1.875, |s''|max=5.7735
            self.T = max(ARM_TRAJ_MIN_S, 1.875 * maxd / self.speed,
                         np.sqrt(5.7735 * maxd / self.accel))
            self.timeout = self.T + 3.0
            return
        # Multiple waypoints: q(u) is a C2 clamped spline with zero end slopes; u is distributed by joint-space arc length.
        deltas = np.diff(np.asarray(qs), axis=0)
        seg_dist = np.max(np.abs(deltas), axis=1)
        cum = np.concatenate(([0.0], np.cumsum(seg_dist)))
        self.u = cum / cum[-1]
        n = len(qs)
        self.h = np.diff(self.u)
        A = np.zeros((n - 2, n - 2))
        rhs = np.zeros((n - 2, ARM_DOF))
        for r, i in enumerate(range(1, n - 1)):
            hp, hn = self.h[i - 1], self.h[i]
            if r > 0:
                A[r, r - 1] = hn
            A[r, r] = 2.0 * (hp + hn)
            if r < n - 3:
                A[r, r + 1] = hp
            rhs[r] = 3.0 * ((hp / hn) * deltas[i] + (hn / hp) * deltas[i - 1])
        interior = np.linalg.solve(A, rhs)
        self.slopes = np.zeros((n, ARM_DOF))
        self.slopes[1:-1] = interior
        self.mode = "spline"
        # First scan q_u/q_uu at unit total duration T=1 to directly obtain the required minimum duration.
        vcoef = 0.0
        acoef = 0.0
        for tau in np.linspace(0.0, 1.0, 401):
            s, ds, dds = self._quintic(tau)
            _, qu, quu = self._spline(s)
            v = np.abs(qu) * ds
            a = np.abs(quu) * ds * ds + np.abs(qu) * abs(dds)
            vcoef = max(vcoef, float(np.max(v)))
            acoef = max(acoef, float(np.max(a)))
        self.T = max(ARM_TRAJ_MIN_S, vcoef / self.speed,
                     np.sqrt(acoef / self.accel))
        self.timeout = self.T + 3.0

    def _spline(self, u):
        i = int(np.searchsorted(self.u, u, side="right") - 1)
        i = max(0, min(i, len(self.h) - 1))
        h = self.h[i]
        s = (u - self.u[i]) / h
        s = float(np.clip(s, 0.0, 1.0))
        s2, s3 = s * s, s * s * s
        q0, q1 = self.qs[i], self.qs[i + 1]
        m0, m1 = self.slopes[i], self.slopes[i + 1]
        q = ((2 * s3 - 3 * s2 + 1) * q0 + (s3 - 2 * s2 + s) * h * m0
             + (-2 * s3 + 3 * s2) * q1 + (s3 - s2) * h * m1)
        qu = ((6 * s2 - 6 * s) * q0 + (3 * s2 - 4 * s + 1) * h * m0
              + (-6 * s2 + 6 * s) * q1 + (3 * s2 - 2 * s) * h * m1) / h
        quu = ((12 * s - 6) * q0 + (6 * s - 4) * h * m0
               + (-12 * s + 6) * q1 + (6 * s - 2) * h * m1) / (h * h)
        return q, qu, quu

    def _reference(self, elapsed):
        if self.mode == "hold":
            return self.q_final.copy()
        if self.T <= 0.0:
            return self.q_final.copy()
        tau = float(np.clip(elapsed / self.T, 0.0, 1.0))
        s, _, _ = self._quintic(tau)
        if self.mode == "quintic":
            return self.qs[0] + self.delta * s
        q, _, _ = self._spline(s)
        return q

    def tick(self, ctl, dt, nsteps):
        if not self.started:
            self._start(ctl)
        elapsed = ctl.sim_time - self.t0
        qref = self._reference(elapsed)
        ctl.d.ctrl[:ARM_DOF] = np.clip(
            qref + ctl.arm_bias, ctl.kin.lo, ctl.kin.hi)
        if elapsed < self.T:
            return False
        qerr = float(np.max(np.abs(ctl.d.qpos[:ARM_DOF] - self.q_final)))
        verr = float(np.max(np.abs(ctl.d.qvel[:ARM_DOF])))
        if qerr <= self.tol and verr <= self.vtol:
            return True
        if self.expired(ctl, dt):
            if self.soft:
                log.warning("Continuous trajectory endpoint not fully reached (joint residual %.3frad), ignoring", qerr)
                return True
            raise MotionError(f"Continuous trajectory endpoint timed out (joint residual {qerr:.3f}rad)")
        return False


class SetHand(_Step):
    def __init__(self, target, settle: float = 0.5, timeout: float = 6.0):
        super().__init__(timeout)
        self.target = list(target)
        self.settle = settle
        self.done_at = None

    def tick(self, ctl, dt, nsteps):
        ctl.slew_hand(self.target, nsteps)
        if np.abs(ctl.d.ctrl[6:12] - np.array(self.target)).max() < 1e-3:
            if self.done_at is None:
                self.done_at = ctl.sim_time
            if ctl.sim_time - self.done_at >= self.settle:
                return True
        if self.expired(ctl, dt):
            raise MotionError("Hand motion timed out")
        return False


class GoHome(_Step):
    """Finish by returning home (the real-robot reference flat-grasp implementation likewise calls move_to_home at the end of every round).

    Otherwise the hand stops next to the placement point, brushing the just-placed object -- measured penetration from a few tenths of a millimeter to several mm.
    Failure of this finishing action is not a task failure.
    """

    def __init__(self, timeout: float = 30.0):
        # Loaded return is rate-limited to 0.14rad/s; a large-angle return may exceed 15s; the old timeout could end
        # the task early while the hand was still moving and not yet at home, leaving later slippage unverified.
        super().__init__(timeout)

    def tick(self, ctl, dt, nsteps):
        if not hasattr(self, "_trajectory"):
            self._trajectory = ArmTrajectory(
                [ctl.d.qpos[:ARM_DOF].copy(), ctl.park_q.copy()],
                tol=0.050, vtol=0.03, soft=True)
        return self._trajectory.tick(ctl, dt, nsteps)


class CheckGrasp(_Step):
    """The "tactile check" after closing the fist -- mirrors real-robot hand.check_grasped().

    The real robot reads pressure from fingertip tactile sensors; here the equivalent is the contact point count and
    total normal force between fingers/thumb and the object. Checking only "how far the object center is from the palm cavity center" would classify "fingers hovering 14mm outside the object"
    as grasped -- that is exactly the source of objects being "sucked" through mid-air in the video.

    Both criteria are hard criteria (not holding means failure, same as real-robot check_grasped() returning false):
    the object must lie near the palm cavity, and fingers/thumb must actually press on it.
    """

    def __init__(self, obj: str, tol: float = 0.055,
                 min_contacts: int = GRASP_CONTACT_MIN, min_force: float = GRASP_FORCE_MIN):
        super().__init__(timeout=1.0)
        self.obj = obj
        self.tol = tol
        self.min_contacts = min_contacts
        self.min_force = min_force
        self.dist = 0.0
        self.contacts = 0
        self.force = 0.0

    def tick(self, ctl, dt, nsteps):
        self.contacts = ctl.object_hand_contacts(self.obj)
        self.dist = ctl.object_in_palm_distance(self.obj)
        self.force = ctl.object_hand_force(self.obj)
        if self.dist > self.tol:
            raise MotionError(
                f"After closing the fist the object is not in the palm cavity (offset {self.dist*1000:.0f}mm > {self.tol*1000:.0f}mm): "
                f"the hand did not reach the grasp pose")
        if self.contacts < self.min_contacts or self.force < self.min_force:
            raise MotionError(
                f"Tactile check failed: hand-object contacts {self.contacts} points (expected >= {self.min_contacts}), "
                f"normal force {self.force:.2f}N (expected >= {self.min_force}N) -- not clamped")
        log.info("Tactile check: %d contacts, normal force %.2fN", self.contacts, self.force)
        return True


class VerifyLift(_Step):
    """After lifting, verify whether the object really follows the hand (check following, not absolute height)."""

    def __init__(self, obj: str, min_rise: float = 0.015):
        super().__init__(timeout=1.0)
        self.obj = obj
        self.min_rise = min_rise
        self.rise = 0.0
        self.hand_rise = 0.0

    def tick(self, ctl, dt, nsteps):
        self.rise = ctl.object_rise(self.obj)
        self.hand_rise = ctl.hand_rise()
        return True


class Release(_Step):
    """Release: only clears the "holding something in hand" state.

    How the object falls is decided by physics -- after opening the hand it rests on the fingertips; once the fingers open
    (the small 0.1Nm clamping force disappears) it falls onto the table by itself; no constraint needs releasing.
    """

    def __init__(self, obj: str):
        super().__init__(timeout=1.0)
        self.obj = obj

    def tick(self, ctl, dt, nsteps):
        ctl.held = None
        return True


# -- Manipulator -----------------------------------------------------------------
class Manipulator:
    """Pick/place backend inside the simulation process. update() is called by the physics loop while holding the lock."""

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData, lock) -> None:
        self.m, self.d, self.lock = model, data, lock
        self.kin = Kinematics(model, data)
        self.kin.round_deadline = None      # reset on every update()
        self.sim_time = 0.0
        self.tasks: dict[str, dict] = {}
        self._order: list[str] = []
        self._running: str | None = None
        self._steps = None
        self._step = None

        # Hand geometry (including all finger links) -> used for contact checks
        hand_ids = {mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, HAND_BODY)}
        changed = True
        while changed:                              # expand subtree
            changed = False
            for b in range(model.nbody):
                if b not in hand_ids and model.body_parentid[b] in hand_ids:
                    hand_ids.add(b)
                    changed = True
        self.hand_bodies = hand_ids
        self.hand_geoms = {g for g in range(model.ngeom)
                           if model.geom_bodyid[g] in hand_ids}

        self.obj_body = {n: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, n) for n in OBJECTS}
        self.obj_geom = {n: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, n + "_geom") for n in OBJECTS}
        self.obj_jnt = {n: model.body_jntadr[bid] for n, bid in self.obj_body.items()}
        self.obj_dof = {n: model.jnt_dofadr[j] for n, j in self.obj_jnt.items()}
        # Placement zone centers: take model default pose (body is a direct child of world, body_pos is the world coordinate);
        # cannot use data.xpos -- mj_forward has not run yet at construction
        self.place_pos = {p: model.body_pos[
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"place_{p}")].copy()
            for p in PLACES}
        self.held: str | None = None       # object currently in hand (finger friction clamping)

        self.park_q = model.key("home").qpos[:ARM_DOF].copy()
        # Integral steady-state error compensation for arm position actuators (persists across MoveArm steps, see MoveArm.tick)
        self.arm_bias = np.zeros(ARM_DOF)
        self._slew_budget = 0.0
        self._slew_budget_hand = 0.0

        # Table height: when placing, object center must land at table + object half-height, otherwise it presses into the table and
        # is bounced away by the solver at release (cylinder is 5cm tall; placing at a fixed height would push it 1cm into the table)
        table_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "work_table")
        table_gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "table_top")
        self.table_geom = table_gid
        self.table_z = float(model.body_pos[table_bid][2] + model.geom_size[table_gid][2])


    def object_half_height(self, obj: str) -> float:
        gid = self.obj_geom[obj]
        size = self.m.geom_size[gid]
        return float(size[2] if self.m.geom_type[gid] == mujoco.mjtGeom.mjGEOM_BOX else size[1])

    # -- State queries -------------------------------------------------------------
    def object_pos(self, obj: str) -> np.ndarray:
        return self.d.xpos[self.obj_body[obj]].copy()

    def object_quat(self, obj: str) -> np.ndarray:
        return self.d.xquat[self.obj_body[obj]].copy()

    def object_hand_contacts(self, obj: str) -> int:
        g = self.obj_geom[obj]
        n = 0
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            if (c.geom1 == g and c.geom2 in self.hand_geoms) or \
               (c.geom2 == g and c.geom1 in self.hand_geoms):
                n += 1
        return n

    def object_hand_force(self, obj: str) -> float:
        """Total normal force of hand-object contacts (N) -- the "pressure" source for the tactile check.

        Contact force must take component 0 (normal) in the contact frame, not the magnitude of the summed force vector:
        if tangential friction were included, fingers merely resting and sliding on the object would meet the threshold.
        """
        g = self.obj_geom[obj]
        total = 0.0
        buf = np.zeros(6)
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            if (c.geom1 == g and c.geom2 in self.hand_geoms) or \
               (c.geom2 == g and c.geom1 in self.hand_geoms):
                mujoco.mj_contactForce(self.m, self.d, i, buf)
                total += abs(float(buf[0]))
        return total

    def object_on_table(self, obj: str) -> bool:
        """Whether the object is actually supported by the table, rather than guessing from z below some large threshold.

        A task object counts as on the table only when its bottom face has active contact with table_top. While clamped by the hand or
        stuck hovering between fingers, z may still be below 0.30m; the old criterion misreported those as on_table.
        """
        g = self.obj_geom[obj]
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            if (c.geom1 == g and c.geom2 == self.table_geom) or \
               (c.geom2 == g and c.geom1 == self.table_geom):
                return True
        # Right after reset, when only mj_forward was called, a cylinder exactly tangent to the table may not yet have
        # generated contact points (only after the first physics step). Use resting height as a no-contact geometric fallback;
        # objects hovering more than 3mm above the table will not match.
        z = float(self.d.xpos[self.obj_body[obj]][2])
        return z - self.object_half_height(obj) <= self.table_z + 0.003

    def object_rise(self, obj: str) -> float:
        return float(self.d.xpos[self.obj_body[obj]][2] - self._lift_base.get(obj, 0.0))

    def hand_rise(self) -> float:
        return float(self.d.xpos[self.kin.hand][2] - self._lift_base.get("__hand__", 0.0))

    def _mark_lift_base(self, obj: str) -> None:
        self._lift_base = getattr(self, "_lift_base", {})
        self._lift_base[obj] = float(self.d.xpos[self.obj_body[obj]][2])
        self._lift_base["__hand__"] = float(self.d.xpos[self.kin.hand][2])

    def scene_objects(self) -> list[dict]:
        """What is on the table: object list (with position/size/grasped state)."""
        out = []
        for name, meta in OBJECTS.items():
            bid = self.obj_body[name]
            gid = self.obj_geom[name]
            gtype = int(self.m.geom_type[gid])
            size = [round(float(s), 4) for s in self.m.geom_size[gid]]
            out.append({
                "name": name,
                "label": meta["label_zh"],
                "color": meta["color"],
                "shape": meta["shape"],
                "position": [round(float(v), 4) for v in self.d.xpos[bid]],
                "quaternion": [round(float(v), 4) for v in self.d.xquat[bid]],
                "size_m": size,
                "on_table": self.object_on_table(name),
                "grasped": self.held == name,
                "geom_type": "box" if gtype == int(mujoco.mjtGeom.mjGEOM_BOX) else
                             "cylinder" if gtype == int(mujoco.mjtGeom.mjGEOM_CYLINDER) else "other",
            })
        return out

    def describe_table(self) -> str:
        """One sentence describing the table in English for the LLM."""
        parts = []
        for o in self.scene_objects():
            loc = "grasped" if o["grasped"] else "on the table"
            parts.append(f"{o['label']}({o['name']}) {loc}, position x={o['position'][0]:.2f} "
                         f"y={o['position'][1]:.2f} z={o['position'][2]:.2f}m")
        zones = ", ".join(f"{meta['label_zh']}={p}" for p, meta in PLACES.items())
        if not parts:
            return "No task objects on the table."
        return "On the table: " + "; ".join(parts) + f". Placement zones: {zones}."

    # -- Motion primitives ---------------------------------------------------------
    def slew_arm(self, q_target: np.ndarray, nsteps: int) -> None:
        """Push the command toward the target at the ARM_VEL rate limit.

        The rate limit is computed from "how much allowance remains in this round's physics time", not granted separately per step: one
        update() may advance several instantaneously completed steps in a row (common when waypoints are short);
        granting each a share doubles cue speed -- visibly the arm lurches in jerks.
        """
        vel = ARM_VEL_CARRY if self.held else ARM_VEL
        budget = self._slew_budget
        step = min(budget, vel * self.m.opt.timestep * max(nsteps, 1))
        cur = self.d.ctrl[:ARM_DOF]
        delta = np.clip(q_target - cur, -step, step)
        self._slew_budget = max(0.0, budget - float(np.abs(delta).max()))
        self.d.ctrl[:ARM_DOF] = np.clip(cur + delta, self.kin.lo, self.kin.hi)

    def slew_hand(self, target, nsteps: int) -> None:
        step = min(self._slew_budget_hand,
                   HAND_VEL * self.m.opt.timestep * max(nsteps, 1))
        self._slew_budget_hand = max(0.0, self._slew_budget_hand - step)
        cur = self.d.ctrl[ARM_DOF:12]
        delta = np.clip(np.asarray(target) - cur, -step, step)
        self.d.ctrl[ARM_DOF:12] = cur + delta

    def arm_settled(self, q_target, tol: float, rtol: float, q_cmd=None) -> bool:
        """q_target = desired joint angles; q_cmd = actually issued command (including integral compensation).

        The criterion only checks "joints reached + basically stopped": the command term no longer participates -- integral compensation
        keeps nudging the command, so requiring ctrl == cmd would never be satisfied.
        """
        qerr = float(np.abs(self.d.qpos[:ARM_DOF] - q_target).max())
        verr = float(np.abs(self.d.qvel[:ARM_DOF]).max())
        # verr capped at 0.03: relaxing to 0.08 would declare arrival while "actually still moving",
        # leaving residual motion to leak into the next step (finger action/next displacement), which looks like jitter.
        # Tightening further to 0.02 makes the wrist repeatedly time out and fail near joint limits -- not worth it
        return qerr < tol and verr < 0.03

    # -- Grasp constraints ---------------------------------------------------------
    def object_in_palm_distance(self, obj: str) -> float:
        """Distance from the object center to "where it should be in the palm cavity".

        Expected position = hand base + (B_PALM+GRASP_UP)*palm normal + A_FINGER*fingertip direction
        (the grasp point is GRASP_UP above the object center, so the object center is that much below the grasp point).

        Everything is computed in the hand base frame: fingertip direction = local +Z, palm normal = local +X
        (see finger joint axes in scene.xml), so only the inverse of the hand base pose is needed; do not transform
        the grasp_frame world vectors a second time.
        """
        inv = np.zeros(4)
        mujoco.mju_negQuat(inv, self.d.xquat[self.kin.hand])
        rel = np.zeros(3)
        mujoco.mju_rotVecQuat(rel, self.object_pos(obj) - self.d.xpos[self.kin.hand], inv)
        return float(np.linalg.norm(rel - np.array([B_PALM + GRASP_UP, 0.0, A_FINGER])))

    # -- Task state machine -------------------------------------------------------
    def start_pick(self, target: str) -> tuple[bool, str, str]:
        obj = resolve_object(target)
        if obj is None:
            return False, "", f"Unrecognized object '{target}'. On the table: " + \
                ", ".join(f"{m['label_zh']}({n})" for n, m in OBJECTS.items())
        if self._running:
            return False, "", f"A task is already running (run_id={self._running}), please wait for it to finish"
        return self._submit(self._pick_seq(obj, go_home=True), f"Pick {OBJECTS[obj]['label_zh']}")

    def start_place(self, location: str) -> tuple[bool, str, str]:
        if self.held is None:
            return False, "", "Nothing is in the hand; pick an object first"
        place = resolve_place(location)
        if place is None:
            return False, "", f"Unrecognized placement location '{location}'. Supported: left/center/right"
        if self._running:
            return False, "", f"A task is already running (run_id={self._running}), please wait for it to finish"
        obj = self.held
        return self._submit(self._place_seq(obj, place),
                            f"Place {OBJECTS[obj]['label_zh']} in {PLACES[place]['label_zh']}")

    def start_pick_and_place(self, target: str, location: str) -> tuple[bool, str, str]:
        obj = resolve_object(target)
        place = resolve_place(location)
        if obj is None:
            return False, "", f"Unrecognized object '{target}'"
        if place is None:
            return False, "", f"Unrecognized placement location '{location}'"
        if self._running:
            return False, "", f"A task is already running (run_id={self._running})"
        return self._submit(self._pick_and_place_seq(obj, place),
                            f"Pick up {OBJECTS[obj]['label_zh']} and place it in {PLACES[place]['label_zh']}")

    def _submit(self, gen, detail: str) -> tuple[bool, str, str]:
        run_id = uuid.uuid4().hex[:8]
        self.tasks[run_id] = {"state": "RUNNING", "detail": detail}
        self._order.append(run_id)
        self._running = run_id
        self._steps = gen
        self._step = None
        self.arm_bias = np.zeros(ARM_DOF)
        return True, run_id, detail

    def task_status(self, run_id: str = "") -> dict:
        rid = run_id or (self._order[-1] if self._order else "")
        if not rid or rid not in self.tasks:
            return {"known": False, "state": "UNKNOWN", "detail": "No such task", "run_id": rid}
        t = self.tasks[rid]
        return {"known": True, "state": t["state"], "detail": t["detail"], "run_id": rid}

    def cancel(self) -> dict:
        """Immediately abort the current task and enter a safe hold pose.

        Canceling is not just dropping the Python generator: position actuators keep chasing the last issued target,
        so the fingers' closing command must also be released to let the clamped object fall back onto the table; the arm no longer
        receives new trajectory points and holds the current commanded pose. The task state is clearly returned to the skill.
        """
        rid = self._running
        if rid is None:
            return {"ok": True}
        self.tasks[rid].update(state="CANCELED", detail="Canceled")
        # Stop the generator, advancing no arm/hand trajectory; actively open the palm to release the held object.
        self.held = None
        self.d.ctrl[ARM_DOF:12] = HAND_OPEN
        self._slew_budget = 0.0
        self._slew_budget_hand = 0.0
        self.arm_bias = np.zeros(ARM_DOF)
        self._running, self._steps, self._step = None, None, None
        return {"ok": True, "state": "CANCELED", "run_id": rid}

    def reset_task_state(self, clear_history: bool = True) -> None:
        """Clear current runtime state; on simulation reset also clear history.

        Previously only RUNNING was changed to CANCELED and other tasks were kept, so /state and
        task_status() still treated the previous round's FAILED/CANCELED as current state after reset.
        Reset is a fresh start and should carry no old task state.
        """
        self.held = None
        self.arm_bias = np.zeros(ARM_DOF)
        self._running, self._steps, self._step = None, None, None
        self._lift_base = {}
        if clear_history:
            self.tasks.clear()
            self._order.clear()
        else:
            for rid in self._order:
                if self.tasks[rid]["state"] == "RUNNING":
                    self.tasks[rid].update(state="CANCELED", detail="Simulation reset")
        self.kin._last_q = None

    def _finish(self, state: str, detail: str) -> None:
        if self._running:
            self.tasks[self._running].update(state=state, detail=detail)
        if state != "SUCCEEDED":
            self.held = None
        self._running, self._steps, self._step = None, None, None

    # -- Action sequences ----------------------------------------------------------
    def _cartesian_move(self, target_fn, n: int = 8, tol: float = 0.010,
                        timeout: float = 8.0, reach_tol: float = 0.026,
                        soft: bool = False, rtol: float = 0.30,
                        interpolate_joints: bool = True):
        """Asynchronously solve the endpoint, then go directly along one C2 continuous trajectory (no intermediate stops).

        Historical parameters n/timeout/interpolate_joints are retained for call-site compatibility; actual
        duration is computed by ArmTrajectory from the speed and acceleration budgets for the current payload.
        """
        p_end, q_end = target_fn()
        planner = MoveArm(lambda: (p_end, q_end), timeout=timeout,
                          reach_tol=reach_tol, rtol=rtol, soft=soft, plan_only=True)
        yield planner
        q_end = planner.q
        q0 = self.d.qpos[:ARM_DOF].copy()
        yield ArmTrajectory([q0, q_end], tol=max(0.022, min(0.050, tol)),
                            vtol=0.03, soft=soft)

    def _pin_wrist(self, obj: str):
        """Rotate the wrist in place to the flat-grasp heading (mirrors real-robot arm.pin_wrist_in_place()).

        Must rotate the wrist **before** translating: the flat-grasp heading differs from home by nearly 90 deg; rotating while translating
        would swing the open four fingers (extending 17cm) down across the table or object -- measured pushing the object 7cm away
        or even knocking it over.
        """
        _, tq = self.kin.hand_for_object(self.object_pos(obj), obj=obj)
        # Joint tolerance loose (0.05): the position servo with hand payload cannot reach better anyway; tightening only causes
        # timeout failure; position is guaranteed by the later Cartesian closed loop.
        # soft: the real-robot reference flat-grasp implementation likewise does not check pin_wrist_in_place()'s return value -- best if it succeeds;
        # if not, the later Cartesian move "to the grasp point with flat-grasp heading" covers it; it should not
        # fail the task for this (when home is the flat pose, rotating the wrist in place often cannot reach the target anyway).
        yield MoveArm(lambda q=tq: (self.d.xpos[self.kin.hand].copy(), q),
                      tol=0.050, timeout=10, reach_tol=0.030, rtol=0.30, soft=True)

    def _align_hand(self, pose_fn, rounds: int = 10, tol: float = 0.005,
                    joint_tol: float = 0.020, max_offset: float = 0.075,
                    max_residual: float = 0.008):
        """Cartesian closed loop: drive the palm XYZ to the nominal grasp pose given by pose_fn.

        Wrist joint j5 (kp=10) has steady-state error under hand payload; each round adds the measured position error to the IK
        target and executes again. The inner-loop joint tolerance is 0.020rad, with at most 10 outer rounds; if it still does not converge,
        stop grasping rather than descending with a large error. The real posture safety gate is before closing the fingers in _pick_seq:
        it checks the palm-cavity geometric offset and refuses to close the fingers if the offset is too large, so the four fingers do not push the object away.
        """
        offset = np.zeros(3)
        tp, tq = pose_fn()
        tp = np.asarray(tp)
        err = tp - self.d.xpos[self.kin.hand]
        for _round in range(rounds):
            yield MoveArm(lambda p=tp + offset, q=tq: (p, q),
                          tol=joint_tol, timeout=6, reach_tol=0.022, rtol=0.16,
                          soft=True)
            err = tp - self.d.xpos[self.kin.hand]
            if float(np.linalg.norm(err)) < tol:
                break
            # Damped feedback: MoveArm's actual response to small target shifts is amplified (measured about 2.2x);
            # using the full error step directly causes positive-feedback oscillation (13.8->17.7->3.4->17.4mm). Half gain roughly
            # cancels overshoot from servo/joint tolerance without becoming so small that static friction swallows it.
            offset = np.clip(offset + 0.5 * err, -max_offset, max_offset)
        residual = float(np.linalg.norm(err))
        log.info("align: palm position residual %.1fmm", residual * 1000)
        if residual > max_residual:
            raise MotionError(
                f"Palm closed-loop alignment did not converge (position residual {residual*1000:.1f}mm > "
                f"{max_residual*1000:.0f}mm); grasping stopped to avoid knocking the object over")

    def _pick_seq(self, obj: str, go_home: bool = True):
        """Flat-grasp pick sequence, consistent with direct_down in the real-robot reference flat-grasp implementation:

          pin the wrist in place -> open the hand -> move in flat-grasp pose to directly above the grasp point -> descend vertically to grasp height
          -> palm closed-loop alignment -> close the fist -> tactile check -> lift vertically in the same pose -> verify the object follows the hand.

        The palm stays flat throughout without flipping the wrist; descent is vertical (direct_down), with no horizontal slide-in --
        during a horizontal slide-in the thumb sweeps sideways and pushes the object away (conclusion from real-robot testing on 2026-09-11).

        go_home: whether to lift high first and then return home after picking. Standalone pick and step-by-step pick+place
                  both return home while holding the object; retracting directly from grasp height with the object once knocked over
                  the adjacent green box, so before returning home the hand lifts an extra 8.5cm vertically to leave
                  vertical clearance. Earlier attempts to "not return home and wait in place for place" let the grasp slip during descent/transfer
                  (isolated measurement on 2026-12-17) and have been abandoned.
        """
        # Cube/box converge reliably at the 0.022rad inner-loop threshold; the cylinder has a small contact surface,
        # and loosening to 0.022 causes horizontal jumps in low-position closed-loop alignment and false unreachable reports, so 0.020 must be kept.
        align_joint_tol = 0.020 if obj == "task_blue_cylinder" else 0.022
        yield from self._pin_wrist(obj)
        yield SetHand(HAND_OPEN, settle=0.3)
        # The approach point and grasp point are solved asynchronously, then one multi-waypoint C2 trajectory passes through both continuously:
        # no stop above the object; enter the vertical descent smoothly with remaining velocity, and only stop at the final key point,
        # the grasp pose, for closed-loop alignment. Previously stopping first for a high-position alignment round (up to a dozen-plus rounds),
        # then restarting the descent, was the main source of the jerky grasp motion; C2 trajectory endpoint accuracy
        # is now guaranteed by continuous-time integration, and one more closed-loop correction at low position is enough.
        q_before = self.d.qpos[:ARM_DOF].copy()
        approach = MoveArm(
            lambda: self.kin.hand_for_object(self.object_pos(obj), lift=APPROACH_LIFT, obj=obj),
            timeout=8, reach_tol=0.022, rtol=0.15, soft=True, plan_only=True)
        yield approach
        descent = MoveArm(
            lambda: self.kin.hand_for_object(self.object_pos(obj), obj=obj),
            timeout=8, reach_tol=0.018, rtol=0.18, soft=True, plan_only=True)
        yield descent
        yield ArmTrajectory([q_before, approach.q, descent.q],
                            tol=0.035, vtol=0.03, soft=True)
        yield from self._align_hand(
            lambda: self.kin.hand_for_object(self.object_pos(obj), obj=obj),
            joint_tol=align_joint_tol)
        # Being at the right position does not mean the palm cavity is aligned: static wrist-posture error tilts the palm, and with a center error of only a few millimeters
        # the cavity geometric offset can still reach 2~3cm; closing the four fingers then pushes or even drags the object asymmetrically
        # (in stress testing the red cube was dragged 72mm toward -x and toppled). Before closing the fingers, check with the real hand-base pose;
        # if the offset is too large, refuse to close the fingers, leave the object in place, and report failure honestly.
        palm_error = self.object_in_palm_distance(obj)
        if palm_error > 0.020:
            yield self._fail(
                f"Grasp failed: pre-close palm-cavity alignment error {palm_error*1000:.0f}mm > 20mm; "
                "fingers were not closed to avoid pushing the object away")
            return
        # Close the fist: the object rests on the table (the real robot does hand.close_fist() the same way), so do not freeze it --
        # the fingers are blocked by the object and push it a few millimeters before stopping, just like the real robot; freezing it would instead make
        # the fingertips dig deeper into the immovable object (measured 3~5mm penetration).
        yield SetHand(HAND_CLOSED, settle=0.6)
        yield CheckGrasp(obj)
        self.held = obj                     # Carrying the object: lower joint rate limit to ARM_VEL_CARRY
        self._mark_lift_base(obj)
        # Lifting means "move upward along the current pose"; the pose is already correct, so relax rtol to 0.20rad --
        # near the workspace boundary at the outer side of the table the IK can differ by 0.1rad, and sticking to the default 0.10 would falsely report unreachable.
        yield MoveArm(lambda: self.relative_pose(dz=APPROACH_LIFT),
                      tol=0.050, timeout=12, reach_tol=0.040, rtol=0.20)
        yield VerifyLift(obj)
        rise, hand_rise = self.object_rise(obj), self.hand_rise()
        if rise < max(0.010, hand_rise - 0.012):
            # Not following the hand = really not clamped. Judge failure as on the real robot; no "remedial suction" is applied.
            yield self._fail(
                f"Grasp failed: the object did not follow the hand (hand rose {hand_rise*1000:.0f}mm, "
                f"object rose only {rise*1000:.0f}mm, palm-cavity error "
                f"{self.object_in_palm_distance(obj)*1000:.0f}mm)")
            return
        if go_home:
            # First lift in place, then retract higher, increasing vertical distance from the table and neighboring objects before folding the arm back. With only
            # APPROACH_LIFT (6cm) before returning home, the clamped red cube brushed over the green box and knocked it over
            # (recorded during Web retesting on 2026-12-17). The loaded rate limit stays at
            # ARM_VEL_CARRY; the extra lift changes only Z, not orientation, and failure only means insufficient margin.
            yield MoveArm(lambda: self.relative_pose(dz=0.085),
                          tol=0.045, timeout=12, reach_tol=0.055, rtol=0.25, soft=True)
            yield GoHome()
            # Still holding at the instant of lifting does not mean the object can be carried all the way home: it may slip between the fingers on the way back,
            # leaving the object on the table while held still records it; the old logic falsely reported SUCCEEDED. After finishing,
            # verify again with tactile/palm-cavity geometry; a slip must honestly be reported as failure.
            contacts = self.object_hand_contacts(obj)
            force = self.object_hand_force(obj)
            dist = self.object_in_palm_distance(obj)
            if (contacts < GRASP_CONTACT_MIN or force < GRASP_FORCE_MIN
                    or self.object_on_table(obj)
                    or dist > 0.055):  # Same as CheckGrasp's default palm-cavity tolerance
                yield self._fail(
                    f"Grasp failed: the object slipped while returning home (hand-object contacts {contacts} points, "
                    f"normal force {force:.2f}N, palm-cavity error {dist*1000:.0f}mm)")
                return
            log.info("carry recheck (return home): contacts %d points, normal force %.2fN, palm-cavity error %.1fmm",
                     contacts, force, dist * 1000)
        yield self._done(f"Picked up {OBJECTS[obj]['label_zh']}")

    def _place_seq(self, obj: str, place: str):
        """Transfer to above the placement point in the flat-grasp pose -> descend -> open the hand -> lift (the real robot likewise
        keeps the flat-grasp pose throughout to avoid dropping the object during rotation)"""
        # With an object in hand the joint rate limit is only 0.14rad/s; going to left/center spans a larger joint angle than going right;
        # the old timeout=6 falsely reported "motion timeout" when the first waypoint was less than halfway done and dropped the task.
        # The grasp geometry differs between cylinder and cube: the cylinder is more easily nudged by the fingertips into rolling as the hand opens;
        # the placement segment still solves IK waypoint by waypoint so the hand descends slowly along a calibrated Cartesian straight line.
        # Transfer to above the placement zone and the downward placement press are likewise chained into one continuous C2 trajectory; the intermediate hover point
        # does not brake; after reaching the placement key point, closed-loop fine-tuning and release follow.
        q_before = self.d.qpos[:ARM_DOF].copy()
        above = MoveArm(
            lambda: self.kin.hand_for_object(self.place_pos[place], lift=PLACE_LIFT, obj=obj),
            timeout=25, reach_tol=0.090, rtol=0.25, soft=True, plan_only=True)
        yield above
        lower = MoveArm(
            lambda: self.kin.hand_for_object(self._place_target(place, obj), obj=obj),
            timeout=20, reach_tol=0.090, rtol=0.25, soft=True, plan_only=True)
        yield lower
        yield ArmTrajectory([q_before, above.q, lower.q],
                            tol=0.045, vtol=0.03, soft=True)
        for _ in range(8):
            # Closed-loop alignment is "the icing on the cake": wrist j5 has only kp=10, and near joint limits the steady-state residual
            # can reach 0.04rad and cannot be pulled down. The placement point is usually already good by then, and a small offset should not fail the task.
            # Relaxed rtol: the placement zone is at the outer side of the table and the IK orientation error can reach 0.1rad; sticking to the default
            # 0.10 would let the "icing" alignment step fail the whole task.
            yield MoveArm(lambda: self._align_pose(obj, place),
                          tol=0.014, timeout=10, reach_tol=0.090, rtol=0.25, soft=True)
            # End the repeated fine-tuning early once the residual is within the safe placement range; the post-release
            # table-support/XY/height checks still act as a fallback, so an unstable placement will not be reported as success.
            if float(np.linalg.norm(
                    self.object_pos(obj) - self._place_target(place, obj))) <= PLACE_ALIGN_STOP_M:
                break
        # Open the hand so the object falls onto the table by itself (the real robot also calls hand.open_palm()): the fingers are
        # rotating outward, so they only release and do not push the object away again.
        yield SetHand(HAND_OPEN, settle=0.5)
        yield Release(obj)
        # After releasing, **lift before returning home** (the last step of the real-robot place phase:
        # move_to_flat([place_x, place_y, place_z + place_raise_height]) before
        # move_to_home). Without this lift, the hand swings directly from the table surface back to home,
        # and the open thumb (6.5cm below the palm) sweeps over and knocks down the just-placed object -- measured: the cylinder was swept 10cm and rolled over.
        # 10cm and rolled over.
        yield MoveArm(
            lambda: self.kin.hand_for_object(self._place_target(place, obj),
                                             lift=PLACE_LIFT, obj=obj),
            tol=0.050, timeout=8, reach_tol=0.090, rtol=0.25, soft=True)
        yield GoHome()
        # Real acceptance: after release/lift/retract the object must actually be supported by the table, near the specified
        # placement zone, with its height back at resting height. Previously success was reported as soon as the flow finished, even if the object
        # slipped midway or was knocked over by the fingertips, it still showed "placed on the right".
        pos = self.object_pos(obj)
        xy_err = float(np.linalg.norm(pos[:2] - self.place_pos[place][:2]))
        rest_z = self.table_z + self.object_half_height(obj)
        z_err = abs(float(pos[2]) - rest_z)
        on_table = self.object_on_table(obj)
        if not on_table or xy_err > 0.030 or z_err > 0.025:
            yield self._fail(
                f"Placement failed: the object did not settle in the {PLACES[place]['label_zh']} placement zone "
                f"(table support={on_table}, XY error {xy_err*1000:.0f}mm, "
                f"height error {z_err*1000:.0f}mm, position "
                f"x={pos[0]:.3f} y={pos[1]:.3f} z={pos[2]:.3f})")
            return
        log.info("placement recheck (%s): table support=%s, XY error %.1fmm, height error %.1fmm",
                 place, on_table, xy_err * 1000, z_err * 1000)
        yield self._done(f"Placed {OBJECTS[obj]['label_zh']} in {PLACES[place]['label_zh']}")

    def _pick_and_place_seq(self, obj: str, place: str):
        """Chain pick -> place into one task. The terminal state of the pick phase is consumed here:
        continue placing only on success; on failure the whole task fails."""
        pick_result = None
        for step in self._pick_seq(obj, go_home=False):
            if isinstance(step, _Terminal):
                pick_result = step
                break
            yield step
        if pick_result is None or pick_result.state != "SUCCEEDED":
            yield pick_result or self._fail("Pick phase returned no result")
            return
        yield from self._place_seq(obj, place)

    def _place_target(self, place: str, obj: str | None = None) -> np.ndarray:
        """Placement target = placement-zone center x/y + object resting height."""
        t = self.place_pos[place].copy()
        # Release height = resting height + PLACE_CLEARANCE: closed-loop alignment cannot converge that tightly in z
        # (a few millimeters residual); releasing at resting height would put the object's bottom face **below** the table, and the solver
        # would bounce it out in one step. The margin must not be large either -- a 9cm-tall cylinder dropped from 15mm topples and rolls 6cm,
        # so 6mm is used.
        t[2] = (self.table_z + (self.object_half_height(obj) if obj else 0.030)
                + PLACE_CLEARANCE)
        return t

    def _align_pose(self, obj: str, place: str, tol: float = 0.006):
        """Closed-loop alignment: shift the hand by the offset between the object's current position and the placement target (the object moves with it).

        All three axes must be corrected. Previously only x/y were corrected, so the several centimeters of error allowed by IK during the downward press left the hand
        too low -- at release the object center was still below the table, and after the table pushed it back up, the palm
        sank into the top of the object (measured 3mm penetration). Correcting height places the object at the right height before release.
        """
        cur = self.object_pos(obj)
        err = self._place_target(place, obj) - cur
        # Keep each correction small and apply several: the object is now **friction-gripped**, and moving too much at once
        # makes it slide in the hand, which increases the error instead of reducing it.
        err = np.clip(err, -0.02, 0.02)
        if float(np.linalg.norm(err)) < tol:
            return self.relative_pose()
        return self.relative_pose(dx=float(err[0]), dy=float(err[1]), dz=float(err[2]))

    def relative_pose(self, dz: float = 0.0, dx: float = 0.0, dy: float = 0.0):
        """Translate the current hand pose in world coordinates (dz upward), keeping orientation unchanged.

        Use this for lifting/retracting; do not use the object-derived inverse target pose again -- contact stops the hand at grasp time
        a few centimeters from the nominal grasp pose, and solving the nominal pose again yields a target needing
        a large sideways move; the IK residual then eats up the "lift".
        """
        p = self.d.xpos[self.kin.hand] + np.array([dx, dy, dz])
        return p, self.d.xquat[self.kin.hand].copy()

    def _done(self, msg: str):
        return _Terminal("SUCCEEDED", msg)

    def _fail(self, msg: str):
        return _Terminal("FAILED", msg)

    # -- Physics loop callback -------------------------------------------------
    def update(self, nsteps: int, dt: float) -> None:
        """Called once per round by the physics loop in server.py (lock held, step already completed)."""
        self.sim_time = float(self.d.time)
        # Total IK budget for this round (see Kinematics.ROUND_BUDGET_S): one round may advance
        # dozens of waypoints in succession, and solving IK for each can add up from 0.1s per solve to 1.5s
        self.kin.round_deadline = time.perf_counter() + min(
            self.kin.ROUND_BUDGET_S,
            self.kin.IK_BUDGET_RATIO * dt * max(nsteps, 1))
        # Rate-limit budget for this round, shared by all steps in the round (see slew_arm)
        self._slew_budget = ARM_VEL * dt * max(nsteps, 1)
        self._slew_budget_hand = HAND_VEL * dt * max(nsteps, 1)
        if self._running is None or self._steps is None:
            return
        for _ in range(64):                    # Advance steps that can complete instantaneously within one round
            # next(generator) not only fetches the next Step, but also runs generator code between yields
            # (yield from orchestration logic/closed-loop convergence checks), which can also
            # raise MotionError. It must be caught inside the task state machine like tick, otherwise it propagates
            # through sim_loop and exits the entire simulation process, leaving the task in RUNNING forever.
            try:
                if self._step is None:
                    try:
                        self._step = next(self._steps)
                    except StopIteration:
                        self._finish("SUCCEEDED", "Done")
                        return
                    if isinstance(self._step, _Terminal):
                        self._finish(self._step.state, self._step.msg)
                        return
                done = self._step.tick(self, dt, nsteps)
            except MotionError as e:
                log.warning("task motion failed: %s", e)
                self.held = None
                self._finish("FAILED", str(e))
                return
            except Exception as e:             # noqa: BLE001
                log.exception("task step failed")
                self.held = None
                self._finish("FAILED", f"Internal error: {e}")
                return
            if not done:
                return
            self._step = None


class _Terminal:
    def __init__(self, state: str, msg: str) -> None:
        self.state, self.msg = state, msg
