from pathlib import Path
from types import SimpleNamespace
import sys
import threading
import unittest
from unittest.mock import patch


SIM_DIR = Path(__file__).resolve().parents[1] / "piper_linker_sim"
sys.path.insert(0, str(SIM_DIR))
import bridge_client  # noqa: E402


class BridgeStateTest(unittest.TestCase):
    def make_client(self, objects_fn=None):
        model = SimpleNamespace(
            njnt=1, jnt_type=[3], nu=0, jnt_qposadr=[0], jnt_dofadr=[0],
        )
        data = SimpleNamespace(
            time=12.5, qpos=[0.25], qvel=[0.0],
            xpos=[[1.0, 2.0, 3.0]], xquat=[[1.0, 0.0, 0.0, 0.0]],
        )
        lock = threading.Lock()
        with patch.object(bridge_client.mujoco, "mj_id2name", return_value="joint1"), \
                patch.object(bridge_client.mujoco, "mj_name2id", return_value=0):
            client = bridge_client.BridgeClient(
                model, data, lock, lambda: None, "ws://unused", objects_fn=objects_fn,
            )
        return client, lock

    def test_state_publishes_live_scene_objects_under_lock(self):
        seen = []
        objects = [{
            "name": "task_red_cube",
            "position": [0.4, -0.2, 0.1],
            "grasped": True,
            "on_table": False,
        }]

        def scene_objects():
            # build_state holds the simulation lock while sampling MuJoCo data.
            seen.append(lock.locked())
            return objects

        client, lock = self.make_client(scene_objects)
        state = client.build_state()
        self.assertEqual(state["robot"]["objects"], objects)
        self.assertEqual(seen, [True])

    def test_state_without_scene_provider_remains_empty(self):
        client, _ = self.make_client()
        self.assertEqual(client.build_state()["robot"]["objects"], [])


if __name__ == "__main__":
    unittest.main()
