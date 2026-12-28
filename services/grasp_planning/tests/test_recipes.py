import time
import unittest
from unittest.mock import Mock
from rbnx_grasp_planning.protocol import observation, placement


class RecipeTests(unittest.TestCase):
    def test_rgbd_skew(self):
        now = time.time()
        request = dict(observation=dict(observation_id="o", capture_stamp=now,
            capture_time_uncertainty_s=0, depth_valid=True, depth_stamp=now-.2),
            detection=dict(detection_id="d", grasp_geometry="bbox", position_valid=False))
        with self.assertRaisesRegex(ValueError, "STALE_OBSERVATION"):
            observation(request, "base")

    def test_side_placement_retreat_has_no_object(self):
        cell = Mock(grasp_z=.1, distance=.001, angle=1., revision="v1")
        cell.validate_pose.side_effect = lambda value: value
        planner = Mock()
        planner.profiles.hover_z.return_value = .5
        profile = dict(localization="planar", approach={"mode": "direction"},
                       placement={"approach_direction_base": [1., 0., 0.]},
                       approach_height_m=.1, speed_scale=.1, vertical_speed_scale=.1,
                       release_retreat=True)
        current = dict(frame_id="base", position_m=[0, 0, .5], quaternion_xyzw=[0, 0, 0, 1])
        request = dict(current_pose=current, observation={"observation_id": ""},
                       release_pose=dict(current, position_m=[.4, .2, .3]))
        steps = placement(planner, request, profile, cell)["phases"]
        self.assertEqual([s["stage"] for s in steps],
            ["TRANSFER", "PREPLACE", "DESCEND_TO_RELEASE", "RELEASE", "RETREAT"])
        self.assertTrue(steps[2]["attached"])
        self.assertFalse(steps[-1]["attached"])
        self.assertAlmostEqual(steps[-1]["pose"]["position_m"][0], .3)
