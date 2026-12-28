"""Named motion is planned by the service, for manual and automatic callers."""
from types import SimpleNamespace
from unittest.mock import Mock
import unittest
from rbnx_pick.tasks import PickTasks

class NamedRoutingTests(unittest.TestCase):
    def make(self):
        t=object.__new__(PickTasks)
        profile={'localization':'planar','approach_height_m':.3,'minimum_motion_check':'endpoint_only','approach':{'mode':'vertical'},'vertical_speed_scale':.05,'speed_scale':.1,'require_downward_tool':True,'vertical_tolerance_deg':2}
        t.profiles=SimpleNamespace(hover_z=lambda _: .3,get=lambda _:('tabletop',profile))
        w=SimpleNamespace();t.base_workcell=SimpleNamespace(calibrated=lambda _: w)
        t.client=Mock();t.client.call.return_value={'available':True,'joint_move_supported':True,'named_motion_constraints_supported':True}
        t.carrying=None;t._move=Mock(return_value={'position_m':[.2,0,.4]})
        t._arm_ready=Mock(return_value={'position_m':[.2,0,.1]})
        t._tool_state=Mock(return_value={'moving':False});t.tool=SimpleNamespace(holding=Mock(return_value=False))
        t._stage=Mock();t._update=Mock();t._completed_step=Mock();t._check_poses=Mock(side_effect=AssertionError('Skill must not IK-check named goal'))
        return t,profile
    def test_named_move_sends_constraints_without_local_cartesian_checks(self):
        t,p=self.make()
        # No workcell.named_pose is available: resolution belongs to the service.
        for name in ('home','observe'):
            t._go_named({},name.upper(),{'position_m':[.2,0,.4]},name,p)
            args=t._move.call_args
            self.assertIsNone(args.args[2]);self.assertEqual(args.kwargs['name'],name)
            self.assertEqual(args.kwargs['named_constraints']['clearance']['height_m'],.3)
        t._check_poses.assert_not_called()
    def test_old_motion_service_rejected_instead_of_ignoring_clearance(self):
        t,p=self.make();t.client.call.return_value={}
        with self.assertRaisesRegex(ValueError,'MISSING_CAPABILITY'):t._go_named({},'HOME',{},'home',p)
        t._move.assert_not_called()
    def test_no_joint_capability_blocks_observe_and_home(self):
        t,p=self.make()
        t.client.call.return_value['joint_move_supported']=False
        for name in ('ready','observe','home'):
            with self.assertRaisesRegex(ValueError,'MISSING_CAPABILITY'):
                t._go_named({},name.upper(),{},name,p)
        t._move.assert_not_called()

    def test_direction_profile_does_not_add_vertical_escape(self):
        t,p=self.make();p['approach']['mode']='direction'
        t._go_named({},'HOME',{},'home',p)
        self.assertNotIn('clearance',t._move.call_args.kwargs['named_constraints'])
    def test_home_refuses_a_load_even_with_a_saved_pick(self):
        t,p=self.make()
        t.carrying={"handle_id":"test"}
        t.tool.holding.return_value=True
        with self.assertRaisesRegex(ValueError,"HOME_WITH_OBJECT_DISABLED"):
            t._home({}, "home")
        t._move.assert_not_called()

    def test_configured_pick_place_home_reaches_the_same_home_helper(self):
        t,p=self.make();p['execution']=dict(auto_place=True,default_place_destination='bin')
        t._pick_only=Mock(return_value={'holding':'CONFIRMED'})
        t._place=Mock(return_value={'destination':'bin','evidence':{},'final_pose':{'position_m':[.2,0,.1]}})
        result=t._pick({'kind':'pick'},'object','tabletop')
        self.assertTrue(result['auto_place_completed']);self.assertIn('home_result',result)
        self.assertEqual(t._move.call_args.kwargs['name'],'home')
        t._check_poses.assert_not_called()
    def test_manual_home_retains_stationary_tool_gate(self):
        t,p=self.make();t._tool_state.return_value={'moving':True}
        with self.assertRaisesRegex(ValueError,'stationary'):t._home({},'home')
        t._move.assert_not_called()

if __name__=='__main__':unittest.main()
