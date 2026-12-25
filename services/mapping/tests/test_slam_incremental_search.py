"""Retain remote hypotheses on a partial graph without changing other paths."""
import unittest
from unittest.mock import patch
from mapping_rbnx import localizers

class IncrementalSearchTests(unittest.TestCase):
    def test_only_slam_incremental_backend_requests_more_hypotheses(self):
        from mapping_rbnx import map_ops
        for engine,mode,budget in [('slam_toolbox','mapping',256),('slam_toolbox','localization',None),('rtabmap','mapping',None),('rtabmap','localization',None)]:
            backend=map_ops._LocalizationBackend(None,None,'/unused','fixture',target_mode=mode)
            with self.subTest(engine=engine,mode=mode),patch.object(map_ops,'active_algo',return_value=engine),patch.object(localizers,'match_statically',return_value=(None,'no scan')) as match:
                backend.match(None)
                self.assertEqual(match.call_args.kwargs,{} if budget is None else {'fine_candidate_budget':budget})
