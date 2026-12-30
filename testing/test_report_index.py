# SPDX-License-Identifier: MulanPSL-2.0
import json
import tempfile
import unittest
from pathlib import Path

from testing.report_index import collect_entries, write_index


class ReportIndexTest(unittest.TestCase):
    def test_empty_runs_remain_addressable_but_do_not_count(self):
        with tempfile.TemporaryDirectory() as root:
            site = Path(root)
            runs = site / "reports/runs"
            for name, passed, failed in (("empty", 0, 0), ("failed", 0, 1), ("passed", 1, 0)):
                run = runs / name
                run.mkdir(parents=True)
                summary = dict(total=passed + failed, passed=passed, failed=failed)
                (run / "diagnostic-context.json").write_text(json.dumps({"summary": summary}))
            write_index(site, collect_entries(site, 90), 90)
            entries = json.loads((site / "reports/index.json").read_text())
            self.assertEqual({e["run_id"]: e["result"] for e in entries},
                             {"passed": "PASS", "failed": "FAIL"})
            self.assertNotIn("NO DATA", (site / "reports/index.html").read_text())
            self.assertTrue((runs / "empty/diagnostic-context.json").is_file())
