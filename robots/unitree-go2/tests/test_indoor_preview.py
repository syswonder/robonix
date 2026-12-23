"""No network or image dependencies. Match the mapping WebUI's grid scales."""

import io
import json
import os
import struct
import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deploy/indoor"))
import preview

sys.path.pop(0)


def png(width, height):
    return b"\x89PNG\r\n\x1a\n\x00\x00\x00\x0dIHDR" + struct.pack(">II", width, height)


class Preview(unittest.TestCase):
    def setUp(self):
        self.grid = dict(
            map_id="floor",
            generation=2,
            width=100,
            height=80,
            origin_x=-1,
            origin_y=-2,
            resolution=0.1,
            navigation_grid=dict(revision="original"),
        )
        self.stop = dict(
            event="waypoint",
            map_id="floor",
            generation=2,
            revision="original",
            name="入口<script>",  # i18n-ok: Mandarin waypoint with markup
            goal=(1, 2, 0),
        )
        self.path = dict(event="plan", path_xy=[(0, 0), (1, 2)], length_m=2.24)

    def test_same_coordinates_across_webui_png_scales(self):
        for scale in (1, 4):
            html = preview.render(self.grid, png(100 * scale, 80 * scale), [(self.stop, self.path)])
            self.assertIn("10.00,60.00 20.00,40.00", html)
            self.assertIn("入口&lt;script&gt;", html)  # i18n-ok: Mandarin waypoint with markup
            self.assertNotIn("入口<script>", html)  # i18n-ok: Mandarin waypoint with markup
            self.assertNotIn("http://", html)

    def test_reject_distorted_changed_and_preview_only(self):
        for image, changes in (
            (png(400, 300), {}),
            (b"", {}),
            (png(100, 80), dict(generation=3)),
            (png(100, 80), dict(navigation_grid=dict(revision="other"))),
            (png(100, 80), dict(checkpoint_restore=dict(preview=True))),
        ):
            with self.subTest(changes), self.assertRaisesRegex(ValueError, "changed"):
                preview.render(dict(self.grid, **changes), image, [(self.stop, self.path)])

    def test_demo_uses_relative_path_and_first_finished_preview(self):
        log = [self.stop, self.path, dict(event="preview_complete"), self.path]
        with (
            TemporaryDirectory() as d,
            patch.object(preview, "build_opener") as mock,
            patch("builtins.print") as msg,
        ):
            mock.return_value.open.return_value = io.BytesIO(png(400, 320))
            path = Path(d) / "events.jsonl"
            path.write_text("".join(json.dumps(i) + "\n" for i in log))
            preview.write_preview(os.path.relpath(path), lambda: self.grid)
            self.assertIn(path.with_name("route.html").as_uri(), msg.call_args.args[0])
            self.assertEqual(1, path.with_name("route.html").read_text().count("<polyline "))
