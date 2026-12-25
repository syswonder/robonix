# SPDX-License-Identifier: MulanPSL-2.0
"""Listing reads catalogs; map activation retains full integrity checks."""
import json
from pathlib import Path
import sqlite3
import tempfile
import unittest
from unittest.mock import patch
from mapping_rbnx import map_ops


class MapListingTests(unittest.TestCase):
    def test_listing_never_scans_database_payloads_for_either_backend(self):
        with tempfile.TemporaryDirectory() as root:
            directory = Path(root) / 'saved'
            directory.mkdir()
            database = directory / 'rtabmap.db'
            with sqlite3.connect(database) as con:
                con.execute('CREATE TABLE Node(id INTEGER PRIMARY KEY)')
            for backend in ('rtabmap', 'slam_toolbox'):
                with self.subTest(backend=backend), patch.object(map_ops, 'MAPS_DIR', root), patch.object(map_ops, 'active_algo', return_value=backend), patch.object(map_ops, '_sqlite_quick_check', side_effect=AssertionError('full scan in listing')):
                    result = map_ops.list_maps_impl()
                    self.assertTrue(result['ok'])
                    row, = json.loads(result['maps_json'])
                    self.assertTrue(row['spatial_ok'])
                    self.assertEqual(row['loadable_here'], backend == 'rtabmap')
                    self.assertIn('full validation on load', row['artifact_detail'])

    def test_invalid_database_is_not_loadable(self):
        with tempfile.TemporaryDirectory() as root:
            directory = Path(root) / 'broken'
            directory.mkdir()
            (directory / 'rtabmap.db').write_bytes(b'not a database' * 100)
            with patch.object(map_ops, 'MAPS_DIR', root), patch.object(map_ops, 'active_algo', return_value='rtabmap'):
                result = map_ops.list_maps_impl()
            row, = json.loads(result['maps_json'])
            self.assertFalse(row['loadable_here'])
            self.assertFalse(row['spatial_ok'])

    def test_missing_catalog_probe_does_not_create_database(self):
        with tempfile.TemporaryDirectory() as root:
            database = Path(root) / 'missing.db'
            self.assertFalse(map_ops._sqlite_listing_check(str(database))[0])
            self.assertFalse(database.exists())

    def test_activation_readiness_still_uses_full_integrity_check(self):
        with tempfile.TemporaryDirectory() as root:
            database = Path(root) / 'rtabmap.db'
            database.touch()
            with patch.object(map_ops, '_sqlite_quick_check', return_value=(False, 'damaged page')) as full:
                self.assertEqual(map_ops._rtabmap_graph_ready(root), (False, 'damaged page'))
                full.assert_called_once_with(str(database))
