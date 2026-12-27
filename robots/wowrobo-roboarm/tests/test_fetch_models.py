import hashlib
import importlib.util
from pathlib import Path
import tempfile
import unittest

spec = importlib.util.spec_from_file_location("fetch_models", Path(__file__).resolve().parents[1] / "scripts/fetch_models.py")
fetch_models = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fetch_models)


class ModelInstallTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.source = self.root / "source"
        self.source.mkdir()
        (self.source / "model.pt").write_bytes(b"model weights")
        self.cache = self.root / "cache"
        self.robot = self.root / "robot"
        self.asset = {"id": "test-model", "filename": "model.pt", "target": "assets/model.pt", "bytes": 13, "sha256": hashlib.sha256(b"model weights").hexdigest(), "url": ""}

    def test_offline_install_and_verified_cache_reuse(self):
        target = fetch_models.install(self.asset, self.cache, self.source, self.robot)
        self.assertEqual(target.read_bytes(), b"model weights")
        (self.source / "model.pt").unlink()
        self.assertEqual(fetch_models.install(self.asset, self.cache, root=self.robot).read_bytes(), b"model weights")

    def test_rejects_bad_download_and_cleans_temporary_file(self):
        (self.source / "model.pt").write_bytes(b"wrong weights")
        with self.assertRaisesRegex(ValueError, "SHA-256 mismatch"):
            fetch_models.install(self.asset, self.cache, self.source, self.robot)
        self.assertEqual(list(self.cache.iterdir()), [])
        self.assertFalse((self.robot / self.asset["target"]).exists())

    def test_rejects_corrupt_cached_file(self):
        fetch_models.install(self.asset, self.cache, self.source, self.robot)
        (self.cache / self.asset["sha256"]).write_bytes(b"wrong weights")
        with self.assertRaisesRegex(ValueError, "Corrupt cache entry"):
            fetch_models.install(self.asset, self.cache, root=self.robot)

    def test_rejects_target_outside_robot_directory(self):
        self.asset["target"] = "../escaped.pt"
        with self.assertRaisesRegex(ValueError, "outside"):
            fetch_models.install(self.asset, self.cache, self.source, self.robot)


if __name__ == "__main__":
    unittest.main()
