# SPDX-License-Identifier: MulanPSL-2.0
import hashlib
import io
import json
import struct
import zipfile

import pytest

from scripts import fetch_meshes


@pytest.fixture
def bundle(tmp_path, monkeypatch):
    monkeypatch.setattr(fetch_meshes, "BASE", tmp_path)
    monkeypatch.setenv("ROBONIX_ASSETS_CACHE", str(tmp_path / "cache"))
    (tmp_path / "config").mkdir()
    (tmp_path / "model").mkdir()
    archive = tmp_path / "sample.zip"
    with zipfile.ZipFile(archive, "w") as z:
        z.writestr("asset_manifest.yaml", "kind: robot_mesh")
        z.writestr("LICENSE", "test")
        z.writestr("meshes/link.stl", b"mesh")
    spec = {
        "url": "https://hub.robonix.cn/download/robot-assets/robot_mesh/example.zip",
        "sha256": hashlib.sha256(archive.read_bytes()).hexdigest(),
        "bytes": archive.stat().st_size,
        "files": {"meshes/link.stl": hashlib.sha256(b"mesh").hexdigest()},
    }
    (tmp_path / "config/assets.json").write_text(json.dumps(spec))
    return archive


def test_offline_install_and_no_overwrite(bundle):
    target = bundle.parent / "model/meshes/link.stl"
    with pytest.raises(ValueError, match="No cached archive"):
        fetch_meshes.install(offline=True)
    fetch_meshes.install(archive=bundle)
    fetch_meshes.install(check=True)
    target.write_bytes(b"modified")
    with pytest.raises(ValueError, match="SHA-256"):
        fetch_meshes.install(archive=bundle)
    assert target.read_bytes() == b"modified"


def test_reject_corrupt_archive(bundle):
    bundle.write_bytes(b"X" * bundle.stat().st_size)
    with pytest.raises(ValueError, match="SHA-256"):
        fetch_meshes.install(archive=bundle)
    assert not (bundle.parent / "model/meshes").exists()


def test_reject_unlisted_member(bundle):
    with zipfile.ZipFile(bundle, "a") as z:
        z.writestr("../../outside", "bad")
    path = bundle.parent / "config/assets.json"
    spec = json.loads(path.read_text())
    spec.update(bytes=bundle.stat().st_size, sha256=hashlib.sha256(bundle.read_bytes()).hexdigest())
    path.write_text(json.dumps(spec))
    with pytest.raises(ValueError, match="archive contents"):
        fetch_meshes.install(archive=bundle)
    assert not (bundle.parent / "outside").exists()
    assert not (bundle.parent / "model/meshes").exists()


def mock_download(monkeypatch, data):
    def download(url, **kwargs):
        response = io.BytesIO(data)
        response.geturl = lambda: url
        return response

    monkeypatch.setattr(fetch_meshes, "urlopen", download)


def test_download_cache_and_offline_replay(bundle, monkeypatch):
    mock_download(monkeypatch, bundle.read_bytes())
    fetch_meshes.install()
    target = bundle.parent / "model/meshes"
    target.rename(bundle.parent / "previous")
    fetch_meshes.install(offline=True)
    assert (target / "link.stl").read_bytes() == b"mesh"


def test_reject_linked_directory(bundle):
    (bundle.parent / "model/meshes").symlink_to(bundle.parent)
    with pytest.raises(ValueError, match="linked"):
        fetch_meshes.install(archive=bundle)


def test_reject_bad_file_digest_before_install(bundle):
    path = bundle.parent / "config/assets.json"
    spec = json.loads(path.read_text())
    spec["files"]["meshes/link.stl"] = "0" * 64
    path.write_text(json.dumps(spec))
    with pytest.raises(ValueError, match="SHA-256 mismatch"):
        fetch_meshes.install(archive=bundle)
    assert not (bundle.parent / "model/meshes").exists()


@pytest.mark.parametrize("name", ["/tmp/outside", "meshes/../outside", "outside"])
def test_check_rejects_invalid_paths(bundle, name):
    path = bundle.parent / "config/assets.json"
    spec = json.loads(path.read_text())
    spec["files"] = {name: "0" * 64}
    path.write_text(json.dumps(spec))
    with pytest.raises(ValueError, match="Invalid mesh path"):
        fetch_meshes.install(check=True)


def test_download_rejects_corruption_before_caching(bundle, monkeypatch):
    mock_download(monkeypatch, b"bad zip")
    with pytest.raises(ValueError, match="SHA-256"):
        fetch_meshes.install()
    assert not (bundle.parent / "cache").exists()
    assert not (bundle.parent / "model/meshes").exists()


def test_public_source_rebuilds_adapter_and_restores_cache(bundle, monkeypatch):
    revision = "a" * 40
    name = "meshes/white_adapter.stl"
    triangle = struct.Struct("<12fH")
    source = bytes(80) + struct.pack("<I", 1) + triangle.pack(
        0, 0, 1, -.107, 0, 0, -.083, 0, 0, -.083, .08, 0, 0)
    expected = bytes(80) + struct.pack("<I", 1) + triangle.pack(
        0, 0, 1, -.083000004, 0, 0, -.058999997, 0, 0, -.058999997, .08, 0, 0)
    data = io.BytesIO()
    with zipfile.ZipFile(data, "w") as archive:
        prefix = f"robot-dobot-nova5-{revision}/model/"
        archive.writestr(prefix + name, source)
        archive.writestr(prefix + "meshes/link.stl", b"mesh")
        archive.writestr("ignored.py", b"unrelated")
    path = bundle.parent / "config/assets.json"
    spec = json.loads(path.read_text())
    del spec["url"]
    spec["source"] = dict(url=fetch_meshes.SOURCE + revision, bytes=len(data.getvalue()),
                          sha256=hashlib.sha256(data.getvalue()).hexdigest())
    spec["files"][name] = hashlib.sha256(expected).hexdigest()
    path.write_text(json.dumps(spec))
    mock_download(monkeypatch, data.getvalue())
    fetch_meshes.install()
    model = bundle.parent / "model"
    assert (model / name).read_bytes() == expected
    assert not (model / "ignored.py").exists()
    (model / "meshes").rename(bundle.parent / "old")
    fetch_meshes.install(offline=True)
    assert (model / name).read_bytes() == expected
