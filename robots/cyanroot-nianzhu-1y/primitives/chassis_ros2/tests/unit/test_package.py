"""Checks specific to this package (the shared rules are in tests/conformance)."""
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest
import yaml

from slamware_ros2_chassis import contracts
from slamware_ros2_chassis.clock import MonotonicClock
from slamware_ros2_chassis.config import Config, ConfigError
from slamware_ros2_chassis.core import ChassisCore
from slamware_ros2_chassis.fake_backend import FakeBackend

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))
import catalog_check  # noqa: E402


def test_contract_table_matches_manifest():
    manifest = yaml.safe_load((REPO / "package_manifest.yaml").read_text())
    declared = {c["name"] for c in manifest["capabilities"]}
    assert contracts.all_contract_ids() == declared


def test_rpc_idl_paths_are_well_formed():
    for contract_id, rpc in contracts.RPC.items():
        package, kind, name = rpc.idl.split("/")
        assert kind == "srv" and name.endswith(".srv"), contract_id


def test_package_config_keys_validated():
    assert Config({"backend": "ros2"}).backend == "ros2"
    with pytest.raises(ConfigError, match="backend"):
        Config({"backend": "serial"})
    with pytest.raises(ConfigError, match="publish_period_sec"):
        Config({"publish_period_sec": 0})


def test_stop_request_from_another_thread_ends_a_real_time_move(tmp_path):
    clock = MonotonicClock()
    core = ChassisCore(lambda cfg: FakeBackend(clock), clock)
    assert core.init({"map_dir": str(tmp_path)})["ok"] and core.activate()["ok"]
    result = {}
    worker = threading.Thread(
        target=lambda: result.update(core.move({"linear_x": 0.1, "duration_sec": 3.0})))
    worker.start()
    time.sleep(0.2)
    started = time.monotonic()
    assert core.move({})["status"] == "stopped"
    worker.join(timeout=1.0)
    assert not worker.is_alive()
    assert time.monotonic() - started < 0.5
    assert result["status"] == "stopped"


def _standalone_repo() -> bool:
    top = subprocess.run(["git", "-C", str(REPO), "rev-parse", "--show-toplevel"],
                         capture_output=True, text=True)
    return top.returncode == 0 and Path(top.stdout.strip()).resolve() == REPO


@pytest.mark.skipif(not _standalone_repo(), reason="catalog checks apply to the package's own "
                    "repository; this copy is embedded in another one")
def test_catalog_check_passes_on_this_repo(capsys):
    assert catalog_check.main(["--repo", str(REPO)]) == 0
    assert "6/6 passed" in capsys.readouterr().out


def _repo_with(tmp_path, manifest, name="primitive-acme-base-chassis-rbnx"):
    repo = tmp_path / name
    repo.mkdir()
    (repo / "package_manifest.yaml").write_text(yaml.safe_dump(manifest))
    subprocess.run(["git", "init", "-q", str(repo)], check=True)
    subprocess.run(["git", "-C", str(repo), "add", "package_manifest.yaml"], check=True)
    return repo


GOOD = {"manifestVersion": 1, "start": "true",
        "package": {"name": "robonix.primitive.acme.base.chassis", "version": "0.1.0",
                    "description": "d", "license": "Apache-2.0",
                    "maintainers": ["A B <a@example.org>"]},
        "capabilities": [{"name": "robonix/primitive/chassis/move"}], "depends": []}


@pytest.mark.parametrize("change, failing", [
    (lambda m: m["package"].update(name="robonix.primitive.acme.other.chassis"), "name"),
    (lambda m: m["package"].pop("license"), "fields"),
    (lambda m: m["package"].update(maintainers=["just a name"]), "maintainers"),
    (lambda m: m["capabilities"].append({"name": "robonix/primitive/chassis/driver"}),
     "contracts"),
    (lambda m: m["capabilities"].append({"name": "acme/private/thing"}), "contracts"),
    (lambda m: m["depends"].append({"name": "x"}), "depends"),
])
def test_catalog_check_catches_each_rule(tmp_path, capsys, change, failing):
    assert catalog_check.main(["--repo", str(_repo_with(tmp_path, GOOD))]) == 0
    capsys.readouterr()
    manifest = yaml.safe_load(yaml.safe_dump(GOOD))
    change(manifest)
    shutil.rmtree(tmp_path / "primitive-acme-base-chassis-rbnx")
    assert catalog_check.main(["--repo", str(_repo_with(tmp_path, manifest))]) == 1
    failed = [line.split()[2].rstrip(":") for line in capsys.readouterr().out.splitlines()
              if line.startswith("FAIL")]
    assert failed == [failing]


def test_init_waits_for_a_backend_that_connects_shortly_after_start(tmp_path):
    """A device side that needs a moment for its first message must not fail init."""
    from harness import Facade
    chassis = Facade(tmp_path)
    chassis.fake_set(connected=False)
    chassis.schedule(0.3, lambda: chassis.fake_set(connected=True))
    reply = chassis.init({})
    assert reply["ok"], reply
    assert chassis.state() == "inactive"
