"""Fixtures for the conformance suite (see spec/BEHAVIOR.md section 2)."""
import pytest

from harness import Facade


@pytest.fixture
def bare_chassis(tmp_path):
    """Constructed, not initialised: for config and lifecycle tests."""
    return Facade(tmp_path)


@pytest.fixture
def chassis(tmp_path):
    """Initialised with an empty config and activated."""
    facade = Facade(tmp_path)
    assert facade.init({})["ok"]
    assert facade.activate()["ok"]
    return facade
