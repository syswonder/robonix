import pytest
from outdoor_nav.core.speed_limit import SpeedLimit


def test_terrain_is_explicit_and_independent():
    speed = SpeedLimit(dict(max_speed_mps=1., flat_speed_mps=.4, stairs_speed_mps=.15))
    speed.update(dict(terrain="flat", speed_mps=.8))
    assert speed.values == {"flat": .8, "stairs": .15}
    applied = []
    speed.update(dict(terrain="stairs", speed_mps=.25), apply_stairs=applied.append)
    assert applied == [.25] and speed.values == {"flat": .8, "stairs": .25}
    for terrain in ("", "both", None):
        with pytest.raises(ValueError):
            speed.update(dict(terrain=terrain, speed_mps=.4))
    for value in (True, 0., 1.01, float("nan")):
        with pytest.raises(ValueError):
            speed.update(dict(terrain="stairs", speed_mps=value))
    def reject(value):
        raise ValueError("rejected")
    with pytest.raises(ValueError):
        speed.update(dict(terrain="stairs", speed_mps=.3), apply_stairs=reject)
    assert speed.values["stairs"] == .25
    speed.update(dict(terrain="flat", direction="slower"), adjust=True)
    speed.update(dict(terrain="stairs", direction="normal"), adjust=True)
    assert speed.values == {"flat": .7, "stairs": .15}
