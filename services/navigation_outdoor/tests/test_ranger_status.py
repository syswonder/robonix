from types import SimpleNamespace
import pytest
from outdoor_nav.ranger_status import status


@pytest.mark.parametrize("state,mode,error,ready", [
    (0,1,0,True), (0,0,0,False), (0,3,0,False), (1,1,0,False),
    (2,1,0,False), (0,1,32,False), (0,9,0,False)])
def test_chassis(state, mode, error, ready):
    msg = SimpleNamespace(vehicle_state=state, control_mode=mode, error_code=error,
                          motion_mode=0, battery_voltage=49.59999)
    assert status(msg, None) is None
    assert status(msg, (state,mode,error+1)) is None
    data = status(msg, (state,mode,error))
    assert data["ready"] is ready
    assert data["battery_voltage"] == 49.6
