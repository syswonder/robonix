# TG-9801 USB–RS485 primitive

Host-side serial driver, independent of the arm. Configure port/windows_port, 115200 baud, Modbus device ID, speed and force defaults in the deployment manifest. Build and start through rbnx; dependencies stay in this package's virtual environment.

The generic stack calls the official gripper/info, gripper/open and gripper/grip MCP contracts. relative_speed=0 and relative_effort=0 select configured defaults; nonzero values are rejected because a calibrated relative mapping is not declared. Adaptive grip uses expected_object_width_valid=false. Width and force ranges remain invalid: raw positions are not metres and device force percentages are not newtons.

Read measured feedback via gripper/get_state (gRPC), gripper/state (stream) or the vendor tg9801/get_state diagnostic. No unverified move-in-metres or jaw-stop contract is declared. Arm stop does not stop jaws.

Diagnostics retain tg9801/get_state, wait_for_state, close, set_parameters and optional raw move_position; write-path trial guards apply to legacy diagnostics. The old tg9801/info/open/grip aliases were retired because MCP leaf names collide with canonical tools on the installed framework. Use standard gripper/info/open/grip instead. Poll measured feedback after every accepted operation.

See [the acceptance checks](../../docs/ACCEPTANCE-zh.md) and the deployment configuration. Protocol and Windows relay licensing are documented in LICENSE, LICENSE-WINDOWS-SERIAL and LICENSE-CONTRACTS.
