# LinkerHand O6 hand primitive

*[Chinese](./README_zh.md)*

`robonix.primitive.linkerbot.linker_hand_o6.hand` — Robonix primitive for the LinkerHand O6 (and BeingBeyond D1 compatible) six-axis dexterous hand, served over gRPC with no ROS backend and no vendored vendor SDK.

## Capabilities

| Contract                                         | Transport | What it does                            |
| ------------------------------------------------ | --------- | --------------------------------------- |
| `robonix/primitive/hand/info`                    | gRPC      | axis layout (`JointInfo[]`, 6 axes)     |
| `robonix/primitive/hand/move_joint`              | gRPC      | axis-level position control             |
| `robonix/primitive/hand/set_joint_speed_limits`  | gRPC      | per-axis speed ceilings                 |
| `robonix/primitive/hand/set_joint_torque_limits` | gRPC      | per-axis torque ceilings                |
| `robonix/primitive/hand/get_state`               | gRPC      | fresh positions, motion flag and faults |

The lifecycle contract (`robonix/lifecycle/driver`) is provided by the framework. All four hand contracts above are global contracts resolved from the robonix source tree; this package ships only one consumer-side contract, `robonix/primitive/jaka/rs485` (not declared in the manifest), used to reach the hand through another provider's JAKA RS485 channel.

## Transports

`transport` (or `bus`) picks the link; the default auto-selects:

| Transport    | Selection                | Link                                                                                         |
| ------------ | ------------------------ | -------------------------------------------------------------------------------------------- |
| `can`        | default                  | SocketCAN via `python-can` (O6 or BeingBeyond D1 hand)                                       |
| `rs485`      | `modbus_port`/`port` set | USB/serial RS485, Modbus RTU via `pymodbus`                                                  |
| `jaka_rs485` | `arm_provider_id` set    | O6 on the JAKA controller end RS485 channel, via the `robonix/primitive/jaka/rs485` provider |

Environment fallbacks: `O6_HAND_TRANSPORT`, `O6_HAND_TYPE` / `D1_HAND_TYPE`, `O6_HAND_CAN` / `D1_HAND_CAN`, `O6_HAND_PORT`, `O6_HAND_BAUD`, `O6_HAND_ARM_PROVIDER`, `O6_HAND_RS485_CHN`. Optional init `speed` / `torque` are six-element lists; values > 1 are treated as firmware 0..255 and divided by 255.

## Axis layout (firmware order)

| #   | Name               | Finger | Type   |
| --- | ------------------ | ------ | ------ |
| 0   | `thumb_cmc_pitch`  | thumb  | bend   |
| 1   | `thumb_cmc_yaw`    | thumb  | oppose |
| 2   | `index_mcp_pitch`  | index  | bend   |
| 3   | `middle_mcp_pitch` | middle | bend   |
| 4   | `ring_mcp_pitch`   | ring   | bend   |
| 5   | `pinky_mcp_pitch`  | pinky  | bend   |

## Units

Every value crossing gRPC is normalized to **[0, 1]**: position `1` = flexed (`0` = extended; `thumb_cmc_yaw` `1` = full opposition), speed/torque `1` = max. The wire protocol inverts position raw values (`0` = fully flexed, `255` = extended) and leaves speed/torque non-inverted.

## Build and test

```sh
bash scripts/build.sh   # uv venv in rbnx-build/venv + rbnx codegen
bash scripts/test.sh    # no-hardware unit tests
```

For `transport: can`, bring the interface up beforehand (`sudo ip link set can0 up type can bitrate 1000000`) or set `PREFLIGHT_SUDO_PASS`. For `transport: rs485` add the user to `dialout`.
