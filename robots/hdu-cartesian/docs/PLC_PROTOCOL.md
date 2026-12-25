# PLC TCP Protocol (CASS / AA55)

> **Authority.** The authoritative PLC-side specification lives in the PLC-side repository (https://github.com/HDU-FROST/PLC-cartesian). This document is the Robonix-side summary matching the primitive implementation's `plc_sdk`:
>
> - [`protocol.py`](https://github.com/syswonder/primitive-hdu-cass-plc-rbnx/blob/dev/hdu_cass_plc/plc_sdk/protocol.py)
> - [`client.py`](https://github.com/syswonder/primitive-hdu-cass-plc-rbnx/blob/dev/hdu_cass_plc/plc_sdk/client.py)
> - [`link.py`](https://github.com/syswonder/primitive-hdu-cass-plc-rbnx/blob/dev/hdu_cass_plc/link.py)

## 1. Transport

| Property            | Value                                                                                 |
| ------------------- | ------------------------------------------------------------------------------------- |
| Roles               | PLC is the TCP server; the primitive is the client                                    |
| Endpoint            | `tcp.host` / `tcp.port` from `config/workcell.yaml` (example `192.168.1.50:2000`)     |
| Framing             | Binary, little-endian; fixed AA55 frames                                              |
| Coordinate encoding | Position values are `int32`, `value = actual × 1000` (0.001 resolution, not IEEE 754) |
| Maximum payload     | 512 B (`LEN > 512` is discarded and the receiver resynchronises)                      |

## 2. Frame format

```text
Request    AA 55 | CMD | LEN(2) | SEQ | PAYLOAD | CRC(2)
Response   AA 55 | 80  | LEN(2) | SEQ | PAYLOAD | CRC(2)
```

```text
Offset  Size   Field
0       2      SOF = 0xAA 0x55
2       1      CMD (U8)
3       2      LEN (U16, little-endian; payload bytes, excludes header and CRC)
5       1      SEQ (U8, echoed in the ACK)
6       LEN    PAYLOAD
6+LEN   2      CRC16-Modbus (U16, little-endian)
```

- Total frame length is `8 + LEN` bytes.
- CRC16-Modbus uses initial value `0xFFFF` and reflected polynomial `0xA001` and covers `CMD + LEN + SEQ + PAYLOAD` (bytes `2 .. 5+LEN`); SOF and the CRC field are excluded.
- `SEQ` is chosen by the client (0..255) and echoed by the PLC. Receivers resynchronise on `SOF` and discard bad bytes one at a time when a length or CRC is invalid.

## 3. Commands

| CMD    | Name        | Direction    | Payload                                       | LEN            | Frame      |
| ------ | ----------- | ------------ | --------------------------------------------- | -------------- | ---------- |
| `0x00` | `PING`      | client → PLC | empty                                         | 0              | 8          |
| `0x01` | `POWER_ON`  | client → PLC | empty                                         | 0              | 8          |
| `0x02` | `POWER_OFF` | client → PLC | empty                                         | 0              | 8          |
| `0x03` | `HOME`      | client → PLC | empty                                         | 0              | 8          |
| `0x04` | `MOVE`      | client → PLC | `TYPE(1) SYS(1) + N × int32`                  | `2 + N×4`      | `10 + N×4` |
| `0x05` | `READ_POS`  | client → PLC | `TYPE(1) SYS(1)`                              | 2              | 10         |
| `0x0A` | `CLOSE`     | client → PLC | empty                                         | 0              | 8          |
| `0x80` | `ACK`       | PLC → client | `status U8 + err U16 + busy U8 [+ N × int32]` | 4 or `4 + N×4` |            |

### Coordinates and `TYPE` / `SYS`

| Field  | Value  | Meaning                                                                                                                           |
| ------ | ------ | --------------------------------------------------------------------------------------------------------------------------------- |
| `TYPE` | `0x00` | XYZ, 3 coordinates                                                                                                                |
| `TYPE` | `0x01` | XYZ + RX/RY/RZ, 6 coordinates (must equal PLC-side `ARM1_tsCoordType`, which is `1` in this project; mismatch returns `status=1`) |
| `SYS`  | `0x00` | ACS: joint angles in degrees (`config.dof` joints)                                                                                |
| `SYS`  | `0x01` | MCS: `x, y, z` in mm + `rx, ry, rz` in degrees (base frame, Euler XYZ)                                                            |

Each coordinate is signed `int32`, little-endian, encoded as `round(actual × 1000)`. All values are passed through without unit conversion; wrong units move to the wrong place without an error.

The wire payload is always 6 coordinates on the PLC side (`ARM1_tsCoordType=1`): the primitive pads ACS joints or a 3-element MCS translation target with zeros before sending. `READ_POS` replies contain the same encoded coordinates when the command succeeds.

`HOME` carries no payload; the home pose and sequence are PLC constants (`ARM1_tsHomePos`), not deployment configuration. `MOVE` targets outside the Cartesian workspace box in `config/workcell.yaml` are rejected by the primitive before any frame is sent (`transport_error=12`, `limit_detail`); ACS targets are passed to the PLC and judged by PLC joint limits.

## 4. ACK semantics

- Every client command expects an ACK with the matching `SEQ`.
- The PLC sends the ACK only **after** the action completes (`MOVE` after arrival, `HOME` after homing, `POWER_*` after the enable/disable sequence). While executing a move the PLC does not read new frames (even `PING` gets no reply), so timeouts must be estimated from the motion.
- ACK payload: `status` (U8), `err` (U16 little-endian, motion block ErrorID), `busy` (U8, always `0` in the synchronous model; `1` is not used), followed by position values for successful `READ_POS`.

| `status` | Meaning                                                               |
| -------- | --------------------------------------------------------------------- |
| `0`      | OK                                                                    |
| `1`      | Bad argument (TYPE/SYS mismatch, payload too short, etc.)             |
| `2`      | Motion failure (`err` carries the motion block `ErrorID`)             |
| `3`      | Unknown command                                                       |
| `4`      | Not ready (not powered / position invalid)                            |
| `5`      | PLC internal wait timeout (power wait 20 s, motion/homing wait 120 s) |

Firmware wait limits: `POWER_ON`/`POWER_OFF` wait up to about 20 s for `powerDone`; `HOME`/`MOVE` wait up to about 120 s (`tsWaitMov`). Exceeding them returns `status=5`.

The primitive estimates `MOVE` ACK timeouts conservatively:

- MCS move with a known last MCS position: `max(30, min(unknown_move_timeout_s, distance_mm / move_speed_mm_s × 3 + 15))`;
- otherwise (unknown position or ACS target): `unknown_move_timeout_s` (default `120 s`; ACS angles are not used to estimate a time);
- `move_speed_mm_s` default `200`, `home_timeout_s` default `120`, `power_timeout_s` default `25` (all configurable per deployment manifest; defaults live in the primitive `config.spec`).

## 5. Session lifecycle

- The PLC serves **one TCP session at a time**. The primitive serializes requests to the same `host:port` inside its process; a caller that cannot acquire the session within `queue_timeout_s` receives `transport_error=5`.
- The first request opens the session (the primitive does not connect at INIT). A connection attempt failure cools down for `connect_backoff_s` before the next attempt.
- Normal shutdown sends `CLOSE (0x0A)` and waits for its ACK before closing the socket (when `shutdown_power_off` is true, each healthy connected target first receives `POWER_OFF`; this is disable, not an emergency stop):

```text
client: CLOSE(seq=n)
PLC:    ACK(seq=n, status=0)
client: close(socket)
```

- An abrupt close (SIGKILL, pulled cable) can leave the PLC's state machine stuck between states 20 and 60: TCP connects but frames are never acknowledged. Recover by power-cycling the PLC.
- After a channel-level failure (send failure, ACK timeout, malformed reply, link loss; `transport_error` 1–4), the target is marked **poisoned**: later requests fail fast with `transport_error=1` and no automatic reconnect is attempted. Recover with `rbnx shutdown`, PLC power-cycle, and `rbnx boot`.
- The only in-session retry is `reconnect_grace_s`: if a freshly connected session does not answer `PING`, the primitive waits that long and tries once more (the PLC needs roughly 8 s to accept again after releasing an old session).

## 6. Primitive error model

Two dimensions are kept separate:

- `transport_ok=false`: the frame did not complete a round trip; `plc_status=-1` and `transport_error` explains why (`1` link/poisoned, `2` send, `3` ACK timeout, `4` bad reply, `5` busy/queue timeout, `6` target not in `allowed_hosts`, `7` bad argument, `11` primitive not initialised, `12` outside workspace box).
- `transport_ok=true` and `plc_status != 0`: the PLC received the command and rejected it (`plc_status` is the ACK `status` above).

`get_state` sends `READ_POS` and returns the PLC's measured position (MCS or ACS). Only `powered` and `homed` are inferred by the primitive process from its own command history; they are not PLC-reported values and reset on restart, link failure, or `plc_status=4`.

## 7. Known limitations

- **No `STOP`.** A motion already transmitted cannot be aborted by software; emergency stop is PLC-side hardware only. `POWER_OFF` is disable, not stop.
- **No speed parameter.** Speed/acceleration are PLC-side constants; there is no `SET_PARAM` command.
- **No batching / no real busy status.** One motion command is in flight at a time and the ACK is emitted after completion; `busy` is always `0`.
- **Joint travel is judged by the PLC.** Local validation only checks the Cartesian MCS workspace box and parameter shapes.
- **No feedback stream.** Position is polled with `READ_POS`; the primitive exposes it through `get_state`.
