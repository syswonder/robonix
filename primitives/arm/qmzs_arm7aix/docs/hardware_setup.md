# Hardware setup - U2CAN serial

This page covers the host side of the U2CAN adapter: finding the serial device,
granting access to it, and diagnosing a feedback timeout at activation. The
electrical arms-side wiring and motor calibration are not described here; the
per-joint IDs, zero offsets, directions and limits are in
[`config/arm7aix.yaml`](../config/arm7aix.yaml).

## Find the serial device

Connect the U2CAN adapter to the host and list the USB serial devices:

```bash
ls -l /dev/ttyACM* /dev/ttyUSB* 2>/dev/null
```

Put the device the host actually reported into `transport.port` in
[`config/arm7aix.yaml`](../config/arm7aix.yaml):

```yaml
transport:
  port: /dev/ttyACM0
```

The default is `/dev/ttyACM0`. With several USB serial devices connected, or
after unplugging and replugging the adapter, the number can change to
`ttyACM1`, `ttyUSB0`, and so on; always use what the host reported. The serial
link uses `serial_baudrate: 921600` with 8N1 framing, and the classic CAN
bitrate of the U2CAN adapter (`can_bitrate: 1000000`) is configured on the
adapter itself with the vendor tool; it is not set by this package.

## Serial permissions

The user that starts the primitive needs read/write access to the serial device.
The usual setup is to add the user to the `dialout` group, then log out and back
in:

```bash
sudo usermod -aG dialout "$USER"
id -nG
ls -l /dev/ttyACM0
```

Do not run the primitive or `rbnx boot` with `sudo`; fix group membership
instead.

## Feedback timeout at activation

If activation fails, `rbnx-boot/logs/arm7aix_controller.log` contains messages
like:

```text
[Motor mode] Read after connection failed; mode remains UNKNOWN: timed out reading motor CTRL_MODE (RID 10) for: joint1, ..., joint7
failed to connect to ARM7AIX: fresh feedback from all seven motors did not arrive before timeout
```

This means the serial port opened, but no motor answered on the bus. The first
line means the SDK's motor-mode read after connecting failed and the mode remains
UNKNOWN; the second line is the activation failure. Check these in order:

1. The arm main power, driver-board power and the hardware emergency stop are
   powered and reset.
2. The U2CAN adapter is connected to the arm's CAN bus (not only to the host
   USB), and `CAN_H`/`CAN_L` plus the bus termination resistors are correct.
3. `transport.serial_baudrate` in `config/arm7aix.yaml` (default 921600) matches
   the motor firmware, and the adapter's classic CAN bitrate (default 1 Mbit/s)
   matches the bus.
4. The seven motor IDs match `motors.*.can_id` / `motors.*.master_id` in
   `config/arm7aix.yaml`, with no ID conflict.
5. Use `rbnx caps -v` to confirm the provider reached `ACTIVE`; motion and
   feedback topics only work after that. `rbnx describe --provider arm7aix_controller`
   shows the registered capability surface.

Until activation succeeds, the provider publishes no `/arm7aix/joint_states`
feedback and motion topics have no effect. Fix the bus and restart the provider
rather than sending command messages repeatedly.

## Before the first motion

- Verify that `config/arm7aix.yaml` matches the physical arm: serial port, motor
  IDs, zero offsets, directions, gear ratios, joint limits and
  `installation.base_rpy`. A mismatched zero offset or direction can move the
  arm the wrong way or trip a limit.
- Confirm the workspace is clear and the hardware emergency stop is reachable
  and independent of this software. `joint_disable` removes holding torque and
  is not an emergency stop.
- Activation only reads feedback; the first valid `joint_command` or
  `pos_command` enables all seven drives automatically. See
  [`CAPABILITY.md`](../CAPABILITY.md) for the exact enable/disable semantics and
  the endpoint-only limits of `pos_command`.
