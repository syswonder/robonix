# Generic Redstone I/O (`robonix_minecraft:redstone_io`)

`robonix_minecraft:redstone_io` is a general-purpose directional redstone I/O block that can be wired to any custom redstone contraption (doors, lighting, pistons, minecart launchers, farms, command blocks, etc.) independently of the elevator blocks.

- **Output face (`facing`)**: emits both weak and strong (direct) analog redstone signal strength `0..15` (also controllable via boolean `powered: false/true` mapped to `0/15`).
- **Other five faces**: read incoming weak or direct redstone signals (`0..15`) from adjacent loaded blocks.
- **Arbitrary block reader (`redstone_read`)**: reads redstone signal strength, `is_signal_source`/`emitted_signal`, neighbor/direct power, block properties (`POWER`, `POWERED`, `LIT`), and comparator analog output (`analog_output`) at any loaded coordinate:
  - For redstone sources (`is_signal_source=true`, e.g. `redstone_block`, `redstone_torch`, `comparator`, `repeater`, `redstone_wire`, `lever`, `pressure_plate`, `redstone_io`), `signal` reflects the block's own emitted level (`0..15`, e.g. `1..15` for a comparator or `0` for an unlit torch even on a powered block).
  - For non-source blocks (`is_signal_source=false`), `signal` reflects received redstone power (`best_neighbor_signal` / `block_power` / `block_powered`), while comparator-readable containers (`composter`, `chest`, `cauldron`, etc.) expose fill level in `analog_output` (`0..15` or `null`).

The legacy `robonix_minecraft:elevator_controller` block and `scripts/elevator_controller.py` are unchanged.

## Security & Runtime Notes

- Dedicated-server TCP endpoint (`RBNX_MINECRAFT_ELEVATOR_PORT`, default `25577`, set `0` to disable) binds to `127.0.0.1` only.
- Client-side loopback TCP endpoint (`RBNX_MINECRAFT_MOD_PORT`, default `25576`) forwards `redstone_io_get`, `redstone_io_set`, and `redstone_read` over the `robonix_minecraft:redstone_io` Forge channel and requires operator permission level `2` on the server.
- Chunks are never force-loaded: target coordinates outside world bounds or in unloaded chunks return an error, and unloaded neighbor faces of a `redstone_io` block or `redstone_read` target report `0`.

## JSON-Lines Protocol Examples

Read a `redstone_io` block state and its five input faces:

```json
{"id":"1","cmd":"redstone_io_get","dimension":"minecraft:overworld","x":4,"y":64,"z":1}
```

Set analog output strength `7` (or use `"powered": true` / `false` for `15` / `0`; do not send both fields):

```json
{"id":"2","cmd":"redstone_io_set","dimension":"minecraft:overworld","x":4,"y":64,"z":1,"power":7}
```

Read redstone state at any loaded block (wire, lever, pressure plate, repeater, composter, container, etc.):

```json
{"id":"3","cmd":"redstone_read","dimension":"minecraft:overworld","x":6,"y":64,"z":1}
```

## CLI Usage (`scripts/redstone_io.py`)

```bash
python3 scripts/redstone_io.py list
python3 scripts/redstone_io.py get --pos 4 64 1
python3 scripts/redstone_io.py set --pos 4 64 1 --power 7
python3 scripts/redstone_io.py on --pos 4 64 1
python3 scripts/redstone_io.py off --pos 4 64 1
python3 scripts/redstone_io.py pulse --pos 4 64 1 --power 12 --ticks 6
python3 scripts/redstone_io.py wait-input --pos 4 64 1 --side west --min-signal 1 --timeout 10
python3 scripts/redstone_io.py read --pos 6 64 1
python3 scripts/redstone_io.py wait-signal --pos 6 64 1 --min-signal 5 --max-signal 15 --timeout 10
python3 scripts/redstone_io.py wait-signal --pos 7 64 1 --field analog_output --min-signal 4 --max-signal 8 --timeout 10
```

## Python Automation Snippet

```python
from scripts.redstone_io import RedstoneClient, wait_signal

client = RedstoneClient(port=25577)
door_io = client.io((4, 64, 1))

# Wait for a sensor on the west input face, then emit an analog pulse of 10 for 8 ticks.
door_io.wait_input(side="west", min_signal=1, timeout=15.0)
door_io.pulse(ticks=8, power=10, timeout=10.0)

# Monitor a redstone source (e.g. comparator or redstone wire) via `signal`.
state = wait_signal(client, (6, 64, 1), min_signal=4, timeout=10.0)
print(state["block"], state["signal"], state["emitted_signal"])

# Monitor a non-source container/composter directly via `analog_output`.
composter = wait_signal(client, (7, 64, 1), min_signal=4, timeout=10.0, field="analog_output")
print(composter["block"], composter["analog_output"])
```
