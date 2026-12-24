# Redstone elevator controllers and fill doors (0.2.0)

Each `robonix_minecraft:elevator_controller` block outputs 0 or 15 on its `facing` side. One elevator can use several controllers. For two floors, connect six controllers to separate command blocks set to **Impulse**, **Unconditional**, and **Needs Redstone**.

| Controller | Action                                    |
| ---------- | ----------------------------------------- |
| 1          | Open the first-floor door with `fill`     |
| 2          | Restore the first-floor door with `fill`  |
| 3          | Move from the first cabin to the second   |
| 4          | Open the second-floor door with `fill`    |
| 5          | Restore the second-floor door with `fill` |
| 6          | Move from the second cabin to the first   |

All six actions use short pulses. The Python controller turns power off for two server ticks, turns it on for at least four ticks, then turns it off again. The command blocks change the door or player position, and the change persists after the pulse. The controller handles redstone output and status queries. For a moving cabin without manual wiring, see the [multiplayer guide](elevator-multiplayer.md) for `robonix_minecraft:elevator_station` and `/robonix_elevator`.

## Build and test

```bash
./gradlew build test compileGameTestJava
python3 -m unittest discover -s tests -p test_elevator_controller.py -v
```

Install `build/libs/robonix_minecraft-0.2.0.jar` on both the server and client. Keep one version in each `mods/` directory. Use Minecraft 1.20.4 and Forge 49.2.0, and set `enable-command-block=true` for redstone controllers.

After a restart the server listens at `127.0.0.1:25577`. The endpoint accepts controller reads and writes, native elevator commands, and status queries. It cannot run arbitrary game commands. The elevator process connects directly to the server and can control doors with no players online. The robot client handles perception and movement. Only legacy client forwarding over Forge protocol 2 requires a player with operator level 2.

See the [multiplayer guide](elevator-multiplayer.md) for upgrades and port settings. If the elevator process runs on another host, use SSH local forwarding to reach the loopback endpoint.

Keep the facility chunks loaded and ticking. Use `forceload` for facilities far from spawn when no players are online. The endpoint never loads or generates chunks.

## Command block examples

Replace these coordinates with your own. Omit the leading slash in command blocks. The example uses a glass door from `(10,64,20)` to `(11,66,20)` on the first floor and a second door eight blocks higher.

Open and close the first-floor door.

```mcfunction
fill 10 64 20 11 66 20 minecraft:air replace minecraft:glass
fill 10 64 20 11 66 20 minecraft:glass replace minecraft:air
```

Open and close the second-floor door.

```mcfunction
fill 10 72 20 11 74 20 minecraft:air replace minecraft:glass
fill 10 72 20 11 74 20 minecraft:glass replace minecraft:air
```

Restrict upward and downward travel to the named robot inside the source cabin.

```mcfunction
execute as @a[name=robonix_agent,x=10,y=64,z=21,dx=2,dy=2,dz=2] run tp @s 11.5 72 22.5 180 0
execute as @a[name=robonix_agent,x=10,y=72,z=21,dx=2,dy=2,dz=2] run tp @s 11.5 64 22.5 180 0
```

Place the entire player inside the destination cabin and match the orientation on the destination floor map. Keep `UpdateLastExecution:1b` enabled to check the execution tick and success count. During debugging, trigger only circuits whose bindings you have verified.

## Bind the controllers

Replace the dimensions, coordinates, and materials below with values from your saved world. Configure these fields for each floor.

- `door_open_controller` and `door_close_controller` identify the controllers that open and close the door.
- `door_open_command_block` and `door_close_command_block` identify the command blocks. Specify these for wired connections. You can omit them for adjacent blocks.
- `door_region` gives the dimension, integer `min` and `max` coordinates, and `closed_block` material.
- `cabin_bounds` defines the space that must contain the player to confirm travel.
- `transport` maps destination floors to controller IDs. Use `transport_command_blocks` to specify wired command blocks by destination.

```json
{
  "elevator_mod_host": "127.0.0.1",
  "elevator_mod_port": 25577,
  "minecraft_player": "robonix_agent",
  "initial_floor": "1F",
  "floors": {
    "1F": {
      "door_open_controller": "minecraft:overworld@4,64,1",
      "door_close_controller": "minecraft:overworld@4,64,2",
      "door_region": {"dimension":"minecraft:overworld","min":[10,64,20],"max":[11,66,20],"closed_block":"minecraft:glass"},
      "cabin_bounds": {"dimension":"minecraft:overworld","min":[10,64,21],"max":[12,66,23]},
      "transport": {"2F": "minecraft:overworld@4,64,3"}
    },
    "2F": {
      "door_open_controller": "minecraft:overworld@4,72,1",
      "door_close_controller": "minecraft:overworld@4,72,2",
      "door_region": {"dimension":"minecraft:overworld","min":[10,72,20],"max":[11,74,20],"closed_block":"minecraft:glass"},
      "cabin_bounds": {"dimension":"minecraft:overworld","min":[10,72,21],"max":[12,74,23]},
      "transport": {"1F": "minecraft:overworld@4,72,3"}
    }
  }
}
```

Both `door_region` and `cabin_bounds` include both corners, as `fill` does. Doors can contain up to 4096 blocks. Air cannot be the closed door material. The whole region must lie in valid, loaded chunks. The player's full server-side bounding box must fit inside `[min, max + 1]`.

The adapter uses `elevator_mod_host` and `elevator_mod_port` (default `127.0.0.1:25577`) without falling back to the client. For fixed cabins, `initial_floor` selects the initial service floor and defaults to the first configured floor. Startup requires no robot map. Set `minecraft_player` to the robot's Minecraft username, independently of the Robonix `robot_id`. The player must be online to confirm travel.

Give each controller a distinct native ID such as `minecraft:overworld@4,64,1`. After the robot client has observed the controllers at close range, list them with this command.

```bash
python3 scripts/elevator_controller.py list
```

Replace all placeholder coordinates and IDs. Check for missing bindings before connecting. Migrate legacy `door_controller` and `doors` settings to the fields above.

## Verify doors and arrival

The server reports `open` when all door blocks are air, `closed` when all match the configured material, and `unknown` otherwise. The adapter stops with an error on unknown states. If the door is already in the requested state, the adapter returns immediately. Otherwise it requires a new successful command and a change in the door blocks.

Before travel, confirm that both doors are closed and the robot is fully inside the source cabin. Arrival requires the same player UUID, a new successful command execution, and the entire player inside the destination `cabin_bounds`. A matching height or redstone acknowledgment alone cannot confirm arrival. The robot waits for the elevator's arrival report before switching maps.

## Local debugging

Read the first-floor opening controller and inspect the door region. The following pulse commands trigger the door and transport controllers.

```bash
python3 scripts/elevator_controller.py get --pos 4 64 1 \
  --door-min 10 64 20 --door-max 11 66 20 --closed-block minecraft:glass
python3 scripts/elevator_controller.py pulse --pos 4 64 1 \
  --door-min 10 64 20 --door-max 11 66 20
python3 scripts/elevator_controller.py pulse --pos 4 64 3 \
  --door-min 10 64 20 --door-max 11 66 20
```

Keep the dedicated server running. The script uses `127.0.0.1:25577` by default. Override the address with `--host` and `--port` or set `RBNX_MINECRAFT_ELEVATOR_PORT`. The `list` command queries the client on `--client-port` (default `25576`). The `ride` command uses server observations and requires `--player`.

The script tries to switch off power after a pulse or failed wait. If the process is killed or disconnected, use `off` before retrying. The `ride --source ... --target ...` smoke test checks the player's feet. The full adapter checks the bounding box.

Example JSON Lines request over loopback

```json
{"id":"1","cmd":"elevator_controller_get","dimension":"minecraft:overworld","x":4,"y":64,"z":1,"door_region":{"dimension":"minecraft:overworld","min":[10,64,20],"max":[11,66,20],"closed_block":"minecraft:glass"}}
```

Optionally include `player` (the robot username) and `"command_block": {"x":4,"y":64,"z":2}` for a command block in the same dimension. If the player is missing or offline, the server returns `player_online=false`. Door control remains available. Confirm that the player is online before transport.

The response retains `type/id/ok/result`, controller output, and the adjacent command block's `command_tick` and `command_success`. It adds `state`, `total_blocks`, `air_blocks`, `closed_blocks`, and `other_blocks` under `door_region`, plus `player.uuid` and `player.bounds.min/max`. Legacy iron-door queries still accept `doors`. The adapter uses `door_region`.
