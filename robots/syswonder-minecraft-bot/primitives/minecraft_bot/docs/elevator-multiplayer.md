# Multiplayer elevator setup

Version 0.2.0 runs elevator controls on the dedicated server. The robot uses a separate client connection for perception and movement.

```text
Robonix elevator → server 127.0.0.1:25577 → redstone controllers or moving cabins
Robonix robot → client 127.0.0.1:25576 → perception and movement
```

Both elevator systems share the server endpoint and work without an extra Minecraft client.

1. **Redstone controllers** (`robonix_minecraft:elevator_controller`) send signals of 0 or 15 to adjacent or wired command blocks. Use `elevator_controller_get` and `elevator_controller_set` with `door_region` to check the actual door blocks.
2. **Moving cabins** (`robonix_minecraft:elevator_station`) group stations at the same X and Z coordinates into a shaft. Server ticks move the cabin and check for doorway obstructions. Use `elevator_list`, `elevator_status`, `elevator_call`, `elevator_door`, and `elevator_move`, or use the in-game `/robonix_elevator` command and clickable floor panel. The `build`, `rename_floor`, and `resize` commands require operator level 2. Level 2 operators and creative mode players can also Shift-right-click to build the shaft.

The endpoint accepts only loopback connections and provides no arbitrary command execution or RCON access. Use SSH local port forwarding for remote access. Set `RBNX_MINECRAFT_ELEVATOR_PORT` on the server to change the default port (`25577`) or set it to `0` to disable the endpoint. Keep the facility chunks loaded and ticking. The endpoint never loads or generates chunks.

## Installation

1. Use Minecraft Java 1.20.4, Forge 49.2.0, and JDK 17.

2. Build the mod from this package directory.

   ```bash
   ./gradlew build test compileGameTestJava
   ```

3. Save the world and shut down the server. Back up older versions outside `mods/`. Copy `build/libs/robonix_minecraft-0.2.0.jar` into `mods/` on the server and each participating Forge client. Use the same build on both sides. The Forge channel retains protocol version 2. Client sessions do not affect the dedicated TCP endpoint.

4. For redstone controllers, set `enable-command-block=true` in `server.properties`. Start the server. Configure `elevator_mod_host` and `elevator_mod_port` in the elevator adapter (defaults `127.0.0.1` and `25577`). The robot client still uses port `25576`.

5. Direct server control works independently of player permissions. Legacy Forge client forwarding requires a player with operator level 2 or higher.

Start a client when the robot needs perception or movement. Join through the launcher or run the development client.

```bash
DISPLAY=:48 MC_HOST=127.0.0.1 MC_PORT=25565 MC_USERNAME=robonix_agent \
  ./scripts/run-client.sh
```

Set `DISPLAY` to an available local display and `MC_HOST` to the multiplayer server. The script's offline username works on servers configured for offline mode. For authenticated servers, sign in through the Forge launcher.

## Check the connection

Once the server listens on port `25577`, substitute the coordinates of a controller you placed. Verify its wiring before sending a pulse.

```bash
python3 scripts/elevator_controller.py get --pos 4 64 1
python3 scripts/elevator_controller.py pulse --pos 4 64 1
python3 scripts/elevator_controller.py off --pos 4 64 1
```

`get` returns the server's `game_time`, controller output, player information, and optional door state. `pulse` resets the output and uses server ticks to trigger the command block. Requests fail if the mod is missing, the chunk is unloaded, or the target block is not a controller.

Keep the controller and cabin chunks loaded. Configure transport command blocks as **Impulse**, **Unconditional**, and **Needs Redstone**. Restrict each command to the robot and its source cabin. Keep `UpdateLastExecution:1b` enabled. A redstone acknowledgment confirms the output setting. Follow the [controller guide](elevator-controller.md) to verify arrival.
