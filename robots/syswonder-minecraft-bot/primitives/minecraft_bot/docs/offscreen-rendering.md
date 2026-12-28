# Run Minecraft on an off-screen NVIDIA display

RGB and depth capture read the Minecraft client's OpenGL framebuffer. The client must render continuously, even when you run it without a monitor, keyboard, or mouse.

## Start the client

Set these variables before your usual `rbnx` start command.

```bash
export RBNX_MINECRAFT_USE_NVIDIA=1
export MC_NVIDIA_DISPLAY=:48
```

The launcher starts a dedicated NVIDIA Xorg server without `sudo` and shuts it down when the client exits. To keep the display running across client sessions, start it separately in a terminal or tmux window.

```bash
./scripts/run-nvidia-display.sh
```

Start the client with `rbnx` to reuse that display. Open <http://127.0.0.1:8765/> to view the game. Stop the client before pressing Ctrl-C in the display terminal.

## Desktop isolation

`UseDisplayDevice none` disables physical display output. On its own, it still allows Xorg to switch Linux virtual terminals and discover physical input devices. The launcher runs Xorg as the current user with these settings.

- `-seat minecraft-48` separates the display from the desktop's `seat0`.
- `-novtswitch -sharevts` prevents automatic terminal switching and exclusive access.
- `AutoAddDevices` and `AutoEnableDevices` are false to keep physical keyboards and mice off this display.
- `AutoAddGPU` and `AutoBindGPU` are false. `-isolateDevice` selects the NVIDIA GPU.
- `UseDisplayDevice none` keeps the virtual framebuffer active without driving a monitor.
- The display uses its own Xauthority cookie and disables TCP with `-nolisten tcp`.

The client sets `pauseOnLostFocus:false` and `fullscreen:false`. If NVIDIA display initialization fails, the launcher exits and leaves the desktop display alone.

## Troubleshooting

Install the NVIDIA Xorg and GLX modules, `xauth`, `mcookie`, `flock`, and `xdpyinfo`. On Ubuntu the launcher uses `/usr/lib/xorg/Xorg` directly because `Xorg.wrap` may require a console login. Check the end of the Xorg log printed on startup failure.

`MC_NVIDIA_DISPLAY` accepts `48` or `:48`. For display 48 the default authentication file is `${XDG_RUNTIME_DIR:-$HOME/.cache/robonix}/minecraft-xauth-48`. When reusing a display, the launcher checks this file first to avoid using the desktop's Xwayland credentials.

Verify the setup on your host after changing NVIDIA driver versions or when the desktop shares the same GPU.
