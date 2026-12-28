# Dedicated sport actions

[Chinese operator guide](README-zh.md)

This deployment runs seven named skills with a single runtime and SDK daemon. It leaves navigation and following controllers out of the deployment. End any other chassis session before switching to this profile.

1. Follow the [skill build and offline checks](../../skills/go2_sport_actions/README.md) from `robots/unitree-go2`.
2. Source `scripts/env.sh`. Set `FUNASR_MODEL_DIR`, `GO2_SDK_SOCKET` and `GO2_NETWORK_INTERFACE` for the target. Supply `VLM_BASE_URL`, `VLM_MODEL` and `VLM_API_KEY` in the environment. Keep credentials out of this checkout.
3. For a supervised deployment, verify the robot, area and controller with the operator. Run `bash deploy/sport-actions/start.sh`. Connect Client to the running Liaison and audio bridge. Inspect `rbnx tools` for the seven named providers.

Pilot selects a skill by description. The [Mandarin example sequence](../../skills/go2_sport_actions/examples/demo_sequence_zh.json) is a set of individual requests. Observe the posture and wait for terminal status between requests. Any skill can ask the shared runtime to cancel the active action. Verify stopping locally.

The optional loopback phrase router listens on port 18081 and supports a fixed vocabulary. End the sport deployment before returning to navigation or following.
