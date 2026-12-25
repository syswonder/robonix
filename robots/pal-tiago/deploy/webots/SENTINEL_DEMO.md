# Webots Sentinel demo

The demo manifest seeds the local Sentinel rule file from `sentinel-rules.v1.json` on first boot. The seed allows administrators to call `robonix/skill/*` and denies those calls for other users. Rules changed later through Sentinel persist across restarts. To reset the policy, stop the demo, move `~/.robonix/data/sentinel-rules.json` to an unused backup path, and boot the same manifest again. Executor recreates the rule file from the versioned seed at startup.

Start the Webots simulator with `bash robots/pal-tiago/deploy/webots/sim/start.sh`. In a second terminal, build and boot the demo deployment.

```bash
rbnx build -f robots/pal-tiago/deploy/webots/robonix_manifest.sentinel-demo.yaml
rbnx boot -f robots/pal-tiago/deploy/webots/robonix_manifest.sentinel-demo.yaml
```

From another terminal on the robot, run `rbnx login admin`. On first boot, Keystone writes the generated password to `~/.robonix/data/keystone-bootstrap-admin.txt` unless a bootstrap password was supplied.

The demo requires a Keystone session to submit or cancel plans. Anyone can list active plans. The demo starts the simulated camera. To observe the skill rule, register a skill and call it through Executor. If you add Pilot or Liaison to this manifest, set `require_keystone: true` in each component's configuration to require login at those entry points as well. For a runnable administrator and operator comparison using a built-in capability, run `bash scripts/test_sentinel_keystone.sh` as described in the [Sentinel README](../../../../system/sentinel/README.md).

The management endpoint listens on `127.0.0.1:50062` and requires an administrator session. Calls outside `robonix/skill/*` are allowed unless another rule matches.
