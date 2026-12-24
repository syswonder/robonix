# config/ - robot-specific configuration

This directory holds only the parameters for **this robot**. For reusable driver or algorithm changes, please submit them to the corresponding primitive or skill repository.

- `handeye/`: hand-eye calibration output directory; files are generated on site and **not committed** (`.gitignore` ignores `*.json`, `*.npy`, and `*.yaml`).
  See [`handeye/README.md`](handeye/README.md).
- Grasp/place parameters (`arm_provider_id`, `default_z_m`, `approach_height_m`, etc.) are written in `robonix_manifest.yaml`
  under `skill[qmzs_grasp].config`; no separate file is created.
- Serial/motor parameters belong to the built-in configuration of the `arm7aix_controller` primitive (`config/arm7aix.yaml`). **Do not** put a file with the same name here:
  when resolving configuration, the primitive checks the package root first and then the deployment directory, so a same-named file on the deployment side is silently ignored. If an on-site override is really needed, use a unique filename, for example
  `config/arm7aix.deploy.yaml`, and write `sdk_config: config/arm7aix.deploy.yaml` in the manifest.
