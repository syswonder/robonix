# Robonix package review

Reviewed on 2026-11-17 for publication as a **robot deployment development preview**.

The two deployment manifests pass the robot catalog's metadata and artwork rules, and their referenced package directories and Soma capability bindings resolve. This is not full robot acceptance or certification that every bundled provider meets the newest standalone-package layout rules. The remaining provider warnings are listed below.

## References and environment

- [Robot catalog and metadata](https://github.com/syswonder/robonix-book/blob/a2e45e3c0308f21074a095a536363d0c41b4940f/docs/integration-guide/package-catalog.md).
- [Package and deployment specification](https://github.com/syswonder/robonix-book/blob/a2e45e3c0308f21074a095a536363d0c41b4940f/docs/integration-guide/packaging-spec.md).
- [Robot onboarding and hardware acceptance](https://github.com/syswonder/robonix-book/blob/a2e45e3c0308f21074a095a536363d0c41b4940f/docs/integration-guide/vendor-onboarding.md).
- [Catalog validator](https://github.com/syswonder/robonix-package-catalog/blob/572a239a1c6f7023035109b33761210e2b800d6a/scripts/build_catalog.py): its metadata, transport, artwork and layout functions were run on the local files.
- Local CLI: `rbnx 1.1.0-beta.1`; registered Robonix source commit: `f1375ff38ec6e024dcfb5d9b2ff4ff76f496166d`; Python 3.11.15, Linux x86_64. Current upstream `dev` was `35bcb8c08dd06c4633aeee6d5f0f3a511a8be14d`. Code generation and Soma smoke tests used the installed runtime, not a newly built copy of that upstream commit.

## Results

| Check                                | Result                                                                                                                                                                       |
| ------------------------------------ | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Repository name and catalog identity | `robot-cyanroot-nianzhu_1y` and `robonix.robot.cyanroot.nianzhu_1y`                                                                                                          |
| Both robot manifests                 | All six catalog fields present and valid; `manifestVersion: 1`                                                                                                               |
| Deployment dependencies              | 10 uniquely named providers per variant; exactly one source per provider; local/source manifests exist; all three remote repositories are cataloged and have `main` branches |
| Soma bindings                        | Every exported provider and capability exists in the selected package manifest; every referenced URDF link exists                                                            |
| URDF structural check                | XML parses; one connected tree, 8 links and 7 joints; root is `base_link`                                                                                                    |
| Six bundled package manifests        | `rbnx validate` passes; catalog metadata and explicit transports pass                                                                                                        |
| Contract lookup                      | Every declared contract resolves in the installed Robonix source or package-local definitions; topic contracts use ROS 2                                                     |
| Configuration                        | All six bundled packages have `config.spec`; defaults are documented, not loaded as a runtime schema                                                                         |
| Build/start scripts                  | Bash syntax checks pass; scripts have executable modes                                                                                                                       |
| Code generation                      | All six packages pass `rbnx codegen --mcp`, including generated Python import validation and both custom IDLs                                                                |
| Soma runtime smoke test              | Isolated Atlas and Soma start with each deployment manifest; `GetYaml`, `GetUrdf` and `GetFootprint` answer successfully                                                     |
| Artwork                              | `assets/promo/01.jpg`: 1600 x 1000, RGB JPEG, 65,656 bytes; official catalog checks pass                                                                                     |

Unit and fake-device test results, rerun locally:

| Package                    | Passed | Skipped |
| -------------------------- | -----: | ------: |
| `primitives/chassis_sdk`   |    186 |       0 |
| `primitives/chassis_ros2`  |    185 |       1 |
| `primitives/jetson_health` |     36 |       0 |
| `primitives/uvc_camera`    |     48 |       0 |
| `primitives/xvf3800_doa`   |     88 |       0 |
| `skills/web_search`        |     67 |       0 |
| Total                      |    610 |       1 |

Jetson health also passed 12 unittest subtests. The skipped ROS 2 test requires the chassis package to be the root of its own standalone Git repository; it does not apply to this bundled copy. Tests ran separately per package to avoid collisions between their `conftest.py` fixtures and runtime stubs.

For each package directory, the validation commands are:

```bash
rbnx validate .
PYTHONPATH=.:tests python -m pytest -q
rbnx codegen -p . --mcp --python /path/to/codegen-venv/bin/python
```

The test interpreter needs `pytest`, `pyyaml` and `grpcio`; code generation needs Robonix and its code-generation dependencies. Real builds still require the documented vendor SDK, ROS 2 and device-specific prerequisites.

## Packaging corrections

- Added explicit `grpc`, `mcp` and `ros2` transports matching provider code, plus local contract paths for speaker direction and web search.
- Added the five missing configuration specifications and executable script modes.
- Removed module-wide `pkill` stop hooks. The lifecycle Driver and `rbnx` own shutdown and process-group cleanup for each instance.
- Replaced placeholder embedded-package maintainers with this distribution's maintainer, CyanRoot. Original source commits remain recorded in the README.
- Added the Apache-2.0 license text. The owner confirmed Apache-2.0 publication of the chassis implementation; its former pending-license note was removed. Vendor SDKs are not bundled and retain their own licenses.
- Set deployment and Soma identity to Nianzhu-1Y, aligned the chassis laser frame name with the supplied URDF, and bound Speech's default speaker to `audio`.
- Added the missing build steps and runtime prerequisites to the quick start.
- Converted the existing product image to the catalog's current promo format; added ignore rules for additional environment files and generated outputs.

## Deferred work and provider warnings

The owner explicitly deferred real URDF and installation calibration. The existing model, dimensions, footprint and sensor transforms remain illustrative; they must not be interpreted as measured Nianzhu-1Y geometry. Camera optical frames and device selection must also be checked against the actual drivers.

The official validator reports `mixed_kinds` for **both** bundled chassis packages: they expose `robonix/service/map/*` and `robonix/service/navigation/*` alongside primitive contracts. This does not fail the robot entry's metadata rules. Publishing either chassis package as a new standalone package under the current layout rules requires separating the service interfaces into service packages. Their existing runtime interfaces are preserved in this development preview.

Remote dependencies track `main`, so this preview is not a reproducible hardware release. Hardware acceptance should use immutable vendor release tags and record the actual cached commits. The Orbbec dependency also declares extrinsics and snapshots marked TODO in its own manifest; the robot's Soma only exports that provider's RGB and depth interfaces.

No complete deployment build, device boot, vendor SDK compilation, real cloud-service call, measured TF/calibration, navigation or emergency-stop acceptance was performed in this review. Earlier VM results in the bundled package READMEs are upstream claims, not newly reproduced hardware evidence. The ROS 2 chassis must have a measured `nav_max_linear_mps` configured before navigation. Full supported-robot status remains pending target-device acceptance under the onboarding guide.
