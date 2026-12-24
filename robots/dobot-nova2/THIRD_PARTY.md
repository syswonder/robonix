# Third-party components

Dobot V3 and V4 SDK modules are fetched from official, pinned upstream commits by `primitives/nova2_arm/scripts/fetch_sdk.py`. The script verifies their SHA-256 values before installing them under ignored `rbnx-build/sdk`. It removes the V3 SDK optional GUI import for headless operation. The MIT notices are retained under `primitives/nova2_arm/licenses/` and copied alongside the downloaded modules.

The Nova2 URDF and meshes retain their notice in `model/LICENSE`. Binary meshes and the owner-supplied detector weights are downloaded from Hub using `assets.lock.json`. The TG-9801 adapter retains its contract and Windows serial notices in `primitives/tg9801_gripper/LICENSE-CONTRACTS-zh.txt` and `LICENSE-WINDOWS-SERIAL-zh.txt` in that directory. See [the original notices](THIRD_PARTY-zh.md) for additional attribution.
