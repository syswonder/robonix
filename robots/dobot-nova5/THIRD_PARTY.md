# Dobot Nova5 third-party notices

## Robot model

The arm links and joints in [nova5_base.urdf](model/nova5_base.urdf) and the seven Dobot meshes come from [Dobot-Arm/DOBOT_6Axis_ROS2_V4 at 7807ef8](https://github.com/Dobot-Arm/DOBOT_6Axis_ROS2_V4/tree/7807ef8fb31e8f86a76cd474a4a9cddffef6eca9). The [source deployment](https://github.com/syswonder/robot-dobot-nova5/tree/be2fddd735e0d9d1a17785cc11921e2697185982/model) supplies the Nova5 mounting frames and the original white adapter. The URDF combines MIT and MulanPSL-2.0 material.

We corrected the adapter mesh and its URDF collision shapes using measurements of this installation. The plate measures 115 mm from the round tip to the outer edge, with the mounting line 103 mm from the tip. Moving the crossbar 24 mm toward the flange preserves the 32 mm end radius, 160 mm width and 9 mm thickness. The archive contains no gripper or camera meshes.

In `dobot-nova5-meshes-v1.zip`, the MIT notice below covers `meshes/nova5/base_link.STL` and `meshes/nova5/Link1.STL` through `Link6.STL`. The archive includes it as `meshes/nova5/LICENSE`. The white adapter mesh `meshes/white_adapter.stl` uses [MulanPSL-2.0](../../LICENSE). The archive includes that license at its root. Retain both notices when redistributing the bundle.

```text
MIT License

Copyright (c) 2026 Dobot

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

## Runtime dependencies

The [nova5-support](https://github.com/mikequ95/nova5-support) repository maintains calibration, geometry, motion feedback and PGI support under MulanPSL-2.0. The [checkout script](../../primitives/_shared/checkout_support.sh) pins Git tag `v0.3.0` and its tree. The wheel includes the license.

The arm installs the [Dobot V4 Python SDK](https://github.com/Dobot-Arm/TCP-IP-Python-V4/tree/55ec1ec82201aaf2e6d54aa47b6272bbaa14c815) at commit `55ec1ec82201aaf2e6d54aa47b6272bbaa14c815` (MIT).

The Dobot and Orbbec SDKs are external dependencies. Neither SDK is bundled in the `nova5-support` wheel or the mesh archive. Retain upstream notices when redistributing dependencies.

### Orbbec Gemini 336L wrist camera

The [wrist camera](primitives/wrist_camera/pyproject.toml) depends on `nova5-support[camera]`. The [camera extra in v0.3.0](https://github.com/mikequ95/nova5-support/blob/v0.3.0/pyproject.toml#L25) pins [`pyorbbecsdk2==2.1.3` from PyPI](https://pypi.org/project/pyorbbecsdk2/2.1.3/). The wheel bundles [Orbbec SDK v2.10.6](https://github.com/orbbec/pyorbbecsdk/releases/tag/v2.1.3).

The [Python bindings](https://github.com/orbbec/pyorbbecsdk/blob/v2.1.3/LICENSE) use Apache-2.0. The [native SDK core](https://github.com/orbbec/pyorbbecsdk/blob/v2.1.3/sdk/LICENSE.txt#L1-L25) uses MIT. The [third-party libraries](https://github.com/orbbec/pyorbbecsdk/blob/v2.1.3/sdk/licenses/THIRD_PARTY_LICENSES.md) retain their own licenses.

The PyPI wheel includes [proprietary binary extensions](https://github.com/orbbec/pyorbbecsdk/blob/v2.1.3/sdk/LICENSE.txt#L27-L56) under `pyorbbecsdk/extensions/`. Orbbec licenses them for use with genuine Orbbec hardware and restricts modification and reverse engineering.

You may redistribute the extensions only as part of your software or product, where they cannot be its primary value. Preserve the copyright, permission and proprietary notices and include the license agreement or equally protective terms. See sections 2, 4, 5 and 7 of the [Orbbec SDK v2.10.6 end user license agreement](https://github.com/orbbec/OrbbecSDK_v2/blob/v2.10.6/End%20User%20License%20Agreement.txt).
