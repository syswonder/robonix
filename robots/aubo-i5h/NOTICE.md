# Sources and licenses

- Deployment files: MulanPSL-2.0, covered by the monorepo root LICENSE. The arm primitive is the shared driver in ../../primitives/arm/aubo_arcs, also under MulanPSL-2.0. The source deployment previously referenced https://github.com/syswonder/primitive-aubo-i5h-arm-rbnx.
- skills/wave/: derived from the colleague-provided AUBO Robonix wave package, with feedback freshness, completion and timeout handling changes. The original package declares Apache-2.0; its full license is retained in skills/wave/LICENSE.
- model/aubo_i5H.urdf and the external mesh archive: derived from https://github.com/AuboRobot/aubo_description. Upstream package version 1.3.3 names Allen Liu (liug@our-robotics.com) as author and declares BSD in package.xml, without identifying a BSD variant. No different asset license is asserted here. The calibrated URDF keeps this robot's joint origins, limits and TCP, removes the vendor world joint and uses relative mesh paths. The mesh archive contains the source deployment's mesh files.
- Robonix and pyaubo_sdk are external dependencies. The SDK and upstream description repository are not bundled.
