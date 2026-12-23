# Unitree Go2 dependencies

[The deployment notice](NOTICE) identifies the license for the URDF, mesh files and SDK runtime. The Unitree ROS 2 message sources and SDK are external checkouts at the revisions listed in [unitree.sh](scripts/unitree.sh). The binary distributions built by the camera and chassis scripts include upstream notices under `share/licenses/unitree_sdk2/`.

## Optional indoor profile

The core, robot description, audio bridge, mapping and navigation come from the Robonix checkout. [Source pins](deploy/indoor/sources.json) identify the remaining external trees. The [diffs](deploy/indoor/patches/) include Go2 changes from 2026-12-22 and the monorepo path updates. Setup applies them to private copies and retains the upstream files and notices there.

| Source | Local change | Upstream notice |
|---|---|---|
| syswonder/robonix | CLI, Atlas, Soma, Liaison, Vitals and IDL tools. Private through-poses contract and local voice profile | MulanPSL-2.0, upstream LICENSE |
| Robonix robot description | Build the host lifecycle and use Cyclone DDS | Package manifest and source headers |
| syswonder/robonix-client | Optional unmodified desktop UI downloaded at setup | Upstream source tree and contribution guidelines. No Client code or assets bundled here |
| syswonder/primitive-audio-client-bridge-rbnx | Optional unmodified audio provider | MulanPSL-2.0, package manifest |
| syswonder/service-map-rbnx | Host lifecycle, localization, web view and scan input | MulanPSL-2.0, package manifest and file headers |
| syswonder/service-navigation-rbnx | Native executor shutdown, staged Go2 idle handling and shared through-poses execution | Apache-2.0, package manifest |
| syswonder/service-pcld2lscan-rbnx | Converter lifecycle integration | Apache-2.0, package manifest |
| SteveMacenski/slam_toolbox | Rotation admission and local continuation matches | Upstream LICENSE (LGPL 2.1) and individual notices. Mapper.cpp carries the SRI International 2010 LGPL 3.0-or-later notice. slam_toolbox_common.cpp retains notices from Simbe Robotics and Samsung Research America and its original license header. |
