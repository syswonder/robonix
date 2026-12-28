# Sources and dependencies

The deployment adapter is imported from https://github.com/syswonder/robot-wowrobo-roboarm at 6d566584506d4b733568d5f2f381d0a7e162761d. That project credits https://github.com/AuYang261/roboarm as its starting point. Package manifests retain the source project's Apache-2.0 declarations.

LeRobot, MobileSAM and the Orbbec SDK are external dependencies. The upstream LeRobot source tree, datasets and SDK examples are excluded. The camera buffer conversion module is a local adapter using the SDK frame API and OpenCV. Follow the upstream projects' licenses when installing or redistributing their dependencies.

The YOLO checkpoint's metadata declares Ultralytics 8.3.203 and AGPL-3.0. It is an external asset and is not covered by the adapter's Apache-2.0 declaration. The MobileSAM checkpoint is from the pinned Apache-2.0 upstream checkout. Exact hashes, sources and pending Hub publication status are in config/assets.json.

The motor calibration JSON, text URDFs and three hand-eye .npy files are retained device data from the source snapshot. Recalibrate for a different physical setup.
