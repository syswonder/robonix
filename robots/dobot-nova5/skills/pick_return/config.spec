# SPDX-License-Identifier: MulanPSL-2.0
specVersion: 1
description: Separate Nova5 pick, place and home actions with shared task state.
required: [settings]
properties:
  settings:
    type: string
    description: Required existing absolute workflow JSON path, for example /opt/nova5/settings.json. Relative resource paths resolve from that file. Missing files reject initialization; JSON contents are checked when a run starts.
