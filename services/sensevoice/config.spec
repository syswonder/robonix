specVersion: 1
description: >-
  Model location and torch device for the SenseVoice ASR service. Each key
  takes priority over its environment fallback when the service initializes.

properties:
  model:
    type: string
    description: >-
      SenseVoice model directory or ModelScope ID. Empty uses the model
      staged by the build at rbnx-build/models/SenseVoiceSmall, falling back
      to iic/SenseVoiceSmall. Environment fallback: SENSEVOICE_MODEL.
    default: ""

  device:
    type: string
    description: >-
      Torch device passed to FunASR, for example cpu or cuda. Environment
      fallback: SENSEVOICE_DEVICE.
    default: cpu
