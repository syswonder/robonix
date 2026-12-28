# Three-class fastener OBB model

Classes: `orange_head` / `orange_bolt` / `yellow_bolt`.

Input: RGB float32 NCHW, recommended size768, dynamic export. Raw Ultralytics OBB output, no built-in NMS. `best.onnx` is the final deployment artifact; `.pt` checkpoints are optional local training files and remain ignored by Git.

Runtime and backend selection: [vision configuration](../../../docs/VISION_BACKENDS-zh.md). The owner supplied this trained model; training data is not included in this deployment. Hash and class metadata: model-info.json.

Small-sample prototype for this workcell. One held-out new arrangement passed detection checks across 8 temporal frames with the fixed model; this is limited evidence and does not establish general accuracy. No robot movement was performed for model training or integration checks.
