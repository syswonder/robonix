specVersion: 1
description: >-
  Vision model used to judge camera images. The camera is
  chosen per Executor verification rule (verifier_args.camera_provider_id),
  not here.

properties:
  vlm:
    type: object
    description: >-
      Local Jev uses a model directory. For remote inference, a complete block (base_url, api_key and model)
      is explicit and wins over the deployment catalog. A block with only
      model selects that catalog id, whose protocol must match mode. Omit the
      block to resolve a catalog vision target with the protocol selected by
      mode. Without either, startup fails.
    properties:
      backend:
        type: string
        enum: [remote, local]
        description: >-
          Defaults to remote. Local requires Jev mode and a BF16-capable NVIDIA GPU.
          It never calls the catalog or a remote model.
      optimization:
        type: string
        enum: [auto, none, orin]
        description: >-
          Local Jev only. The default auto uses the Orin kernels when available
          and native PyTorch otherwise. Use none for native PyTorch or orin
          to require the Jetson Orin kernels.
      model_path:
        type: string
        description: >-
          Optional absolute SingVL checkpoint directory for local Jev.
          Defaults to ~/.cache/robonix/singvl-s1-4b.
      mode:
        type: string
        enum: [vlm, jev]
        description: >-
          Defaults to vlm. vlm uses a chat-shaped request over
          openai-responses, openai-chat, anthropic-messages or
          gemini-generate-content, preferring Responses for the same
          provider/model/endpoint and then ranking by latency/price. Remote jev uses
          OpenRouter Decisions (openrouter-decisions). A catalog id must match
          the mode.
      base_url:
        type: string
        description: >-
          API base URL for an explicit block. Must use http or https and
          have a host, with no user credentials, query or fragment. An explicit
          block speaks openai-chat in vlm mode and appends /chat/completions;
          jev appends /decisions. A catalog entry supplies its own protocol
          path and auth header.
      api_key:
        type: string
        description: >-
          API credential for an explicit block, sent as a Bearer token. Catalog
          entries use their protocol's auth header.
        x-secret: true
      model:
        type: string
        description: >-
          Use inclusionAI/SingVL_S1_4B for local Jev. For remote inference,
          specify the endpoint model ID or a catalog id matching the mode.
