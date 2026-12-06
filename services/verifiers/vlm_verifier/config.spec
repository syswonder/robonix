specVersion: 1
description: >-
  Vision model used to judge camera images. The camera is
  chosen per Executor verification rule (verifier_args.camera_provider_id),
  not here.

properties:
  vlm:
    type: object
    description: >-
      Optional model endpoint. A complete block (base_url, api_key and model)
      is explicit and wins over the deployment catalog. A block with only
      model selects that catalog id, whose protocol must match mode. Omit the
      block to resolve a catalog vision target with the protocol selected by
      mode. Without either, startup fails.
    properties:
      mode:
        type: string
        enum: [vlm, jev]
        description: >-
          Defaults to vlm. vlm uses the openai-chat protocol; jev uses
          OpenRouter Decisions (the openrouter-decisions protocol). With no
          endpoint fields, mode selects the catalog protocol.
      base_url:
        type: string
        description: >-
          API base URL for the selected mode. Must use http or https and
          have a host, with no user credentials, query or fragment. The service
          appends /chat/completions or /decisions based on the mode.
      api_key:
        type: string
        description: API credential, sent as a Bearer token.
        x-secret: true
      model:
        type: string
        description: >-
          Model ID that accepts image_url data URIs, or a catalog id when
          base_url is omitted. A catalog entry's protocol must match mode.
