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
          Defaults to vlm. vlm uses a chat-shaped request over
          openai-responses, openai-chat, anthropic-messages or
          gemini-generate-content, preferring Responses for the same
          provider/model/endpoint and then ranking by latency/price. jev uses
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
          Model ID that accepts image_url data URIs, or a catalog id when
          base_url is omitted. A catalog entry's protocol must match mode.
