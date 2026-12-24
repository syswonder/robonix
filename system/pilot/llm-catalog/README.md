# robonix-llm-catalog

Rust counterpart of `pylib/robonix-api/robonix_api/llm`: load a feature catalog, resolve a set of requirements to model endpoints, and connect directly. The crate does not proxy traffic, track health or manage keys.

```rust
use robonix_llm_catalog::{
    ModelCatalog, Requirements, api_key_for, resolve_from_env,
};

let catalog = ModelCatalog::load("catalog.example.yaml".as_ref())?;
catalog.model("deepseek/flash")?; // lookup by id
let targets = catalog.resolve(&Requirements {
    features: vec!["vision".into(), "tools".into()],
    ..Requirements::default()
});
let target = &targets[0];

// Deployment entry point: None when ROBONIX_LLM_CATALOG is unset.
if let Some(target) = resolve_from_env(&Requirements::default())? {
    let key = api_key_for(&target);
}
```

The API mirrors `robonix_api.llm`: load, model lookup, resolve, env helper and key helper. Matching models are ordered by latency, then combined token price, then id. All requested features must be supported, the model's `protocol` must equal `Requirements::protocol` (default `openai-chat`), and a model's `context` must fit `input_tokens + max_output_tokens`. The accepted protocols are `openai-chat`, `openai-responses`, `anthropic-messages`, `gemini-generate-content` and `openrouter-decisions`; a load rejects any other value so a typo cannot silently make an entry unreachable.

`resolve_across` and `rank_candidates` are the multi-protocol ranking used by Pilot and the Python services. They keep one target per `(provider, model, base_url)`, where the protocol listed first wins within a group, so the same model/endpoint publishes as Responses before Chat. The remaining groups are ranked by latency, combined token price, then id; a faster local Chat model therefore still beats a slower cloud Responses model. Callers filter credentials before ranking, so a same-model Chat entry can back up a Responses entry whose key is missing. The VLM Verifier's jev mode uses `openrouter-decisions`. `Requirements::from_env` reads comma-separated `ROBONIX_LLM_FEATURES` and leaves the protocol at `openai-chat`.

Omit `api_key_env` for keyless endpoints. When set, it must match `[A-Za-z_][A-Za-z0-9_]*` so launchers can forward it as an environment variable. Both loaders trim endpoint identifiers and reject non-finite prices/latency and non-integer or out-of-range context sizes. Shared validation cases cover these rules alongside the resolver cases.

The shared cases in `pylib/robonix-api/robonix_api/llm/contract/resolve_cases.json` are run by both this crate and the Python package:

```bash
cargo test -p robonix-llm-catalog
cargo run -p robonix-llm-catalog --example resolve -- \
  pylib/robonix-api/robonix_api/llm/catalog.example.yaml vision,tools
```
