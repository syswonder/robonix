# memgraph — Scribe Mem structured memory service

Memgraph is Robonix's **structured CKG memory system** (formerly Scribe Mem): it consumes `LogRecord` entries from Scribe Log and builds a causal knowledge graph (CKG) with tag-indexed, vector-searchable memory nodes.

Provides the `robonix/service/memory/` namespace for Pilot long-term memory.

## Capability surface

| Contract                               | Behaviour                                          |
| -------------------------------------- | -------------------------------------------------- |
| `robonix/service/memory/remember`      | Write a MemoryNode (tag → vector → graph)          |
| `robonix/service/memory/hybrid_search` | Tag filter → BM25+Embedding hybrid → causal filter |
| `robonix/service/memory/promote`       | Promote short-term → long-term nodes               |

## Architecture

```
LogRecord ──[remember]──► MemoryNode
                              ├── TagIndex (inverted, O(1) filter)
                              ├── VectorStore (all-MiniLM-L6-v2 d=384, BM25+Cosine)
                              └── GraphStore (JSON persistence, causal edges)
```

## Run standalone

```sh
cd services/memory
PYTHONPATH=. python3 -c "
import asyncio
from memory_service.service import MemoryService
svc = MemoryService()
asyncio.run(svc.init())
print(f'Nodes: {svc.graph.count()}')
"
```

## Deployment configuration

Add the memory service to your robot deployment manifest (`robonix_manifest.yaml`). As documented in [`config.spec`](config.spec), `services/memory` ignores instance `config:` keys and reads runtime settings from `env:`:

```yaml
service:
  - name: memory
    path: ${ROBONIX_SOURCE_PATH}/services/memory
    env:
      AGENT_MEMORY_DIR: ${ROBONIX_SOURCE_PATH}/services/memory/memory
      MEMGRAPH_KEEP_DATA: "false"
      MEMGRAPH_ENABLE_EMBEDDING: "false"
```

## Configuration

- `ROBONIX_LLM_CATALOG` — optional model catalog. Search requires `json_object`; image observation requires `vision`. Search takes `MEMGRAPH_LLM_BASE_URL` or `VLM_BASE_URL` as its explicit endpoint and observation takes `VLM_BASE_URL`; without one the catalog supplies endpoint, key, model and protocol (chat-shaped protocols are ranked, preferring Responses for the same provider/model/endpoint, so a Responses, Anthropic or Gemini entry works too). Explicit endpoints speak `openai-chat`. A catalog that is used is validated at startup, before the HTTP hook opens, and again during initialization; an explicit endpoint is not validated against the catalog. The package hook uses the [catalog launcher](../../pylib/robonix-api/robonix_api/llm/README.md#deployment) to restrict inherited environment variables.
- `EMBEDDING_MODEL_PATH` — path to all-MiniLM-L6-v2 model directory (optional; otherwise sentence-transformers uses its standard model cache)
- Spatial records containing objects must provide their actual coordinate frame in `origin`; missing origins are rejected rather than labelled `world`.
- Falls back to deterministic hash embeddings when model unavailable

## Status

Phase 1 — core remember + search + compact. Ready for Demo 1 (object spatiotemporal backtracking) and Demo 2 (task history backtracking).
