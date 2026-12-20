# robonix-codegen

`robonix-codegen` turns Robonix contracts (TOML) + ROS-style IDL (`.msg` / `.srv`) into language-specific stubs that components can import directly. It runs as a library inside the Rust build (via the `build.rs` of atlas / executor / liaison / pilot / rbnx) and as a CLI that packages call from their own `scripts/build.sh`.

## What it generates

| Output                                                        | When                                | Where                                         |
| ------------------------------------------------------------- | ----------------------------------- | --------------------------------------------- |
| `*.proto` + tonic Rust stubs                                  | Inside each Rust crate's `build.rs` | `OUT_DIR`                                     |
| `contract_proto_modules.rs` (PB modules and Channel bindings) | Contract proto generation           | Proto output directory                        |
| `proto_gen/*_pb2.py` + `*_pb2_grpc.py`                        | Python `rbnx codegen`               | `<pkg>/rbnx-build/codegen/proto_gen/`         |
| `robonix_mcp_types/<pkg>_mcp.py`                              | `rbnx codegen --mcp`                | `<pkg>/rbnx-build/codegen/robonix_mcp_types/` |

The library API (`robonix_codegen::codegen::{msg_parser, contract_gen, proto_gen}`) is what Rust callers use; the CLI is what Python packages use via `rbnx codegen` (which wraps this binary).

If two contract IDs generate the same protobuf service name, codegen reports both IDs and stops before writing `robonix_contracts.proto`. All services share the `robonix.contracts` package, even across IDL packages.

For a server-streaming RPC, a request with a single named message field uses that message directly. Other request shapes use the generated service request message, including requests with one primitive field.

Contract reference generation also records `[contract].llm_callable` as whether Pilot may show implementations to its planning model. The field defaults to `true` and does not alter generated transport stubs.

Each generated MCP module includes `_SRV_TYPES`, mapping its IDL service names to the generated request and response classes. The Python Atlas client uses this table with `ContractDescriptor.io_srv_type` for `connect_channel` calls. Existing message classes and their serialization methods keep their names. Regenerate with `rbnx codegen -p <package> --mcp` when adopting the new entry point.

## Build

From the repo root:

```sh
cargo build -p robonix-codegen
```

Installed to `~/.cargo/bin/robonix-codegen` by `make install`.

## Usage

Most users don't invoke `robonix-codegen` directly — they call `rbnx codegen` from inside a package directory. The wrapper reads the package's `package_manifest.yaml`, finds the contract files referenced under `capabilities/`, and runs codegen with the right input/output paths.

Direct invocation:

```sh
robonix-codegen --lang proto \
    -I <repo>/capabilities/lib \
    --contracts <repo>/capabilities --contracts <pkg>/capabilities \
    -o <pkg>/rbnx-build/codegen/proto_gen
```

`--lang` selects the output: `proto` (default; gRPC stubs and `robonix_contracts.proto`), `mcp` (Python typed-input helpers for MCP servers), `ros2` (a colcon overlay of the ROS interface packages), or `docs` (the mdBook reference pages). `-I` may be repeated. `rbnx codegen --mcp` runs a second pass with `--lang mcp -o <pkg>/rbnx-build/codegen/robonix_mcp_types`.
