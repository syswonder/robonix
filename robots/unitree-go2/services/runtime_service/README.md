# Unitree Go2 sport runtime

`robonix.service.unitree.go2.sport_runtime` is a separate Service package bundled in the same checkout as the seven Go2 Skills. It owns the existing ActionManager and Go2 SDK daemon; its only public contracts are the service lifecycle, execute, status and cancel interfaces. It exposes no MCP tools.

Run from `robots/unitree-go2`.

```bash
rbnx validate services/runtime_service
bash services/runtime_service/build.sh
```

The [deployment example](../../skills/go2_sport_actions/examples/seven-skills.yaml) starts this service once and the seven Skill processes independently. Configuration and action timing are unchanged. `backend: catalog` is motion-disabled; `external` or `managed` uses the existing operator-approved daemon setup. Merely starting the service sends no action.

Client IDL copies in the action package must match this package; regression tests check that equality and real loopback gRPC calls with a motion-disabled backend. This package can be built independently without the action package's Python modules.

See the [Go2 notice](../../NOTICE) for the Apache-2.0 attribution.
