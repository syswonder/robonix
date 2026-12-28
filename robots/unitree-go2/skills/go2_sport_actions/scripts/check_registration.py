# SPDX-License-Identifier: Apache-2.0
"""Read Atlas only. Never activate providers or call motion endpoints."""
from robonix_api import ATLAS, LifecycleState
from go2_sport_actions.skills import DEFINITIONS, RUNTIME_ID, RUNTIME_NAMESPACE


def check_provider(provider, namespace, states):
    if provider.state not in states:
        raise RuntimeError(f"{provider.id}: unexpected state {provider.state.name}")
    expected = {f"{namespace}/{leaf}" for leaf in ("execute", "status", "cancel")}
    contracts = {c.contract_id for c in provider.capabilities}
    if contracts != expected | {"robonix/lifecycle/driver"}:
        raise RuntimeError(f"{provider.id}: unexpected contracts {sorted(contracts)}")
    print(provider.id, provider.state.name, "shared driver: PASS")


# Skills finish initialization before the executor activates them on demand.
for definition in DEFINITIONS:
    skill, = ATLAS.query_skills(id=definition["provider_id"])
    check_provider(skill, definition["namespace"], {LifecycleState.INACTIVE, LifecycleState.ACTIVE})

runtime, = ATLAS.query_services(id=RUNTIME_ID)
check_provider(runtime, RUNTIME_NAMESPACE, {LifecycleState.ACTIVE})
if ATLAS.find_capability(provider_id=RUNTIME_ID, transport="mcp"):
    raise RuntimeError(f"{RUNTIME_ID}: private runtime exposed over MCP")
if len(ATLAS.find_capability(provider_id=RUNTIME_ID, transport="grpc")) != 4:
    raise RuntimeError(f"{RUNTIME_ID}: expected the driver and three runtime RPCs")
print("seven Skills + shared Service: PASS (read-only)")
