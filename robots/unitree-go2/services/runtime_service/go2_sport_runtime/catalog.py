# SPDX-License-Identifier: Apache-2.0
"""Describe official high-level SDK calls, without importing or invoking SDKs.

An SDK declaration is not device/firmware support or a physical acceptance.
In particular, HandStand(bool) is not a handstand-walking command.
"""
from dataclasses import asdict, dataclass
import json

if __package__:
    from . import catalog_zh as zh
else:
    import catalog_zh as zh


@dataclass(frozen=True)
class Action:
    name: str
    label: str
    sdk_method: str | None
    sdk_arguments: tuple
    note: str


def _action(name, method, arguments=()):
    label, note = zh.LABELS[name]
    return Action(name, label, method, arguments, note)


ACTIONS = (
    _action("hello", "Hello"),
    _action("stretch", "Stretch"),
    _action("dance_1", "Dance1"),
    _action("dance_2", "Dance2"),
    _action("new_year_greeting", "Scrape"),
    _action("crouch", None),
    _action("handstand", "HandStand", (True, False)),
    _action("handstand_walk", None),
)
BY_NAME = {action.name: action for action in ACTIONS}
PHYSICALLY_VERIFIED = frozenset({
    "dance_1", "dance_2", "hello", "stretch", "new_year_greeting", "crouch",
    "handstand", "handstand_walk",
})


def describe(action: Action) -> dict:
    return {
        **asdict(action),
        "sdk_declared": action.sdk_method is not None,
        "firmware_verified": action.name in PHYSICALLY_VERIFIED,
        "physical_tested": action.name in PHYSICALLY_VERIFIED,
        "physical_plan_prepared": False,
        "backend": "existing_go2_chassis_daemon",
        "operator_reported_manual_support": action.name in {
            "dance_1", "dance_2", "new_year_greeting", "handstand", "handstand_walk",
        },
        "manual_support_scope": zh.MANUAL_SUPPORT.get(action.name, ""),
    }


def catalog() -> dict:
    return {
        "schema_version": 1,
        "scope": "unitree_go2_named_sport_actions",
        "physical_validation_complete": True,
        "validation_scope": "Operator-observed eight-action Client voice sequence on one Go2 EDU; confirmed 2026-09-28. Other robots and firmware need their own acceptance.",
        "actions": [describe(action) for action in ACTIONS],
    }


def preview(name: str) -> dict:
    # No fuzzy matching or free-form method dispatch in a motion-facing API.
    if not isinstance(name, str) or name not in BY_NAME:
        return {"known": False, "physical_plan_prepared": False,
                "reason": "unknown_action"}
    return {"known": True, **describe(BY_NAME[name])}


def dumps(value: dict) -> str:
    return json.dumps(value, ensure_ascii=False, allow_nan=False)


if __name__ == "__main__":
    print(dumps(catalog()))
