// SPDX-License-Identifier: MulanPSL-2.0
//! The structured reply schema shared by every protocol adapter.

use serde_json::Value;

/// The RTDL envelope as a JSON schema.
///
/// Deliberately not `strict`. Strict structured output requires every object in
/// the schema to close with `additionalProperties: false`, and an RTDL `do`
/// node's `args` is open by construction: its keys come from the called
/// capability's own contract, which differs per capability. Closing it would
/// mean flattening `args` into a JSON string, which is the opaque-blob shape
/// that costs a contract its type surface. The schema therefore guides the
/// model; admission stays with Pilot's own validator, which resolves every call
/// against the catalog before a plan is dispatched.
pub(super) fn rtdl_envelope_schema() -> Value {
    let node = serde_json::json!({
        "type": "object",
        "properties": {
            "op": {"type": "string", "enum": ["sequence", "parallel", "do", "if", "repeat", "while"]},
            "op_id": {"type": "integer"},
            "description": {"type": "string"},
            "cap": {"type": "string"},
            "args": {"type": "object"},
            "bind": {"type": "string", "minLength": 1},
            "condition": {"type": ["object", "boolean"]},
            "then": {"$ref": "#/$defs/node"},
            "else": {"$ref": "#/$defs/node"},
            "body": {"$ref": "#/$defs/node"},
            "count": {"type": "integer", "minimum": 0, "maximum": 10000},
            "max_iterations": {"type": "integer", "minimum": 1, "maximum": 10000},
            "children": {"type": "array", "items": {"$ref": "#/$defs/node"}},
        },
        "required": ["op", "op_id", "description"],
    });
    // A plan-control meta op replaces the whole tree rather than sitting inside
    // one, and carries none of a node's fields. Leaving it out of the schema
    // would tell the model that cancelling a running plan is malformed.
    //
    // One alternative per op, requiring exactly the fields `parse_meta_plan_op`
    // requires: a schema that asks for less than the parser wants steers a
    // guided model into rejected rounds.
    //
    // `anyOf`, not `oneOf`. Each alternative pins `op` to a one-value enum, so
    // at most one can match and the two keywords accept the same set — but
    // `anyOf` is the one structured-output backends implement (the outer `rtdl`
    // alternative already uses it). On vLLM `oneOf` only worked because
    // xgrammar reads it as `anyOf`. Adding an alternative that does not pin
    // `op` would break the equivalence, and with it this reasoning.
    //
    // An identifier is the same identifier whether JSON spells it 1 or "1", and
    // the parser stringifies either form.
    let identifier = || serde_json::json!({"type": ["string", "integer"]});
    let meta = serde_json::json!({
        "anyOf": [
            {
                "type": "object",
                "properties": {
                    "op": {"type": "string", "enum": ["cancel_plan"]},
                    "plan_id": identifier(),
                    "wait_ms": {"type": "integer"},
                },
                "required": ["op", "plan_id"],
            },
            {
                "type": "object",
                "properties": {
                    "op": {"type": "string", "enum": ["cancel_all"]},
                    "wait_ms": {"type": "integer"},
                },
                "required": ["op"],
            },
        ],
    });
    // Properties in the order a reply should give them, which `preserve_order`
    // keeps on the wire: what dispatch needs (`message_updates`,
    // `rtdl_parent_task_id`) before `rtdl`, so a streaming planner knows a tree's
    // task when the tree starts,
    // and `task_updates`, which need to know what was dispatched, after it.
    // No goal is copied from the user: Pilot keeps the user's words, and
    // `goal` is the model's own statement, so it has no length cap to match.
    let task_ref = || serde_json::json!({"type": ["string", "integer"]});
    serde_json::json!({
        "type": "object",
        "properties": {
            "content": {"type": "string"},
            "message_updates": {
                "type": "array",
                "items": {
                    "type": "object",
                    "properties": {"message_id": identifier(), "parent_task_id": task_ref()},
                    "required": ["message_id", "parent_task_id"],
                },
            },
            "rtdl_parent_task_id": {"type": ["string", "integer", "null"]},
            "rtdl_description": {"type": "string"},
            "rtdl": {"anyOf": [{"$ref": "#/$defs/node"}, {"$ref": "#/$defs/meta"}]},
            "task_updates": {
                "type": "array",
                "items": {
                    "type": "object",
                    "properties": {
                        "task_id": task_ref(),
                        "goal": {"type": "string"},
                        "success_criterion": {"type": "string"},
                        "status": {"type": "string", "enum": ["in_progress", "done", "failed", "superseded"]},
                        "status_reason": {"type": "string"},
                    },
                    "required": ["task_id"],
                },
            },
        },
        "required": ["content", "message_updates", "rtdl_parent_task_id", "rtdl_description", "rtdl", "task_updates"],
        "$defs": {"node": node, "meta": meta},
    })
}
