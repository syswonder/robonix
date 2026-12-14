// SPDX-License-Identifier: MulanPSL-2.0
// Author: wheatfox <wheatfox17@icloud.com>

use anyhow::Result;
use robonix_atlas::client::AtlasClient;
use robonix_atlas::pb as atlas_pb;
use robonix_scribe::warn;
use std::collections::HashSet;

/// LLM-facing tool name = `<area>_<leaf>` of a contract_id, where
/// `<area>` is the segment immediately before the leaf.
/// Examples:
///   `robonix/primitive/camera/snapshot`        → `camera_snapshot`
///   `robonix/primitive/lidar/snapshot`         → `lidar_snapshot`
///   `robonix/primitive/chassis/move`           → `chassis_move`
///   `robonix/service/memory/search`             → `memory_search`
///   `robonix/service/navigation/navigate`      → `navigation_navigate`
///
/// Plain leaf-only used to be enough but multiple providers share leaves
/// (`snapshot` on camera AND lidar). The OpenAI tool-list collapses
/// duplicates and the LLM picks the wrong one. Prefixing with the
/// area segment disambiguates while staying short and human-readable.
///
/// Executor still routes via the *full* `contract_id` (the leaf is
/// the MCP-server-side tool name, which is unique within a single
/// driver's FastMCP server). This function only renames at the
/// LLM-↔-pilot boundary.
pub fn llm_name(contract_id: &str) -> String {
    let mut segs = contract_id.rsplit('/');
    let leaf = segs.next().unwrap_or(contract_id);
    let area = segs.next().unwrap_or("");
    if area.is_empty() {
        leaf.to_string()
    } else {
        format!("{area}_{leaf}")
    }
}

/// One row per provider that registered a CAPABILITY.md, summarised for the
/// LLM-facing "## Capability docs" history update. We expose
/// the `provider_id` (what the LLM passes to `read_capability_doc`), the
/// package `kind` (from atlas's authoritative `CapabilityProvider.kind`, so
/// skills can be flagged read-first), and a one-line `description` lifted from
/// the CAPABILITY.md frontmatter — enough for the model to judge relevance
/// without reading the full manual. The internal `namespace` and any
/// filesystem path are deliberately NOT exposed.
pub struct CapDoc {
    pub provider_id: String,
    pub kind: String,
    pub description: String,
}

/// Pull `description` from a CAPABILITY.md or SKILL.md YAML frontmatter block.
///
/// The package-level frontmatter is a leading `---` … `---` fence with a single
/// `description:` key, which may span lines (see the CAPABILITY.md format spec). The
/// provider *kind* is deliberately NOT read here — it comes from atlas's
/// authoritative `CapabilityProvider.kind` (set at registration via
/// `Primitive`/`Service`/`Skill`), so the hand-written markdown can never drift
/// from it. Returns an empty string when there is no frontmatter or no
/// `description:` key, which is non-fatal: the provider still appears in the
/// index, just without a one-line description until its CAPABILITY.md is updated.
fn parse_description(md: &str) -> String {
    let Some((yaml, _)) = md
        .trim_start()
        .strip_prefix("---")
        .and_then(|rest| rest.split_once("\n---"))
    else {
        return String::new();
    };
    let text = match serde_yaml::from_str::<serde_yaml::Value>(yaml) {
        Ok(front) => front
            .get("description")
            .and_then(|value| value.as_str())
            .map(str::to_string),
        // An unquoted `: ` in a one-line description is not valid YAML.
        Err(_) => yaml
            .lines()
            .find_map(|line| line.trim().strip_prefix("description:"))
            .map(|value| value.trim().trim_matches('"').to_string()),
    };
    text.unwrap_or_default()
        .split_whitespace()
        .collect::<Vec<_>>()
        .join(" ")
}

/// Map atlas's `CapabilityProvider.kind` enum to the lowercase label the prompt
/// uses. Atlas is the source of truth for a provider's kind.
fn kind_label(kind: i32) -> String {
    match atlas_pb::Kind::try_from(kind) {
        Ok(atlas_pb::Kind::Primitive) => "primitive",
        Ok(atlas_pb::Kind::Service) => "service",
        Ok(atlas_pb::Kind::Skill) => "skill",
        _ => "",
    }
    .to_string()
}

/// Returns a `CapDoc` per provider that registered non-empty CAPABILITY.md
/// *content*. Pilot lists these in planning history and instructs the LLM to
/// pull the full text on demand via the `read_capability_doc` builtin.
pub async fn cap_md_index(atlas: &mut AtlasClient) -> Result<Vec<CapDoc>> {
    let providers = atlas
        .query_capabilities("", "", atlas_pb::Transport::Unspecified)
        .await?;
    let mut out = Vec::new();
    for provider in providers {
        if provider.capability_md.trim().is_empty() {
            continue;
        }
        let kind = kind_label(provider.kind);
        let description = parse_description(&provider.capability_md);
        out.push(CapDoc {
            provider_id: provider.id,
            kind,
            description,
        });
    }
    Ok(out)
}

/// Query atlas for every MCP-transport capability. Returns one
/// `(provider_id, Capability)` pair per usable MCP contract; callers
/// pull description + input_schema_json out of `params.kind` themselves.
/// Capabilities with missing or non-MCP params are dropped with a warning.
pub async fn discover(atlas: &mut AtlasClient) -> Result<Vec<(String, atlas_pb::Capability)>> {
    let providers = atlas
        .query_capabilities("", "", atlas_pb::Transport::Mcp)
        .await?;

    let mut out = Vec::new();
    for provider in providers {
        for cap in provider.capabilities {
            if cap.transport != atlas_pb::Transport::Mcp as i32 {
                continue;
            }
            // Sanity: an MCP capability without McpParams is malformed —
            // skip rather than feed garbage to the LLM.
            let has_mcp = matches!(
                cap.params.as_ref().and_then(|p| p.kind.as_ref()),
                Some(atlas_pb::transport_params::Kind::Mcp(_))
            );
            if !has_mcp {
                warn!(
                    "[pilot/discovery] provider='{}' contract='{}' has no MCP params; skipping",
                    provider.id, cap.contract_id
                );
                continue;
            }
            out.push((provider.id.clone(), cap));
        }
    }
    Ok(out)
}

/// Load the immutable contract-level exclusions for Pilot's model catalog.
/// A missing field means visible so Pilot remains compatible with an older
/// Atlas. The capabilities remain registered and callable by other consumers.
pub async fn non_llm_callable_contract_ids(atlas: &mut AtlasClient) -> Result<HashSet<String>> {
    let contracts = atlas.list_contracts("").await?;
    Ok(contracts
        .into_iter()
        .filter(|contract| contract.llm_callable == Some(false))
        .map(|contract| contract.id)
        .collect())
}

#[cfg(test)]
mod tests {
    use super::parse_description;

    #[test]
    fn description_may_span_lines_or_hold_an_unquoted_colon() {
        for (front, expected) in [
            ("description: Plans paths.", "Plans paths."),
            ("description: >-\n  Plans\n  paths.\nx: y", "Plans paths."),
            ("description: Plans\n  paths.", "Plans paths."),
            ("description: \"Plans paths.\"", "Plans paths."),
            ("description: Planner: arms only", "Planner: arms only"),
            ("name: x", ""),
        ] {
            assert_eq!(
                parse_description(&format!("---\n{front}\n---\n# Body")),
                expected,
                "{front}"
            );
        }
        assert_eq!(parse_description("# No frontmatter"), "");
    }
}
