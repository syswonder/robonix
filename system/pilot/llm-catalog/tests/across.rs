// SPDX-License-Identifier: MulanPSL-2.0
//! Runs the same multi-protocol ranking cases as the Python package.

use std::path::Path;

use robonix_llm_catalog::{ModelCatalog, Requirements};
use serde::Deserialize;

/// Shared contract file: one catalog, the protocol order and the cases.
#[derive(Debug, Deserialize)]
struct Fixture {
    /// ModelCatalog used by every case in the file.
    catalog: ModelCatalog,
    /// Protocol preference order; earlier entries win within a provider/model.
    protocols: Vec<String>,
    /// Ordered cases with their expected results.
    cases: Vec<Case>,
}

/// One named ranking case from the shared contract file.
#[derive(Debug, Deserialize)]
struct Case {
    /// Human-readable name used in assertion messages.
    name: String,
    /// Required features for this case.
    requirements: CaseRequirements,
    /// Expected model ids in preference order.
    expected_ids: Vec<String>,
}

/// Request requirements as they appear in the JSON contract file.
#[derive(Debug, Deserialize)]
struct CaseRequirements {
    /// Features the model must support.
    #[serde(default)]
    features: Vec<String>,
    /// Estimated input tokens.
    #[serde(default)]
    input_tokens: u64,
    /// Maximum tokens the model may generate.
    #[serde(default)]
    max_output_tokens: u64,
}

fn contract_path() -> std::path::PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../../pylib/robonix-api/robonix_api/llm/contract/across_cases.json")
}

#[test]
fn shared_across_cases() {
    let text = std::fs::read_to_string(contract_path()).expect("read across_cases.json");
    let fixture: Fixture = serde_json::from_str(&text).expect("parse across_cases.json");
    let protocols: Vec<&str> = fixture.protocols.iter().map(String::as_str).collect();
    for case in &fixture.cases {
        let requirements = Requirements {
            features: case.requirements.features.clone(),
            input_tokens: case.requirements.input_tokens,
            max_output_tokens: case.requirements.max_output_tokens,
            protocol: "openai-chat".to_owned(),
        };
        let targets = fixture.catalog.resolve_across(&requirements, &protocols);
        let ids: Vec<String> = targets.iter().map(|model| model.id.clone()).collect();
        assert_eq!(ids, case.expected_ids, "case {:?}", case.name);
    }
}
