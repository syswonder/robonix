// SPDX-License-Identifier: MulanPSL-2.0

use robonix_codegen::codegen::{contract_gen, msg_parser, proto_gen};
use std::path::PathBuf;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../capabilities");
    let idl = root.join("lib");
    let out = PathBuf::from(std::env::var("OUT_DIR")?);
    let selected = out.join("sentinel_contracts");
    // Codegen reads a directory, so discard contracts removed since the last build.
    if selected.exists() {
        std::fs::remove_dir_all(&selected)?;
    }
    std::fs::create_dir_all(&selected)?;
    for name in [
        "lifecycle/driver",
        "system/sentinel/check_call",
        "system/sentinel/list_rules",
        "system/sentinel/replace_rules",
        "system/keystone/get_profile",
        "system/soma/get_health",
        "system/vitals/get",
        "system/scene/get_robot_context",
    ] {
        let source = root.join(format!("{name}.v1.toml"));
        println!("cargo:rerun-if-changed={}", source.display());
        std::fs::copy(&source, selected.join(source.file_name().unwrap()))?;
    }
    println!("cargo:rerun-if-changed={}", idl.display());
    let mut resolver = msg_parser::MsgResolver::new(std::slice::from_ref(&idl))?;
    let srvs = contract_gen::collect_referenced_srvs(&selected)?;
    for (package, name) in &srvs {
        resolver.resolve_srv(package, name)?;
    }
    proto_gen::generate(&resolver, &out, Some(&srvs), false)?;
    contract_gen::generate(&mut resolver, &[selected], &out, false)?;

    let protoc = std::env::var_os("PROTOC")
        .map(PathBuf::from)
        .map(Ok)
        .unwrap_or_else(protoc_bin_vendored::protoc_bin_path)?;
    // SAFETY: the build script is single-threaded before invoking protoc.
    unsafe { std::env::set_var("PROTOC", protoc) };
    tonic_prost_build::configure().compile_protos(
        &[out.join("robonix_contracts.proto")],
        std::slice::from_ref(&out),
    )?;
    Ok(())
}
