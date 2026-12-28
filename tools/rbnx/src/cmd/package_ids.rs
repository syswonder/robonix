// SPDX-License-Identifier: MulanPSL-2.0
//! Check package identity against local manifests and patch only missing fields.
use anyhow::{Context, Result, ensure};
use robonix_cli::manifest;
use serde_yaml::Value;
use std::{collections::BTreeMap, fs, io::Write, path::Path};
use yaml_rust2::parser::{Event, Parser};

pub(super) fn validate(path: &Path, source: Option<&Path>, read_only: bool) -> Result<()> {
    let raw = fs::read_to_string(path)?;
    let root = super::deploy::prepare_manifest(serde_yaml::from_str(&raw)?, source)?;
    ensure!(
        ["system", "primitive", "service", "skill"]
            .iter()
            .any(|k| root.get(k).is_some()),
        "expected a deployment manifest"
    );
    check(path, &raw, &root, read_only, true)?;
    println!("Validated {}", path.display());
    Ok(())
}

/// Match active entries in the prepared deployment to their original YAML positions.
pub(super) fn check(
    path: &Path,
    raw: &str,
    root: &Value,
    read_only: bool,
    strict: bool,
) -> Result<()> {
    let base = path.parent().context("missing deployment directory")?;
    let cache = base.join("rbnx-boot/cache");
    let mut expected: Value = serde_yaml::from_str(raw)?;
    let mut changes = BTreeMap::new();
    for section in ["primitive", "service", "skill"] {
        let Some(values) = root.get(section) else {
            continue;
        };
        let entries = values
            .as_sequence()
            .with_context(|| format!("{section} must be a list"))?;
        let mut active = entries.iter();
        for (i, original) in expected[section]
            .as_sequence_mut()
            .context("expected a list")?
            .iter_mut()
            .enumerate()
        {
            if let Some(status) = original.get("status").and_then(Value::as_str) {
                let mut expanded = Value::Null;
                expanded["status"] = Value::String(manifest::expand_deployment_env(status));
                if manifest::entry_disabled(&expanded, section)? {
                    continue;
                }
            }
            let entry = active
                .next()
                .context("deployment entries changed during expansion")?;
            let source: manifest::DeploySource = serde_yaml::from_value(entry.clone())?;
            let at = format!(
                "{section}[{i}] ({})",
                entry["name"].as_str().unwrap_or_default()
            );
            if source.is_unspecified() && !strict && entry.get("package_id").is_none() {
                continue;
            }
            let dir = source
                .package_dir(base, &cache)
                .with_context(|| at.clone())?;
            let target = entry.get("manifest").and_then(Value::as_str);
            // Build historically skips directories without a default manifest.
            if !strict
                && entry.get("package_id").is_none()
                && source.pkgpath.is_none()
                && target.is_none()
                && manifest::detect_manifest_path(&dir, None).is_err()
            {
                continue;
            }
            let detected = manifest::detect_and_load(&dir, target)
                .with_context(|| format!("{at}: cannot read local package in {}", dir.display()))?;
            if strict {
                detected
                    .manifest
                    .validate_and_summarize()
                    .with_context(|| at.clone())?;
            }
            let id = detected.manifest.package.name;
            ensure!(
                !id.trim().is_empty(),
                "{at}: missing package.name or legacy package.id"
            );
            if let Some(given) = entry.get("package_id") {
                ensure!(
                    given.as_str() == Some(&id),
                    "{section}[{i}]: package_id does not match the selected package manifest"
                );
            } else if !read_only {
                original["package_id"] = Value::String(id.clone());
                changes.insert((section.to_owned(), i), id);
            }
        }
        ensure!(active.next().is_none(), "unexpected active entries");
    }
    if changes.is_empty() {
        return Ok(());
    }
    let updated = patch(raw, changes)?;
    ensure!(
        serde_yaml::from_str::<Value>(&updated)? == expected,
        "unsafe YAML edit, retry with --no-fill-pkgid"
    );
    let dest = path.canonicalize()?;
    let mut file =
        tempfile::NamedTempFile::new_in(dest.parent().context("missing destination directory")?)?;
    file.write_all(updated.as_bytes())?;
    file.as_file()
        .set_permissions(fs::metadata(&dest)?.permissions())?;
    ensure!(
        fs::read_to_string(&dest)? == raw,
        "deployment changed during validation"
    );
    file.persist(dest)?;
    Ok(())
}

/// Insert at mapping boundaries, retaining comments, variables and line endings.
fn patch(raw: &str, mut changes: BTreeMap<(String, usize), String>) -> Result<String> {
    let mut parser = Parser::new_from_str(raw);
    let mut depth = 0usize;
    let mut key = String::new();
    let mut index = 0;
    let mut edits = Vec::new();
    let mut lines = vec![0];
    lines.extend(raw.match_indices('\n').map(|(i, _)| i + 1));
    let newline = if raw.contains("\r\n") { "\r\n" } else { "\n" };
    loop {
        let (event, pos) = parser.next_token()?;
        match event {
            Event::StreamEnd => break,
            Event::Scalar(s, ..) if depth == 1 => key = s,
            Event::SequenceStart(..) => {
                if depth == 1 {
                    index = 0;
                }
                depth += 1;
            }
            Event::MappingStart(..) => {
                if depth == 2 {
                    if let Some(id) = changes.remove(&(key.clone(), index)) {
                        let offset_of = |pos: yaml_rust2::scanner::Marker| -> Result<usize> {
                            let start = lines[pos.line() - 1];
                            Ok(start
                                + raw[start..]
                                    .char_indices()
                                    .nth(pos.col())
                                    .context("invalid YAML column")?
                                    .0)
                        };
                        let offset = offset_of(pos)?;
                        let field = format!("package_id: {}", serde_json::to_string(&id)?);
                        if raw[offset..].starts_with('{') {
                            edits.push((offset + 1, format!("{field}, ")));
                        } else {
                            // A block mapping starts at the first colon. Insert before its key.
                            let (first, key_pos) = parser.next_token()?;
                            ensure!(
                                matches!(first, Event::Scalar(..)),
                                "expected a scalar deployment key"
                            );
                            edits.push((
                                offset_of(key_pos)?,
                                format!("{field}{newline}{}", " ".repeat(key_pos.col())),
                            ));
                        }
                    }
                    index += 1;
                }
                depth += 1;
            }
            Event::MappingEnd | Event::SequenceEnd => depth -= 1,
            _ => {}
        }
    }
    ensure!(
        changes.is_empty(),
        "cannot locate package entries, retry with --no-fill-pkgid"
    );
    let mut result = raw.to_owned();
    for (at, text) in edits.into_iter().rev() {
        result.insert_str(at, &text);
    }
    Ok(result)
}
