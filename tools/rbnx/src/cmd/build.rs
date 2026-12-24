// SPDX-License-Identifier: MulanPSL-2.0
// Build command: run the package's build.script

use super::build_cache as cache;

use anyhow::{Context, Result};
use robonix_cli::manifest;
use robonix_cli::output;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

pub(super) const RBNX_BUILD_DIR: &str = "rbnx-build";
const RBNX_BUILT_STAMP: &str = "rbnx-build/.rbnx-built";

pub fn build_stamp_path(package_root: &Path) -> PathBuf {
    package_root.join(RBNX_BUILT_STAMP)
}

fn run_build_shell(package_root: &Path, body: &str, clean: bool) -> Result<()> {
    let mut cmd = Command::new("bash");
    cmd.arg("-c").arg(body);
    cmd.current_dir(package_root);
    cmd.env("RBNX_PACKAGE_ROOT", package_root.as_os_str());
    if clean {
        cmd.env("RBNX_BUILD_CLEAN", "1");
    }
    let status = cmd.status().with_context(|| {
        format!(
            "Failed to run build shell body in {}",
            package_root.display()
        )
    })?;
    if !status.success() {
        anyhow::bail!("Build exited with status {:?}", status.code());
    }
    Ok(())
}

fn build_local(
    package_root: &Path,
    detected: &manifest::DetectedManifest,
    clean: bool,
    source: Option<&Path>,
) -> Result<()> {
    let manifest = &detected.manifest;
    manifest.validate_and_summarize()?;
    let inputs = cache::inputs(package_root, detected, source).unwrap_or_else(|err| {
        output::warning(&format!("Cannot cache {}: {err}", package_root.display()));
        None
    });
    let stamp = build_stamp_path(package_root);
    if !clean
        && std::env::var("RBNX_BUILD_CLEAN").as_deref() != Ok("1")
        && inputs
            .as_ref()
            .is_some_and(|hash| cache::matches(package_root, hash))
    {
        output::action("Cached", &manifest.package.name);
        return Ok(());
    }
    let build_body = manifest.build.trim();
    output::action(
        "Building",
        &format!("{} via manifest.build", manifest.package.name),
    );
    let clear_stamp = || match fs::remove_file(&stamp) {
        Err(err) if err.kind() == std::io::ErrorKind::NotFound => Ok(()),
        result => result,
    };
    clear_stamp()?;
    if let Err(error) = run_build_shell(package_root, build_body, clean) {
        // Some package scripts touch the stamp before the final check.
        clear_stamp()?;
        return Err(error);
    }
    fs::create_dir_all(package_root.join(RBNX_BUILD_DIR))?;
    let key = inputs
        .map(|hash| {
            cache::fingerprint(package_root, hash).unwrap_or_else(|err| {
                output::warning(&format!("Cannot cache {}: {err}", package_root.display()));
                String::new()
            })
        })
        .unwrap_or_default();
    fs::write(&stamp, key).with_context(|| format!("Failed to write {}", stamp.display()))?;
    output::success(&format!(
        "Package '{}' build finished",
        manifest.package.name
    ));
    Ok(())
}

/// Build the package at `path`. `manifest_override` selects a non-default
/// package manifest file (deploy `manifest:` field) so a per-target variant
/// builds its own Dockerfile / native path; `None` uses package_manifest.yaml.
pub fn build_local_package(
    path: &Path,
    clean: bool,
    manifest_override: Option<&str>,
    source: Option<&Path>,
) -> Result<()> {
    let package_root = path
        .canonicalize()
        .with_context(|| format!("Failed to canonicalize package path {}", path.display()))?;
    let detected = manifest::detect_and_load(&package_root, manifest_override)?;
    if manifest::is_skill_file(&detected.path) {
        // Nothing to build, and the directory may belong to another agent.
        detected.manifest.validate_and_summarize()?;
        return Ok(());
    }
    build_local(&package_root, &detected, clean, source)
}

pub async fn execute_local(path: PathBuf, clean: bool, source: Option<&Path>) -> Result<()> {
    let package_root = path
        .canonicalize()
        .with_context(|| format!("Failed to canonicalize package path {}", path.display()))?;
    output::action(
        "Building",
        &format!("local package at {}", package_root.display()),
    );
    build_local_package(&package_root, clean, None, source)?;
    Ok(())
}
