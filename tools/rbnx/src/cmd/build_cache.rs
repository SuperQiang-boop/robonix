// SPDX-License-Identifier: MulanPSL-2.0

use anyhow::{Result, ensure};
use robonix_cli::manifest::DetectedManifest;
use sha2::{Digest, Sha256};
use std::{env, fs, io, path::Path};

use super::build::{RBNX_BUILD_DIR, build_stamp_path};

fn field(hash: &mut Sha256, bytes: &[u8]) {
    hash.update(bytes.len().to_le_bytes());
    hash.update(bytes);
}

fn tree(hash: &mut Sha256, dir: &Path, outputs: bool) -> Result<()> {
    let mut entries = fs::read_dir(dir)?.collect::<io::Result<Vec<_>>>()?;
    entries.sort_by_key(|entry| entry.file_name());
    for entry in entries {
        let name = entry.file_name();
        if matches!(
            name.to_str(),
            Some(".git" | "__pycache__" | "logs" | "rbnx-boot")
        ) || (!outputs && name == RBNX_BUILD_DIR)
            || (outputs && name == "data" && dir.ends_with(RBNX_BUILD_DIR))
            || (outputs && matches!(name.to_str(), Some(".rbnx-built" | "log")))
        {
            continue;
        }
        let path = entry.path();
        let meta = entry.metadata()?;
        field(hash, path.as_os_str().as_encoded_bytes());
        #[cfg(unix)]
        hash.update(std::os::unix::fs::PermissionsExt::mode(&meta.permissions()).to_le_bytes());
        if meta.is_dir() {
            tree(hash, &path, outputs)?;
        } else if outputs {
            // Colcon installs large binaries and symlinks. Check their identity without
            // reading the whole workspace on each build.
            if meta.is_symlink() {
                field(hash, fs::read_link(&path)?.as_os_str().as_encoded_bytes());
            }
            hash.update(meta.len().to_le_bytes());
            hash.update(
                meta.modified()?
                    .duration_since(std::time::UNIX_EPOCH)?
                    .as_nanos()
                    .to_le_bytes(),
            );
        } else {
            ensure!(meta.is_file(), "unsupported input {}", path.display());
            hash.update(meta.len().to_le_bytes());
            io::copy(&mut fs::File::open(path)?, hash)?;
        }
    }
    Ok(())
}

pub(super) fn inputs(
    root: &Path,
    detected: &DetectedManifest,
    source: Option<&Path>,
) -> Result<Option<Sha256>> {
    let names = env::var("RBNX_BUILD_CACHE").unwrap_or_default();
    if !names
        .split_whitespace()
        .any(|n| n == detected.manifest.package.name)
        || !detected.manifest.depends.is_empty()
    {
        return Ok(None);
    }
    let Some(source) = source else {
        return Ok(None);
    };
    let mut hash = Sha256::new();
    field(&mut hash, env!("VERGEN_CARGO_TARGET_TRIPLE").as_bytes());
    field(&mut hash, detected.path.as_os_str().as_encoded_bytes());
    field(&mut hash, detected.manifest.build.as_bytes());
    for key in [
        "PATH",
        "VIRTUAL_ENV",
        "PYTHONPATH",
        "ROS_DISTRO",
        "AMENT_PREFIX_PATH",
        "CMAKE_PREFIX_PATH",
        "CC",
        "CXX",
        "CFLAGS",
        "CXXFLAGS",
        "RBNX_BUILD_TARGET",
        "RBNX_BUILD_VARIANT",
        "RBNX_CODEGEN_PYTHON",
        "ROBONIX_SOURCE_PATH",
    ] {
        if let Some(value) = env::var_os(key) {
            field(&mut hash, key.as_bytes());
            field(&mut hash, value.as_encoded_bytes());
        }
    }
    tree(&mut hash, root, false)?;
    for dir in ["capabilities", "system/atlas/proto", "tools/codegen/src"] {
        let path = source.join(dir);
        if path.try_exists()? {
            tree(&mut hash, &path, false)?;
        }
    }
    if let Some(bin) = super::codegen::locate_codegen_bin(source) {
        let mut file = fs::File::open(bin)?;
        hash.update(file.metadata()?.len().to_le_bytes());
        io::copy(&mut file, &mut hash)?;
    }
    Ok(Some(hash))
}

pub(super) fn fingerprint(root: &Path, mut hash: Sha256) -> Result<String> {
    tree(&mut hash, &root.join(RBNX_BUILD_DIR), true)?;
    Ok(format!("{:x}", hash.finalize()))
}

pub(super) fn matches(root: &Path, hash: &Sha256) -> bool {
    let path = build_stamp_path(root);
    fs::symlink_metadata(&path).is_ok_and(|meta| meta.is_file() && meta.len() == 64)
        && fs::read_to_string(path)
            .is_ok_and(|stamp| fingerprint(root, hash.clone()).is_ok_and(|key| key == stamp))
}
