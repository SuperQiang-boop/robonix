// SPDX-License-Identifier: MulanPSL-2.0

use std::{fs, process::Command};

#[test]
fn deployment_reuses_only_matching_successful_package_builds() {
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path();
    let pkg = root.join("probe");
    fs::create_dir(&pkg).unwrap();
    fs::create_dir(root.join("capabilities")).unwrap();
    fs::write(
        root.join("config.yaml"),
        format!(
            "robonix_source_path: {}\npackage_storage_path: packages\n",
            root.display()
        ),
    )
    .unwrap();
    let manifest = r#"
manifestVersion: 1
package: {name: test.probe, version: "1", description: Probe, license: MIT}
start: "true"
build: |
  mkdir -p rbnx-build/install/share/data
  echo run >> ../calls
  touch rbnx-build/.rbnx-built
  test ! -f ../fail || exit 1
  cp source rbnx-build/install/share/data/output
"#;
    for name in ["package_manifest.yaml", "variant.yaml"] {
        fs::write(pkg.join(name), manifest).unwrap();
    }
    let deploy = root.join("robonix_manifest.yaml");
    let deployment = "env: {RBNX_BUILD_CACHE: test.probe}\nservice: [{name: test, path: probe}]";
    fs::write(&deploy, deployment).unwrap();
    fs::write(pkg.join("source"), "one").unwrap();

    let run = |args: &[&str], target: &str, count: usize| {
        let result = Command::new(env!("CARGO_BIN_EXE_rbnx"))
            .current_dir(root)
            .env("ROBONIX_HOME", root)
            .env("RBNX_BUILD_TARGET", target)
            .env_remove("RBNX_BUILD_CLEAN")
            .env_remove("RBNX_BUILD_CACHE")
            .args(["build", "--no-update-check"])
            .args(args)
            .output()
            .unwrap();
        assert_eq!(
            result.status.success(),
            !root.join("fail").exists(),
            "{result:?}"
        );
        assert_eq!(
            fs::read_to_string(root.join("calls"))
                .unwrap()
                .lines()
                .count(),
            count,
            "{result:?}"
        );
    };
    run(&[], "one", 1);
    run(&[], "one", 1);
    fs::write(pkg.join("source"), "two").unwrap();
    run(&[], "one", 2);
    fs::write(root.join("capabilities/probe.msg"), "string label").unwrap();
    run(&[], "one", 3);
    fs::remove_file(pkg.join("rbnx-build/install/share/data/output")).unwrap();
    run(&[], "one", 4);
    run(&[], "two", 5);
    run(&["--clean"], "two", 6);
    run(&[], "two", 6);
    fs::write(
        &deploy,
        deployment.replace("path: probe", "path: probe, manifest: variant.yaml"),
    )
    .unwrap();
    run(&[], "two", 7);
    fs::write(root.join("fail"), "").unwrap();
    run(&["--clean"], "two", 8);
    assert!(!pkg.join("rbnx-build/.rbnx-built").exists());
    fs::remove_file(root.join("fail")).unwrap();
    run(&[], "two", 9);
    run(&[], "two", 9);
    run(&["-p", "probe"], "two", 10);
    run(&["-p", "probe"], "two", 11);
}
