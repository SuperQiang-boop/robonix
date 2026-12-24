# SPDX-License-Identifier: Apache-2.0
"""Exercise the Nav2 build script without a Docker daemon."""

import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


class PrebuiltImageTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        service = Path(__file__).resolve().parent
        for directory in ("scripts", "docker", "terminal_controller"):
            shutil.copytree(service / directory, self.root / directory)
        shutil.copy(service / ".dockerignore", self.root)
        (self.root / "bin").mkdir()
        for name, command in {
            "uname": "echo x86_64",
            "rbnx": 'echo "rbnx $*" >> calls',
            "docker": """
echo "$*" >> calls
case "$*" in
    "image inspect registry/nav2:"*) test "$HIT" = local ;;
    "pull registry/nav2:"*) test "$HIT" = remote ;;
esac
""",
        }.items():
            path = self.root / "bin" / name
            path.write_text("#!/bin/sh\n" + command)
            path.chmod(0o755)

    def tag(self):
        return subprocess.check_output(
            ["bash", "scripts/image_tag.sh"], cwd=self.root, text=True
        ).strip()

    def build(self, hit="local", **options):
        env = {
            "PATH": f"{self.root}/bin:{os.defpath}",
            "ROBONIX_NAV2_PREBUILT": "registry/nav2",
            "HIT": hit,
            **options,
        }
        (self.root / "calls").write_text("")
        subprocess.run(["bash", "scripts/build.sh"], cwd=self.root, env=env, check=True)
        calls = (self.root / "calls").read_text()
        self.assertIn("rbnx codegen", calls)
        self.assertTrue((self.root / "rbnx-build/.rbnx-built").exists())
        return calls

    def test_local(self):
        calls = self.build()
        self.assertIn(f"tag registry/nav2:{self.tag()} robonix-nav2", calls)
        self.assertNotIn("pull ", calls)
        self.assertNotIn("build ", calls)

    def test_pull(self):
        calls = self.build("remote", ROBONIX_NAV2_IMAGE="custom")
        self.assertIn(f"pull registry/nav2:{self.tag()}", calls)
        self.assertIn(f"tag registry/nav2:{self.tag()} custom", calls)
        self.assertNotIn("build ", calls)

    def test_unavailable(self):
        calls = self.build("missing")
        self.assertIn("pull registry/nav2:", calls)
        self.assertIn("build --network=host", calls)

    def test_clean(self):
        calls = self.build(RBNX_BUILD_CLEAN="1")
        self.assertNotIn("registry/nav2", calls)
        self.assertIn("--no-cache", calls)

    def test_other_targets_and_bases(self):
        for options in (
            {"RBNX_BUILD_TARGET": "jetson-docker"},
            {"ROBONIX_NAV2_ROS_BASE_IMAGE": "custom-base"},
        ):
            with self.subTest(options=options):
                calls = self.build(**options)
                self.assertNotIn("registry/nav2", calls)
                self.assertIn("build --network=host", calls)

    def test_tag_inputs(self):
        before = self.tag()
        (self.root / "runtime.py").write_text("# mounted")
        self.assertEqual(self.tag(), before)
        (self.root / "terminal_controller/src/new.cpp").touch()
        self.assertNotEqual(self.tag(), before)
