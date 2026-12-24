import os
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory
import unittest

import yaml


class TestBoot(unittest.TestCase):
    def test_read_only_launch_and_icp_rollback(self):
        root = Path(__file__).resolve().parents[1]
        with TemporaryDirectory() as tmp:
            for name in ("start.sh", "robonix_manifest.yaml"):
                shutil.copy(root / name, tmp)
            rbnx = Path(tmp) / "rbnx"
            rbnx.write_text('#!/bin/bash\ncat "$3"\n')
            rbnx.chmod(0o755)
            for flags in ([], ["--icp"], ["--no-motion"], ["--no-motion", "--icp"],
                          ["--no-scene"], ["--no-scene", "--no-motion"],
                          ["--no-scene", "--no-motion", "--icp"]):
                output = subprocess.check_output(["bash", "start.sh", *flags], cwd=tmp,
                                                 env=dict(os.environ, PATH=f"{tmp}:/usr/bin:/bin"))
                manifest = yaml.safe_load(output.split(b"\n", 1)[1])
                self.assertNotIn("scene", manifest["system"])
                services = [s["name"] for s in manifest["service"]]
                self.assertEqual(services.count("scene"), int("--no-scene" not in flags))
                if "scene" in services:
                    self.assertLess(services.index("mapping"), services.index("scene"))
                    env = manifest["env"]
                    self.assertEqual(env["ROBONIX_SCENE_WAIT_FOR_MAPPING"], "1")
                    self.assertEqual(env["SCENE_DUALMAP_WARMUP"], "1")
                    self.assertEqual(env["G1_LIDAR_CPUSET"], "auto")
                    self.assertEqual(env["ROBONIX_SCENE_CPUSET"], "auto")
                else:
                    self.assertNotIn("G1_LIDAR_CPUSET", manifest["env"])
                    self.assertNotIn("ROBONIX_SCENE_CPUSET", manifest["env"])
                cfg = {p["name"]: p.get("config") for group in ("primitive", "service")
                       for p in manifest[group]}
                if "--no-motion" in flags:
                    self.assertIs(cfg["g1_chassis"]["allow_motion"], False)
                    self.assertIs(cfg["g1_arm"]["allow_actions"], False)
                self.assertFalse(cfg["g1_chassis"]["publish_odom_tf"])
                self.assertNotIn("rgbd", cfg["mapping"]["rtabmap_inputs"])
                for role in ("rgb", "depth"):
                    self.assertNotIn(role, cfg["mapping"]["sensor_providers"])
                    if "scene" in cfg:
                        self.assertEqual(cfg["scene"]["sensor_providers"][role], "realsense_camera")
                self.assertEqual(manifest["env"]["ROBONIX_MAPPING_CPUS"], "2")
                params = cfg["mapping"]["rtabmap_params"]
                self.assertIs(params["Kp/Parallelized"], False)
                self.assertIs(params["Mem/CompressionParallelized"], False)
                lio = "--icp" not in flags
                self.assertEqual("g1_lio_odom" in cfg, lio)
                self.assertEqual("odom" in cfg["mapping"]["rtabmap_inputs"], lio)
                self.assertEqual("odom" in cfg["mapping"]["sensor_providers"], lio)
                if not lio:
                    self.assertEqual(cfg["nav2"]["topic_remap"]["odom"], "/rtabmap/odom")
            self.assertEqual((Path(tmp) / "robonix_manifest.yaml").read_bytes(),
                             (root / "robonix_manifest.yaml").read_bytes())
