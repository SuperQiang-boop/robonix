import math
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import yaml

import deployment


class PreviewDeployment(unittest.TestCase):
    def test_preview_only(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for name in ('soma.yaml', 'robonix_manifest.yaml', 'g1_description', 'pcb_map'):
                (root/name).symlink_to(deployment.ROOT/name)
            out = root/'output'
            out.mkdir()
            with patch.object(deployment, 'ROOT', root), patch.object(deployment, 'OUT', out):
                deployment.prepare(dict(camera_mount_x=.1))
            data = yaml.safe_load((root/'.g1-boot-cad-teb.yaml').read_text())
            self.assertEqual([p['name'] for p in data['primitive']], ['robot_description', 'realsense_camera'])
            self.assertEqual([p['name'] for p in data['service']], ['mapping', 'cad_teb', 'scene'])
            scene = next(p for p in data['service'] if p['name'] == 'scene')
            self.assertEqual(data['env']['SCENE_MAP_ID'], '5l_lab')
            self.assertEqual(scene['config']['perception']['dualmap']['floor_z_m'], -1.24)
            self.assertEqual([p['name'] for p in data['skill']], ['semantic_navigation'])
            self.assertEqual(data['skill'][0]['config']['navigation_provider_id'], 'cad_teb')
            self.assertEqual(data['skill'][0]['config']['scene_provider_id'], 'scene')
            robot = yaml.safe_load((out/'soma.yaml').read_text())['robot']
            points = robot['footprint']['points']
            for a, b in zip(points, points[1:] + points[:1]):
                edge_distance = abs(a[0]*b[1] - a[1]*b[0]) / math.dist(a, b)
                self.assertAlmostEqual(edge_distance + .025, deployment.PLANNING_RADIUS_M + .05 / math.sqrt(2))
            self.assertIn('Scene display name', (out/'soma.yaml').read_text())
            self.assertEqual(data['env']['SCENE_DATA_DIR'], str(root/'rbnx-build/data/scene/5l_lab'))
            self.assertEqual(data['env']['SCENE_RESTORE_ANNOTATIONS'], '1')
            self.assertEqual(data['env']['SCENE_ANNOTATIONS_DIR'], '/data/robonix/cad_annotations')
            self.assertNotIn('SCENE_OBJECT_MEMORY_DB', data['env'])
            for flag in ('G1_ALLOW_MOTION', 'G1_ARM_ACTIONS_ENABLED'):
                self.assertEqual(data['env'][flag], 'false')
            self.assertNotIn('link="base_link"', (out/'g1.urdf').read_text())
