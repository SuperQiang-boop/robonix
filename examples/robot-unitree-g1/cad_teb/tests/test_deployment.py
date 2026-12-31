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
            (root/'soma.yaml').write_bytes((deployment.ROOT/'soma.yaml').read_bytes())
            for name in ('robonix_manifest.yaml', 'g1_description', 'pcb_map'):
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

    def test_nx_modes(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root/'soma.yaml').write_bytes((deployment.ROOT/'soma.yaml').read_bytes())
            for name in ('robonix_manifest.yaml', 'g1_description', 'pcb_map'):
                (root/name).symlink_to(deployment.ROOT/name)
            out = root/'output'
            out.mkdir()
            for mode in ('check', 'manual'):
                live = mode == 'manual'
                with patch.object(deployment, 'ROOT', root), patch.object(deployment, 'OUT', out), \
                     patch.dict('os.environ', G1_NX_MODE=mode, G1_WIFI_PROFILE='/test/xml',
                                G1_IPC_SOCKET='/tmp/g1-nx.example/sdk.sock', NX_HOST='nx', G1_WIFI_SSH='ssh'):
                    deployment.prepare({})
                data = yaml.safe_load((root/'.g1-boot-cad-nx.yaml').read_text())
                chassis, arm = [p['config'] for p in data['primitive'][-2:]]
                self.assertIs(chassis['allow_motion'], live)
                self.assertIs(arm['allow_actions'], live)
                self.assertTrue(chassis['nx_link'] and arm['nx_link'])
                self.assertNotIn('G1_NX_CONFIRM', data['env'])
                self.assertNotIn('stop_pulse', data['service'][1]['config'])
                self.assertEqual(data['skill'][0]['name'], 'semantic_navigation')
                self.assertEqual(len(data['skill']), 3 if live else 1)
                if live:
                    self.assertEqual(chassis['twist_in_topic'], data['skill'][-1]['config']['twist_in_topic'])

    def test_onboard_is_local_and_read_only(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root/'soma.yaml').write_bytes((deployment.ROOT/'soma.yaml').read_bytes())
            for name in ('robonix_manifest.yaml', 'g1_description', 'pcb_map'):
                (root/name).symlink_to(deployment.ROOT/name)
            out = root/'generated'
            out.mkdir()
            with patch.object(deployment, 'ROOT', root), patch.object(deployment, 'OUT', out), \
                 patch.dict('os.environ', G1_ONBOARD_CHECK='1', G1_NX_MODE='', VLM_API_KEY='do-not-copy'):
                deployment.prepare({})
                with patch.dict('os.environ', G1_NX_MODE='manual'):
                    with self.assertRaises(ValueError):
                        deployment.prepare({})
            core = yaml.safe_load((out/'core.yaml').read_text())
            scene = yaml.safe_load((out/'scene.yaml').read_text())
            self.assertNotIn('do-not-copy', (out/'core.yaml').read_text())
            self.assertEqual([s['name'] for s in scene['service']], ['scene'])
            self.assertFalse(scene['system'] or scene['skill'] or scene['primitive'])
            self.assertEqual([s['name'] for s in core['service']], ['mapping', 'cad_teb'])
            self.assertEqual([s['name'] for s in core['skill']], ['semantic_navigation'])
            self.assertNotIn('stop_pulse', core['service'][1]['config'])
            chassis, arm = [p['config'] for p in core['primitive'][-2:]]
            self.assertFalse(chassis['allow_motion'] or arm['allow_actions'])
            self.assertNotIn('nx_link', chassis)
            self.assertEqual(chassis['network_interface'], 'eth0')
            self.assertIn('192.168.123.164', (out/'nx.xml').read_text())

    def test_onboard_auto_isolated_per_boot(self):
        with tempfile.TemporaryDirectory() as directory:
            out = Path(directory)
            with patch.object(deployment, 'OUT', out), patch.dict(
                    'os.environ', G1_NX_CONFIRM='AUTO', G1_ONBOARD_CHECK='1', G1_NX_MODE=''):
                topics = set()
                for _ in range(2):
                    deployment.prepare({})
                    core = yaml.safe_load((out/'core.yaml').read_text())
                    chassis, arm = [p['config'] for p in core['primitive'][-2:]]
                    self.assertTrue(chassis['allow_motion'])
                    self.assertFalse(arm['allow_actions'])
                    self.assertEqual(chassis['twist_in_topic'], core['env']['G1_NAV_TOPIC'])
                    topics.add(chassis['twist_in_topic'])
                    token = core['service'][1]['config']['semantic_token']
                    self.assertEqual(token, core['skill'][0]['config']['semantic_token'])
                    self.assertNotIn(token, (out/'scene.yaml').read_text())
                    self.assertEqual(chassis['max_linear_x_mps'], .25)
                    self.assertEqual(chassis['max_angular_z_rps'], .30)
                self.assertEqual(len(topics), 2)

    def test_laptop_keeps_models_and_skill_local(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root/'generated').mkdir()
            (root/'soma.yaml').write_bytes((deployment.ROOT/'soma.yaml').read_bytes())
            for name in ('robonix_manifest.yaml', 'g1_description', 'pcb_map'):
                (root/name).symlink_to(deployment.ROOT/name)
            with patch.object(deployment, 'ROOT', root), patch.object(deployment, 'OUT', root/'generated'):
                for confirm in ('', 'AUTO'):
                    with patch.dict('os.environ', G1_LAPTOP='1', G1_ONBOARD_CHECK='1',
                                    G1_NX_MODE='', G1_NX_CONFIRM=confirm):
                        deployment.prepare({})
                    data = yaml.safe_load((root/'.g1-boot-cad-teb.yaml').read_text())
                    self.assertEqual(data['system']['pilot']['vlm']['api_key'], '${VLM_API_KEY}')
                    self.assertEqual(data['service'][-1]['name'], 'scene')
                    self.assertEqual(data['env']['G1_ALLOW_MOTION'], 'false')
                    self.assertNotIn('g1_chassis', [p['name'] for p in data['primitive']])
                    nav = data['service'][1]['config']
                    self.assertNotIn('stop_pulse', nav)
                    self.assertEqual(bool(confirm), bool(nav.get('semantic_token')))
                    self.assertEqual(nav.get('semantic_token'), data['skill'][0]['config'].get('semantic_token'))
                    self.assertFalse((root/'generated'/'core.yaml').exists())
