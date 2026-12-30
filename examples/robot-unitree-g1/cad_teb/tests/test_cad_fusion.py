"""Check the CAD callback/worker handoff without ROS, a model or a board."""
import runpy
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch


class FusionHandoff(unittest.TestCase):
    def setUp(self):
        class Base:
            def _pointcloud_callback(self, frame):
                self.pending = frame

            def _prepare_input_points(self, msg):
                return self.sample(msg)

            def _prediction_to_scan(self, pred, msg):
                return pred, msg.header

        module = SimpleNamespace(FusionCadNode=Base)
        with patch.dict(sys.modules, ros2_rknn_fusion=module):
            code = runpy.run_path(str(Path(__file__).parents[1] / 'cad_fusion.py'))
        self.node = code['PipelinedFusion']()
        self.node._check_header = Mock()
        self.node.sample = Mock(side_effect=lambda m: m.data)

    def test_newest_cloud_retains_header_and_samples(self):
        n = self.node
        for i in range(3):
            msg = SimpleNamespace(header=object(), data=object())
            n._pointcloud_callback(msg)
            if i == 0:
                first = n.pending
        self.assertIs(n._prepare_input_points(first), first[0].data)
        self.assertIs(n._prepare_input_points(n.pending), msg.data)
        self.assertIs(n._prediction_to_scan(1, n.pending)[1], msg.header)
        n._check_header.assert_called_with(msg)

    def test_bad_input_and_stale_prepared_cloud_do_not_reuse_old_data(self):
        n = self.node
        n.sample.side_effect = ValueError('invalid cloud')
        n._pointcloud_callback(object())
        with self.assertRaisesRegex(ValueError, 'invalid cloud'):
            n._prepare_input_points(n.pending)
        n.sample.side_effect = None
        n._pointcloud_callback(object())
        n._check_header.side_effect = ValueError('expired')
        with self.assertRaisesRegex(ValueError, 'expired'):
            n._prepare_input_points(n.pending)
