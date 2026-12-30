"""Overlap fusion sampling with the preceding frame's RKNN inference."""
from concurrent.futures import Future
import time

import numpy as np
import ros2_rknn_fusion as fusion


class PipelinedFusion(fusion.FusionCadNode):
    def __init__(self):
        self.timings = []
        super().__init__()

    def _pointcloud_callback(self, msg):
        # Reserve the vendor's single pending slot immediately. An older prepared
        # frame must not queue ahead of a newer frame while inference is busy.
        points = Future()
        start = time.perf_counter()
        super()._pointcloud_callback((msg, points))
        try:
            values = super()._prepare_input_points(msg)
            points.set_result((values, time.perf_counter() - start))
        except Exception as exc:
            points.set_exception(exc)
        finally:
            if not points.done():
                points.cancel()

    def _prepare_input_points(self, frame):
        msg, points = frame
        values, _ = points.result()
        self._check_header(msg)
        return values

    def _prediction_to_scan(self, pred, frame):
        return super()._prediction_to_scan(pred, frame[0])

    def _process_message(self, frame, arrival):
        super()._process_message(frame, arrival)
        msg, points = frame
        stamp = msg.header.stamp
        age = (self.get_clock().now().nanoseconds - stamp.sec * 10**9 - stamp.nanosec) * 1e-6
        total = (time.perf_counter() - arrival) * 1000
        self.timings.append((age - total, points.result()[1] * 1000, total, age))
        if len(self.timings) >= self.log_every:
            data = np.asarray(self.timings)
            self.timings.clear()
            incoming, prepare, processing, scan = np.median(data, axis=0)
            self.get_logger().info(
                f'CAD latency ms: input_p50={incoming:.1f} prepare_p50={prepare:.1f} '
                f'processing_p50={processing:.1f} scan_p50={scan:.1f} '
                f'scan_p95={np.percentile(data[:, 3], 95):.1f} '
                f'late_380ms={np.count_nonzero(data[:, 3] >= 380)}/{len(data)}')


if __name__ == '__main__':
    fusion.FusionCadNode = PipelinedFusion
    fusion.main()
