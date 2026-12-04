import unittest
from unittest.mock import Mock, patch

import numpy as np

from studio.sim_bridge import EmbeddedEyeWindow, EmbeddedVisualizerProxy


class EyePreviewTests(unittest.TestCase):
    def test_viewport_preview_defers_sensor_capture_and_pairs_rgb_with_depth(self):
        client = Mock()
        matrix = np.eye(4).ravel()
        client.computeViewMatrix.return_value = client.computeProjectionMatrixFOV.return_value = matrix
        eye = EmbeddedEyeWindow("l_eye", Mock(client=client))
        rgba = np.full((eye.HEIGHT, eye.WIDTH, 4), 123, dtype=np.uint8)
        depth = np.full((eye.HEIGHT, eye.WIDTH), 0.75, dtype=np.float32)
        client.getCameraImage.return_value = (eye.WIDTH, eye.HEIGHT, rgba, depth, None)

        eye._capture_pending = True
        np.testing.assert_array_equal(eye.last_depth_image, depth)
        np.testing.assert_array_equal(eye.last_image, rgba[:, :, :3])
        client.getCameraImage.assert_called_once()

        eye._capture_pending = True
        np.testing.assert_array_equal(eye.last_image, rgba[:, :, :3])
        self.assertEqual(client.getCameraImage.call_count, 2)

    def test_slow_stereo_capture_leaves_time_for_simulation_and_recording(self):
        proxy = EmbeddedVisualizerProxy.__new__(EmbeddedVisualizerProxy)
        left, right = Mock(save_images_bool=False), Mock(save_images_bool=False)
        proxy.eye_windows = {"l_eye": left, "r_eye": right}
        proxy._next_eye_capture_ts = 0.0
        proxy._put_event = Mock()

        with patch("studio.sim_bridge.time.monotonic", side_effect=[1.0, 1.25, 1.5, 1.75, 2.0, 2.25]):
            proxy._capture_eyes_and_emit()
            proxy._capture_eyes_and_emit()
            left.capture.assert_called_once()
            right.capture.assert_called_once()
            proxy._put_event.assert_called_once()

            left.save_images_bool = True
            proxy._capture_eyes_and_emit()
            self.assertEqual(left.capture.call_count, 2)
            right.capture.assert_called_once()
            proxy._put_event.assert_called_once()

            proxy._capture_eyes_and_emit()
            self.assertEqual(left.capture.call_count, 3)
            self.assertEqual(right.capture.call_count, 2)
            self.assertEqual(proxy._put_event.call_count, 2)
