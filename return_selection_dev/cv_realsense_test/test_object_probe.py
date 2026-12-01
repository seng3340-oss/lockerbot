"""Numerical depth guards and object-only filtering, with no camera/ROS access."""
from argparse import Namespace
from types import SimpleNamespace
import unittest

import numpy as np

from object_probe import mask_point, analyze, camera_devices, verified_weights


class DepthTests(unittest.TestCase):
    def point(self, mask, depth, project=None):
        return mask_point(mask, depth, None, project or (lambda intr, pixel, z: [pixel[0] * z / 100, pixel[1] * z / 100, z]),
                          depth_min=.1, depth_max=1.)

    def test_missing_depth_never_returns_zero_xyz(self):
        result = self.point(np.ones((20,20)), np.zeros((20,20)))
        self.assertFalse(result['depth_valid'])
        self.assertIsNone(result['xyz_camera_m'])

    def test_valid_depth_uses_actual_foreground_pixel_and_excludes_holes(self):
        mask = np.ones((20,20), np.uint8)
        mask[7:13,7:13] = 0  # key-ring hole must not become the selected point
        result = self.point(mask, np.full((20,20), .4))
        self.assertTrue(result['depth_valid'])
        u,v = result['point_px']
        self.assertEqual(1, mask[v,u])
        self.assertAlmostEqual(.4, result['xyz_camera_m'][2])

    def test_sparse_invalid_far_and_nonfinite_depth_is_rejected(self):
        for value in (0., .05, 2., float('nan'), float('inf')):
            with self.subTest(value=value):
                self.assertFalse(self.point(np.ones((20,20)), np.full((20,20), value))['depth_valid'])
        depth = np.zeros((20,20)); depth[:6] = .4
        self.assertFalse(self.point(np.ones((20,20)), depth)['depth_valid'])

    def test_bad_projected_point_and_unaligned_dimensions_are_rejected(self):
        self.assertFalse(self.point(np.ones((20,20)), np.full((20,20), .4),
                                   lambda *a: [float('nan'),0,.4])['depth_valid'])
        with self.assertRaises(ValueError):
            self.point(np.ones((20,20)), np.ones((10,10)))

    def test_selected_pixel_uses_its_own_measured_depth(self):
        depth = .3 + np.arange(400, dtype=float).reshape(20, 20)/10000
        result = self.point(np.ones((20, 20)), depth)
        self.assertTrue(result['depth_valid'])
        u, v = result['point_px']
        self.assertAlmostEqual(depth[v, u], result['depth_m'])
        self.assertAlmostEqual(depth[v, u], result['xyz_camera_m'][2])

    def test_production_analysis_preserves_hole_in_dense_segmentation_mask(self):
        binary = np.zeros((20, 20), np.uint8)
        binary[2:18, 2:18] = 1
        binary[7:13, 7:13] = 0
        depth = np.where(binary, .4, .8)
        class Model:
            names = {0:'candy_can', 1:'car_key', 2:'ear_phone_case', 3:'lip_balm'}
            def predict(self, image, **kwargs):
                return [SimpleNamespace(boxes=SimpleNamespace(conf=np.array([.98]), cls=np.array([1])),
                    masks=SimpleNamespace(data=binary[None], xy=[np.array([[2,2],[17,2],[17,17],[2,17]])]))]
        report, _ = analyze(Model(), np.zeros((20, 20, 3), np.uint8),
            Namespace(label='car_key', conf=.7, depth_min=.1, depth_max=1.), depth=depth,
            intrinsics=None, deproject=lambda intr, pixel, z: [pixel[0]*z/100, pixel[1]*z/100, z])
        observation = report['detections'][0]
        self.assertTrue(observation['depth_valid'])
        u, v = observation['point_px']
        self.assertEqual(1, binary[v, u], '구멍/배경을 물체의 표면으로 선택하면 안 됩니다.')
        self.assertAlmostEqual(depth[v, u], observation['xyz_camera_m'][2])

    def test_native_image_and_mask_resolution_must_match(self):
        class Model:
            names = {1:'car_key'}
            def predict(self, image, **kwargs):
                return [SimpleNamespace(boxes=SimpleNamespace(conf=np.array([.98]), cls=np.array([1])),
                    masks=SimpleNamespace(data=np.ones((1, 10, 10)), xy=[np.array([[2,2],[17,2],[17,17],[2,17]])]))]
        with self.assertRaises(ValueError):
            analyze(Model(), np.zeros((20,20,3), np.uint8), Namespace(label='car_key', conf=.7))

    def test_image_only_has_no_synthetic_depth_and_filters_car_key(self):
        class Model:
            names = {0:'candy_can',1:'car_key',2:'ear_phone_case',3:'lip_balm'}
            def predict(self, image, **kwargs):
                self.kwargs = kwargs
                box = SimpleNamespace(conf=np.array([.98]), cls=np.array([1]))
                binary = np.zeros((20,20), np.uint8); binary[2:18,2:18] = 1
                mask = SimpleNamespace(data=binary[None])
                return [SimpleNamespace(boxes=box, masks=mask)]
        model = Model()
        report,_ = analyze(model, np.zeros((20,20,3),np.uint8),
                           Namespace(label='car_key',conf=.7,depth_min=.1,depth_max=1.))
        self.assertEqual([1], model.kwargs['classes'])
        self.assertEqual('cpu', model.kwargs['device'])
        self.assertTrue(model.kwargs['retina_masks'])
        self.assertIsNone(report['detections'][0]['xyz_camera_m'])
        self.assertFalse(report['robot_motion_enabled'])
        self.assertFalse(report['tcp_used'])

    def test_no_camera_fails_without_webcam_fallback(self):
        sdk = SimpleNamespace(context=lambda: SimpleNamespace(query_devices=lambda: []))
        with self.assertRaisesRegex(RuntimeError, '웹캠으로 대체하지 않습니다'):
            camera_devices(sdk)

    def test_multiple_cameras_require_serial_selection(self):
        info = SimpleNamespace(name='name',serial_number='serial')
        devices = [SimpleNamespace(get_info=lambda key, n=n: 'D435i' if key=='name' else n) for n in ('a','b')]
        sdk = SimpleNamespace(camera_info=info,context=lambda:SimpleNamespace(query_devices=lambda:devices))
        with self.assertRaises(RuntimeError):
            camera_devices(sdk)
        self.assertEqual('b', camera_devices(sdk,'b')['serial'])

    def test_exact_existing_checkpoint_is_available(self):
        self.assertTrue(verified_weights().is_file())


if __name__ == '__main__':
    unittest.main()
