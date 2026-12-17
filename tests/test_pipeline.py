"""Native CPU/GPU numerical tests; synthetic data is never mission evidence."""
import unittest
import numpy as np
import visual_native as native

T = np.eye(4, dtype=np.float32).reshape(-1).tolist()


class PipelineTests(unittest.TestCase):
    def setUp(self):
        self.camera = native.Camera(103., 105., 37.2, 29.3, .1, 15., False)
        self.grid = native.Grid(-4., -4., .12, 80, 80)

    def compare(self, depth, radial=False, median=True):
        c = native.Camera(103., 105., 37.2, 29.3, .1, 15., radial)
        a = native.pipeline_cpu(depth, c, self.grid, T, median)
        if not native.cuda_compiled:
            self.skipTest("CUDA target not compiled; cannot count as GPU pass")
        context = native.GpuPipeline(depth.shape[1], depth.shape[0], self.grid)
        b = context.run(depth, c, T, median)
        np.testing.assert_allclose(a["points"], b["points"], atol=3e-6, rtol=2e-6, equal_nan=True)
        np.testing.assert_array_equal(a["count"], b["count"])
        for field in ["mean", "minimum", "maximum", "roughness", "slope"]:
            np.testing.assert_allclose(a[field], b[field], atol=5e-5, rtol=1e-4, equal_nan=True)
        np.testing.assert_array_equal(a["traversable"], b["traversable"])

    def test_random_odd_sizes_padded_stride(self):
        rng = np.random.default_rng(36)
        backing = rng.uniform(.2, 10., (73, 113)).astype(np.float32)
        d = backing[:, :107]
        d[2, 2] = np.nan
        d[3, 1] = np.inf
        d[0, 0] = 0
        d[-1, -1] = 16
        self.compare(d)
        self.compare(d, True, False)

    def test_one_pixel_and_all_invalid(self):
        self.compare(np.array([[1.]], np.float32))
        self.compare(np.full((17, 33), np.nan, np.float32))

    def test_unknown_and_dtype_contract(self):
        result = native.pipeline_cpu(np.zeros((11, 13), np.float32), self.camera, self.grid, T)
        self.assertFalse(result["traversable"].any())
        self.assertTrue(np.isnan(result["mean"]).all())
        for d in [np.ones((3, 4), np.float64), np.empty((0, 3), np.float32),
                  np.ones((4, 6), np.float32)[:, ::2]]:
            with self.assertRaises(ValueError):
                native.pipeline_cpu(d, self.camera, self.grid, T)

    def test_transform_and_context_dimensions(self):
        d = np.ones((9, 7), np.float32)
        bad = np.eye(4, dtype=np.float32);bad[0, 0] = -1
        with self.assertRaises(ValueError):
            native.pipeline_cpu(d, self.camera, self.grid, bad.reshape(-1).tolist())
        if native.cuda_compiled:
            context = native.GpuPipeline(8, 9, self.grid)
            with self.assertRaises(ValueError):
                context.run(d, self.camera, T)

    def test_voxel_invalid_negative_and_centroid(self):
        points = np.array([[-.1, 0, 0], [-.2, 0, 0], [.1, 0, 0], [np.nan, 0, 0]], np.float32)
        np.testing.assert_allclose(native.voxel_cpu(points, 1.), [[-.15, 0, 0], [.1, 0, 0]], atol=1e-7)
        self.assertEqual(native.voxel_cpu(np.empty((0, 3), np.float32), 1.).shape, (0, 3))
        if native.cuda_compiled:
            ctx = native.GpuVoxels(10, [-2., -2., -2.], 1., [4, 4, 4])
            out = ctx.run(points)
            known = out["count"] > 0
            np.testing.assert_allclose(out["points"][known], native.voxel_cpu(points, 1.), atol=1e-7)
            self.assertEqual(int(out["count"].sum()), 3)
            self.assertTrue(np.isnan(out["points"][~known]).all())
            self.assertFalse(ctx.run(np.empty((0, 3), np.float32))["count"].any())
            with self.assertRaises(ValueError):
                ctx.run(np.zeros((11, 3), np.float32))

    def test_vo_requires_visual_evidence_and_monotonic_time(self):
        vo = native.RgbdVo(100, 100, 30, 20)
        d = np.ones((40, 60), np.float32);rgb = np.zeros((40, 60, 3), np.uint8)
        result = vo.track(rgb, d, 0.)
        self.assertFalse(result["valid"])
        self.assertEqual(result["status"], "LOST")
        with self.assertRaises(ValueError):
            vo.track(rgb, d, 0.)
        self.assertFalse(vo.track(rgb, d, .1)["valid"])
        vo.reset()
        self.assertEqual(vo.track(rgb, d, 0.)["status"], "LOST")


if __name__ == "__main__":
    unittest.main(verbosity=2)
