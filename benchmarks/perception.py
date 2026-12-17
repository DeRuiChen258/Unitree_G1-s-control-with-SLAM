"""Measured end-to-end CPU/CUDA and kernel event timings, with raw samples."""
import argparse
import json
from pathlib import Path
import time
import numpy as np
import visual_native as native


def stats(values):
    a = np.asarray(values)
    return {"mean": float(a.mean()), "std": float(a.std()), **{
        f"p{p}": float(np.percentile(a, p)) for p in [50, 90, 95, 99]}}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    a = parser.parse_args()
    if a.output.exists():
        parser.error("preserve prior samples: use a new output path")
    rng = np.random.default_rng(20261202)
    depth = rng.uniform(.2, 6., (480, 640)).astype(np.float32)
    c = native.Camera(520., 520., 319.5, 239.5, .1, 15., False)
    g = native.Grid(-4., -4., .12, 80, 80);t = np.eye(4, dtype=np.float32).reshape(-1).tolist()
    if not native.cuda_compiled:
        raise RuntimeError("Real CUDA build is required; CPU fallback is not a GPU benchmark")
    gpu = native.GpuPipeline(640, 480, g)
    samples = {"cpu_end_to_end_ms": [], "cuda_end_to_end_ms": [], "cuda_kernel_ms": []}
    for i in range(120):
        start = time.perf_counter();cpu = native.pipeline_cpu(depth, c, g, t)
        cpu_ms = (time.perf_counter() - start) * 1000
        start = time.perf_counter();out = gpu.run(depth, c, t)
        gpu_ms = (time.perf_counter() - start) * 1000
        if i == 0:
            np.testing.assert_allclose(cpu["points"], out["points"], rtol=2e-6, atol=1e-5, equal_nan=True)
            np.testing.assert_array_equal(cpu["count"], out["count"])
        if i >= 20:
            samples["cpu_end_to_end_ms"].append(cpu_ms);samples["cuda_end_to_end_ms"].append(gpu_ms)
            samples["cuda_kernel_ms"].append(out["kernel_ms"])
    report = {"seed": 20261202, "shape": [480, 640], "warmup": 20, "runs": 100,
              "backend": "native CUDA C++ custom kernels", "raw": samples,
              "statistics": {k: stats(v) for k, v in samples.items()},
              "notes": "Includes host/device transfers, stream synchronization and returned NumPy copies; no zero-copy claim. Device buffers reused. Atomic sums have floating reduction order variation. Not full system throughput."}
    report["median_end_to_end_speedup"] = report["statistics"]["cpu_end_to_end_ms"]["p50"] / report["statistics"]["cuda_end_to_end_ms"]["p50"]
    a.output.parent.mkdir(parents=True, exist_ok=True)
    a.output.write_text(json.dumps(report, indent=2));print(json.dumps(report["statistics"], indent=2))


if __name__ == "__main__":
    main()
