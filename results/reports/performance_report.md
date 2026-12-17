# 原生几何流水线性能：局部PASS，系统PARTIAL

本机RTX 5070 Laptop，计算能力12.0，Toolkit13.4。Release C++17/CUDA构建，640×480 float32随机深度、seed=20261202、80×80统计网格、3×3有效值中值、反投影/变换/地表统计/坡度，20轮预热、100轮计量。原始采样与分位数见results/profiling/perception_initial.json。

| 范围 | P50 ms | P95 ms | P99 ms |
|---|---:|---:|---:|
| CPU端到端 | 23.9212 | 27.0534 | 27.9620 |
| CUDA端到端 | 0.8940 | 1.0570 | 1.1173 |
| CUDA event kernel区间 | 0.3310 | 0.3394 | 0.3429 |

此输入下端到端中位数比值约26.76。端到端包括host/device复制、stream同步与NumPy返回复制；kernel区间不包括H2D/D2H。非完整机器人系统加速比，不包含体素聚合、SLAM、相机渲染、控制或物理。测试先检查CPU/GPU点与格计数一致；更完整边界对照见tests/test_pipeline.py。

GPU context复用设备缓冲；主机输出仍逐调用分配。未使用零拷贝，未宣称硬实时。原始NVML查询报驱动/库不匹配，但cuInit、矩阵运算和本轮自定义kernel实际可用。显存峰值、整机CPU/GPU占用、全流水线延迟、长时吞吐与deadline miss未测，保持NOT_TESTED。

CUDA memcheck零错误、racecheck零hazard，原始日志分别为logs/cuda_memcheck_voxel.log和logs/cuda_racecheck.log。这些工具结果不等同于所有可能并发访问的证明；每个context当前仅单线程调用。
