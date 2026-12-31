# MiniASV 路径跟踪

从仓库根目录运行同一条航线，比较两组 PID 增益，或按种子批量评测控制器。

```bash
python -m pip install numpy matplotlib
python examples/asv/path_following/compare_pid_gains.py
python examples/asv/path_following/benchmark_controllers.py --seeds 42 --output runs/asv_benchmark
```

增益示例写出 `runs/course.png`。批量实验可以通过 `--config examples/asv/path_following/controller_variants.json` 选择参数。指标和算法细节见 [MiniASV 实验记录](../../../docs/mini-course/README.md)。

MarineRoboSim 单独提供[六航点闭环和 60 秒 MiniASV 数值对照](https://github.com/Agn4869/MarineRoboSim/blob/main/docs/asv/path_following.md)。它的 60 秒用例可用本库的动力学作为独立参考。
