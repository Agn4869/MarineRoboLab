# AUV 定深

从 MarineRoboLab 根目录安装任务和可选的 Torch 依赖，再运行 3 m PD 定深示例。

```bash
python -m pip install ".[auv]" ./src/simulation ./src
python examples/auv/depth_control/run_pd_baseline.py
```

[任务说明](../../../docs/tasks.md#auv) 包括环境接口、CPU TD3 训练、回放和判断回合结束的字段。[原始基准与图表](https://github.com/Agn4869/auv-rl-control-lab/tree/76be49265e6e81526dcfbd6a0cbaf2803ad40e32/docs) 保留在原提交。
