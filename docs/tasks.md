# 从独立仓库接入 MarineRoboLab

框架只依赖 Python 3.10+ 标准库。任务包自行管理动力学、训练器和仿真依赖。安装时请使用同一个 Python 环境。下面的命令从两个仓库所在的父目录运行，使用支持任务注册的版本。

## 第一个任务 · AUV 定深

```bash
git clone https://github.com/Agn4869/MarineRoboLab.git
git clone https://github.com/Agn4869/auv-rl-control-lab.git
python -m pip install -e ./MarineRoboLab -e ./auv-rl-control-lab
marinerobolab list-envs
python auv-rl-control-lab/examples/marinerobolab_depth.py
```

只安装主框架时，任务列表为空。安装案例后应出现 `MarineRoboLab-AUV-Depth-v0`。示例使用 PD 策略，目标深度 3 m，执行成功时输出 `success=True`。不需要 ROS 2 或 Gazebo。可提前安装适合机器的 Torch 版本。

### 训练并读取权重

```bash
marinerobolab train MarineRoboLab-AUV-Depth-v0 --output_dir runs/auv-td3
marinerobolab play MarineRoboLab-AUV-Depth-v0 --run runs/auv-td3 --output_dir runs/auv-play
```

本任务训练调用案例自带的向量化 TD3，默认使用 CPU、8 个并行环境和 4096 个环境步。play 从同一目录读取 train_summary.json 的环境配置与最终 actor，生成 trajectory.csv、summary.json 和回放图。只加载自己信任的权重。重复实验时为每次运行指定独立目录。

检查 summary.json 中的 `episodes.policy_eval.end_reason`。只有 `success_hold` 表示满足持续定深条件。调试预设用于检查数据流，可能越过深度限制或超时。详见 [案例仓库](https://github.com/Agn4869/auv-rl-control-lab)。

## 自己写一个策略

```python
import marinerobolab as lab

env = lab.make("MarineRoboLab-AUV-Depth-v0", device="cpu")
episode = lab.rollout(env, lambda observation: 0.0, max_steps=10)
print(episode.steps, episode.total_reward, episode.info["depth"])
```

环境的 reset() 返回 (observation, info)，step(action) 返回 (observation, reward, terminated, truncated, info)。rollout 处理单环境，先 reset，再把每步观测传给策略。任务完成或失败时 terminated 为真，达到时间上限或调用者的步数上限时 truncated 为真。向量化训练由插件管理。

## 发布自己的任务

在外部项目的 pyproject.toml 中声明入口，确保 my_lab 随该包安装。

```toml
[project.entry-points."marinerobolab.tasks"]
MyLab-Depth-v0 = "my_lab.plugin:DEPTH"
```

在 my_lab/plugin.py 中导出任务。这里假设你已实现自己的环境和训练函数。

```python
from marinerobolab import Task
from .environment import MyDepthEnv
from .training import train, play

DEPTH = Task(make_env=MyDepthEnv, train=train, play=play)
```

- make_env 接受 lab.make 传入的关键字参数，返回符合上述协议的环境。
- train 和 play 可省略。每个函数接收任务 ID 后面的命令行参数列表，由插件解析。缺少对应函数时 CLI 会明确提示。
- 安装后执行 `marinerobolab list-envs`。列表仅读取元数据，选择任务才导入模块。同名插件会在加载时报告冲突。修改入口声明后需要重新安装。
- 在单个 Python 进程中试验时可改用 `lab.register_task("Local-v0", DEPTH)`。这个注册不会传递到新进程。

开发验证可在两个仓库的父目录执行 `python -m pytest -q MarineRoboLab/tests auv-rl-control-lab/tests`。需要另装 pytest。
