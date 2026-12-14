# 动力学学习与预测控制

[MarineRoboLab](../../README.md) / [源码](../) / `learning`

`learning` 提供数据驱动模型和 MPC 实验接口。基础船模由 [simulation](../simulation/) 提供，传统控制器可以在没有 PyTorch 的环境中运行。

## 为什么单独成包

传统控制和智能控制解决的问题不同：

```text
传统路线
Path → LOS/ALOS → heading reference → PID/SMC → actuator command

智能路线
Path/local reference + estimated state → MPC → actuator command
                                      ↓
                              prediction model
```

两条路线最终都向同一艘船发送船型专用命令。它们不共享内部算法，只共享明确的
状态、参考量和执行器边界。

## 最小动力学契约

物理模型、参数模型、黑箱 MLP 和完整 PINN 都应提供：

```python
acceleration(velocity_frd, command)
```

输出固定为：

```text
[u_dot, v_dot, r_dot]
[m/s², m/s², rad/s²]
```

输入命令不强制统一。S175 可以使用 PWM 和舵角，Otter 可以使用左右推进器转速。
这样既能替换预测模型，又不会制造不真实的 PWM→力统一转换。

## 已支持的功能

```text
learning/prediction/model_package.py
    校验模型包状态、控制量、输出顺序和坐标映射元数据

learning/prediction/s175_parameter_model.py
    执行 PINN 模型包导出的可解释参数分支
    输入 [u, v, r, rudder, PWM]
    输出 [u_dot, v_dot, r_dot]

learning/control/shooting_mpc.py
    使用任意三加速度模型进行前向预测
    通过可复现的随机 shooting 搜索 S175 舵角序列
```

`S175ParameterPackage3DOF` **不是完整神经网络 PINN 推理器**。它只执行模型包中的
物理/参数分支；历史适配器也是这个行为。完整 PINN 需要加载 `best_model.pt` 和训练时
的网络结构，后续必须单独迁移和验证，不能混用名称。

## 尚未提供的功能

- PINN、MLP 的训练脚本和数据集；
- `best_model.pt` 的神经残差推理；
- 12DOF 水下航行器的深度/姿态 MPC；
- 历史实验图、批量调参脚本和绝对路径；
- ROS 2 MPC 节点和实时树莓派部署。

这些内容只有在接口和计算时间验证清楚后才进入主仓。

## S175 参数约定

外部参考包 `s175_chapter6_exact_asv_v_ls_anchor_train20` 采用最小二乘初始化，再用物理约束和锚点细化参数。该参数包需自行提供。

导出时已按 `v_dataset_to_negative_asv` 将横荡速度转到 ASV/FRD 坐标约定。运行时再次取反会导致横荡方向错误。
