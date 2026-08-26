# learning：学习模型与预测控制

`learning` 是可选 ROS 2 包，用来隔离黑箱模型、PINN 和 MPC。基础仿真仍由
`simulation` 提供，因此没有安装 PyTorch 时，传统控制路线完全不受影响。

## 1. 为什么单独成包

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

## 2. 最小动力学契约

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

## 3. 当前已经迁移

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

## 4. 当前没有迁移

- PINN、MLP 的训练脚本和数据集；
- `best_model.pt` 的神经残差推理；
- 12DOF 水下航行器的深度/姿态 MPC；
- 历史实验图、批量调参脚本和绝对路径；
- ROS 2 MPC 节点和实时树莓派部署。

这些内容只有在接口和计算时间验证清楚后才进入主仓。

## 5. 推荐 S175 模型包

当前外部参考包为：

```text
C:\Users\WangHR\Desktop\ASV_PINN\99_历史实验归档\
ASV_PINN_Unified_旧工作台_20260617\runs\
s175_chapter6_exact_asv_v_ls_anchor_train20
```

这个包声明 `v_dataset_to_negative_asv` 数据映射。导出的参数已经按 ASV/FRD 语义整理，
运行时不应再次翻转横荡速度。它属于“LS 初始化和锚定后的 PINN 参数细化”，不能描述
成无先验从零辨识。
