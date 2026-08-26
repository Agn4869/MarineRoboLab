# ArmsAUV 纵向控制方程与实现边界

本文只描述当前 `Longitudinal ArmsAUV` 模型使用的定深控制。所有深度以 NED 正向下为正，
纵倾角和艉舵角在公开接口中使用弧度。历史 ADRC 参数仍以度制计算，转换集中在控制器
边界内，不能把这些参数直接用于其他船模。

模型专用文件、类和输出统一采用 `ArmsAUV` 后缀，例如：

```text
adrc_armsauv.py
DepthADRCControllerArmsAUV
ADRCConfigArmsAUV
depth_controller_comparison_armsauv.png
```

## 1. 纵向模型

纵向状态为：

```text
x = [z, theta, u, w, q]
```

其中 `z` 为正向下深度，`theta` 为纵倾角，`u/w` 为 FRD 船体坐标速度，`q` 为纵倾
角速度。运动学关系为：

```text
z_dot     = -u sin(theta) + w cos(theta)
theta_dot = q
```

动力学写成紧凑形式：

```text
M [u_dot, w_dot, q_dot]^T = f(u, w, q, theta) + g(u) delta_s + tau_p
```

`delta_s` 是艉舵角，`tau_p` 是推进器纵向力。完整系数位于
`simulation/dynamics/armsauv_longitudinal.py`。

## 2. PID 基线

深度误差：

```text
e_z = z_d - z_m
```

艉舵命令：

```text
delta_s = sat(Kp e_z + Ki integral(e_z) + Kd d(e_z)/dt)
```

当前 PID 包含积分限幅、输出限幅和可选导数滤波。它只作为容易理解的基线，不代表已经
针对 ArmsAUV 完成最优整定。

## 3. ADRC 公共结构

### 3.1 深度 TD

TD 将阶跃深度目标变成有界深度和深度速率：

```text
v1_dot = v2
v2_dot = fhan(v1 - z_d, v2, R_z, h)
|v2| <= v_z,max
```

当前深度变化率限制为 `0.1 m/s`，因此 3 m 阶跃不会要求 AUV 瞬间下潜。

### 3.2 深度 LOS

平滑深度误差转换为纵倾目标：

```text
theta_d = -atan((v1 - z_m) / Delta_z)
```

负纵倾代表低头，正艉舵在当前模型中产生下潜。

### 3.3 纵倾 ESO

测量输出 `y = theta_m`，上一拍保持的艉舵为 `delta_s`：

```text
e       = z1 - y
z1_dot  = z2 - beta01 e
z2_dot  = z3 + b0 delta_s - beta02 fal(e, 1/2, delta)
z3_dot  = -beta03 fal(e, 1/4, delta)
```

`z1` 估计纵倾角，`z2` 估计纵倾角速度，`z3` 估计未建模动力学和外部扰动。ESO 每个
`0.05 s` 更新一次；控制律每 `0.2 s` 更新一次，中间保持上一艉舵命令。

### 3.4 标准 ADRC/NLSEF

```text
e1 = theta_d,TD - z1
e2 = q_d,TD - q_m
u0 = fhan(e1, c e2, R, h)
delta_s = sat(u0 - z3 / b0)
```

这对应当前 `DepthADRCControllerArmsAUV`。

## 4. ADRC-S

旧工程使用平滑 S 形控制律替换 NLSEF：

```text
e_theta = z1 - theta_d,TD
e_q     = q_m - q_d,TD

u0 = delta_max * (2 / (1 + exp(-(kp e_theta + kd e_q))) - 1)
delta_s = sat(u0 - z3 / b0)
```

该控制律连续、舵角变化较小，但在当前默认参数下收敛速度比标准 ADRC 慢。

## 5. ADRC-SMC

定义：

```text
e1 = theta_d,TD - z1
e2 = q_d,TD - q_m
s  = c_s e1 + e2
```

控制律：

```text
delta_s = sat(
    (c_s e2 + k_s s + eta sat(s / phi) - z3) / b0
)
```

理想滑模中的 `sign(s)` 在数字控制和带噪传感器下容易导致抖振，因此实现使用宽度为
`phi` 的饱和边界层。`phi` 太小会增加舵机动作，太大则会降低滑模精度；比较实验同时
记录舵角总变化量，避免只看最终深度误差。

## 6. 暂未实现为可运行控制器的公式

### LQR

形式可以写成：

```text
delta_s = -K (x - x_d) - z3 / b0
```

但 `K` 必须由当前 ArmsAUV 线性化模型和选定的 `Q/R` 权重计算。旧参数不能直接当成
通用 LQR 增益，后续需要先完成工作点线性化和可控性检查。

### STSMC

旧公式显式依赖 `u、w、q`、水动力系数、参考一阶/二阶导数和扰动观测器。当前传感器
接口只有 `depth/pitch/pitch_rate`，因此不能删除这些状态后强行实现。需要先增加速度
观测或状态估计，并验证当前纵向模型系数。

### MFAC

旧代码的核心在线更新为：

```text
phi_hat(k) = phi_hat(k-1)
             + eta Delta_u(k-1)
               [Delta_y(k) - phi_hat(k-1) Delta_u(k-1)]
               / [mu + Delta_u(k-1)^2]

u(k) = u(k-1)
       + rho phi_hat(k) e(k)
         / [lambda + phi_hat(k)^2]
```

实现前必须加入小输入增量保护、`phi_hat` 重置规则和噪声试验。

### 旧纵向 MPC

旧 `pitchMPCController()` 只有固定 `-25 deg` 输出，没有状态预测、代价函数和约束，
不能作为完整 MPC 迁移。真正 MPC 应明确预测模型、预测时域、状态/控制权重和舵角约束。

## 7. 资料来源

1. J. Han, “From PID to Active Disturbance Rejection Control,”
   *IEEE Transactions on Industrial Electronics*, 2009.
   DOI: [10.1109/TIE.2008.2011621](https://doi.org/10.1109/TIE.2008.2011621)
2. C. Liu, X. Xiang, L. Yang, J. Li and S. Yang,
   “A hierarchical disturbance rejection depth tracking control of underactuated AUV
   with experimental verification,” *Ocean Engineering*, 2022.
   DOI: [10.1016/j.oceaneng.2022.112458](https://doi.org/10.1016/j.oceaneng.2022.112458)

实现以论文结构和历史代码为依据，但当前参数仍需通过模型对照、日志回放和实船试验逐级
验证，不能把仿真参数直接用于真实 AUV。
