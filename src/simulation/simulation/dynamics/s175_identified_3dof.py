# Copyright 2026 WangHR
# Licensed under the MIT License.

"""
S175 完整版和简化版三自由度辨识加速度模型.

统一接口
--------
输入速度：``[u, v, r]``，单位为 ``[m/s, m/s, rad/s]``。
输入命令：PWM 微秒值和弧度制舵角。
输出加速度：``[u_dot, v_dot, r_dot]``。

两套模型都只是直接复现已有多项式方程，不负责 PWM 到转速/推力的转换，也不
负责状态积分。文件底部的别名决定其他程序默认使用哪一套方程。

重要：这是固定工作点附近的局部黑箱模型
----------------------------------------
原始辨识数据、PWM 标定曲线和官方有效范围目前缺失，因此不能把这里的 PWM 当成
通用油门，也不能认为 PWM 数值越大船速一定越高。一次操纵或路径跟踪实验应保持
PWM 不变，只在已验证工作点附近使用模型。

当前公式分析和数值实验强烈支持以下推断：两套模型很可能共同围绕
``PWM = 1300 us``、直航速度约 ``2.0 m/s`` 的工况辨识：

* 完整模型在 PWM 1300 时的直航平衡速度约为 ``2.085 m/s``；
* 简化模型在 PWM 1300 时存在局部稳定平衡速度 ``2.048 m/s``；
* 两者在 PWM 1300、初始速度约 2.05 m/s、舵角限幅 20 度时均能完成当前路径；
* 该共同工作点只是由方程和实验反推，尚未得到原始辨识文档确认。

完整模型特性
------------
完整模型保留了更多 ``v/r`` 高阶耦合项，共有 22 个辨识系数。直航时方程较简单，
对每个正 ``PWM-1000`` 都能形成一个数值平衡速度；但这不等于这些速度都具有真实
物理意义。在 PWM 1300 下，固定 20 度舵稳定，固定 25/30 度舵会发散；在 PWM
1400 下测试到 30 度舵仍保持数值稳定。

简化模型特性
------------
简化模型将系数减少为 17 个，横荡方程尤其简洁，但纵向三次多项式会产生多个平衡
点和有限吸引域。在已检查的 PWM 1200--1800 中，只有 PWM 1300 出现正的局部稳定
直航平衡点；其速度吸引域约为 ``1.51 < u < 2.80 m/s``。从 0.4 m/s 直接启动
简化模型可能离开该吸引域并发散，因此应从约 2.05 m/s 初始化。

简化模型在 PWM 1300 下固定 5--30 度舵均保持数值稳定，但转向能力不是随舵角
单调增加：约 20 度舵时回转半径最小，继续增加到 25/30 度反而略微增大。因此，
“简化”只表示方程项更少，不表示范围更宽或控制规律更直观。

超出固定工作点进行变航速控制、任意油门实验或输出实船 PWM 时，必须补充原始
辨识范围、多工况模型，或者独立标定的推进器模型。
"""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class S175PwmRudderCommand:
    """保存一组带明确单位的 S175 固定 PWM 和舵角命令."""

    pwm_us: float
    rudder_angle_rad: float


# 完整模型参数表
FULL_A = (
    1.5641,
    -1.8797,
    3.1821,
    -1.7193,
    -7.1071,
    -0.0025,
    -0.0543,
)

FULL_B = (
    -1.5177,
    1.5773,
    5.8568,
    1.1438,
    2.5928,
    -0.5933,
    -0.8552,
    0.1703,
)

FULL_C = (
    -0.8830,
    -0.6821,
    67.9225,
    -114.5326,
    65.3294,
    -13.3197,
    0.3050,
)


# 简化模型的参数表
SIMPLIFIED_A = (
    -22.3360,
    0.4521,
    -0.9383,
    0.1123,
    -0.0330,
    -16.4159,
    2.5835,
    0.1294,
)

SIMPLIFIED_B = (
    -0.7855,
    -0.1078,
    0.1653,
)

SIMPLIFIED_C = (
    5.5566,
    0.5117,
    0.4830,
    -3.5501,
    -0.9820,
    -7.7921,
)


def _validated_input(velocity_frd, command):
    """检查两套 S175 模型的公共输入并返回拆分后的数值."""
    velocity = np.asarray(velocity_frd, dtype=float)

    if velocity.shape != (3,):
        raise ValueError(
            'velocity_frd must have shape (3,), '
            f'got {velocity.shape}'
        )

    if not isinstance(command, S175PwmRudderCommand):
        raise TypeError(
            'command must be an S175PwmRudderCommand'
        )

    surge, sway, yaw_rate = velocity

    # 这里只是严格复现辨识方程中的 (PWM - 1000) 数学输入项。
    # 它不是 PWM -> 转速或 PWM -> 推力的执行器标定关系。
    pwm_offset = float(command.pwm_us) - 1000.0
    rudder_angle = float(command.rudder_angle_rad)

    return surge, sway, yaw_rate, pwm_offset, rudder_angle


class S175IdentifiedFull3DOF:
    """
    在完整版模型的局部辨识工作点附近计算加速度.

    一次实验中应保持 PWM 不变；缺少原始辨识数据时，不能把本类作为全航速推进
    模型使用。
    """

    def acceleration(self, velocity_frd, command):
        """根据当前速度、固定 PWM 和舵角返回三个加速度."""
        surge, sway, yaw_rate, pwm_offset, rudder_angle = (
            _validated_input(velocity_frd, command)
        )

        sine = np.sin(rudder_angle)
        cosine = np.cos(rudder_angle)

        a1, a2, a3, a4, a5, a6, a7 = FULL_A
        b1, b2, b3, b4, b5, b6, b7, b8 = FULL_B
        c1, c2, c3, c4, c5, c6, c7 = FULL_C

        surge_acceleration = (
            a1
            + a2 * sway**2
            + a3 * sway * yaw_rate
            + a4 * yaw_rate**2
            + a5 * sway**4
            + a6 * surge * pwm_offset
            + a7 * surge**2 * sine**2
        )

        sway_acceleration = (
            b1 * sway
            + b2 * yaw_rate
            + b3 * sway**3
            + b4 * sway**2 * yaw_rate
            + b5 * sway * yaw_rate**2
            + b6 * yaw_rate**3
            + b7 * surge * yaw_rate
            + b8 * surge**2 * sine * cosine
        )

        yaw_acceleration = (
            c1 * sway
            + c2 * yaw_rate
            + c3 * sway**3
            + c4 * sway**2 * yaw_rate
            + c5 * sway * yaw_rate**2
            + c6 * yaw_rate**3
            + c7 * surge**2 * sine * cosine
        )

        return np.array(
            [
                surge_acceleration,
                sway_acceleration,
                yaw_acceleration,
            ]
        )


class S175IdentifiedSimplified3DOF:
    """
    在简化版模型的局部辨识工作点附近计算加速度.

    推荐比较工况为 PWM 1300、初始纵向速度约 2.05 m/s、舵角不超过 20 度。
    """

    def acceleration(self, velocity_frd, command):
        """根据当前速度、固定 PWM 和舵角返回三个加速度."""
        surge, sway, yaw_rate, pwm_offset, rudder_angle = (
            _validated_input(velocity_frd, command)
        )

        sine = np.sin(rudder_angle)
        cosine = np.cos(rudder_angle)

        a1, a2, a3, a4, a5, a6, a7, a8 = SIMPLIFIED_A
        b1, b2, b3 = SIMPLIFIED_B
        c1, c2, c3, c4, c5, c6 = SIMPLIFIED_C

        surge_acceleration = (
            a1
            + a2 * sway**2
            + a3 * yaw_rate**2
            + a4 * surge * pwm_offset
            + a5 * surge**2 * sine**2
            + a6 * surge**2
            + a7 * surge**3
            + a8 * sway**2 * yaw_rate
        )
        sway_acceleration = (
            b1 * sway
            + b2 * surge * yaw_rate
            + b3 * surge**2 * sine * cosine
        )
        yaw_acceleration = (
            c1 * yaw_rate
            + c2 * yaw_rate**3
            + c3 * surge**2 * sine * cosine
            + c4 * surge * yaw_rate
            + c5 * sway**2 * sine**2
            + c6
            * surge
            * sway
            * yaw_rate
            * sine
            * cosine
        )

        return np.array(
            [
                surge_acceleration,
                sway_acceleration,
                yaw_acceleration,
            ]
        )


# 当前使用完整模型。切换到简化模型时，互换下面两行的注释状态。
ActiveS175Model = S175IdentifiedFull3DOF
# ActiveS175Model = S175IdentifiedSimplified3DOF
