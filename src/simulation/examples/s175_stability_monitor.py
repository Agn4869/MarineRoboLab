# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Demonstrate automatic divergence alarms during S175 simulation."""

import argparse

import numpy as np

from simulation.core.simulator_3dof import (
    PlanarSimulator3DOF,
    SimulationState3DOF,
)
from simulation.core.stability import (
    ModelStabilityError,
    ModelStabilityMonitor3DOF,
)
from simulation.dynamics.s175_identified_3dof import (
    S175IdentifiedFull3DOF,
    S175PwmRudderCommand,
)


def parse_arguments():
    """Parse monitor limits and experiment settings."""
    # ==================== 定义命令行参数 ====================
    parser = argparse.ArgumentParser(
        description='Run S175 with runtime model-stability alarms.',
    )
    parser.add_argument('--pwm-us', type=float, default=1500.0)
    parser.add_argument('--rudder-deg', type=float, default=5.0)
    parser.add_argument('--duration', type=float, default=10.0)
    parser.add_argument('--dt', type=float, default=0.01)
    parser.add_argument(
        '--max-surge',
        type=float,
        default=0.5,
        help='Maximum permitted absolute surge velocity in m/s.',
    )
    return parser.parse_args()


def main():
    """Run S175 until completion or the first stability alarm."""
    # ==================== 1. 命令行 -> 仿真参数 ====================
    arguments = parse_arguments()

    # ==================== 2. 创建稳定性监视器 ====================
    # 分别限制 [u, v, r] 和 [u_dot, v_dot, r_dot]。
    monitor = ModelStabilityMonitor3DOF(
        velocity_limits_frd=(
            arguments.max_surge,
            2.0,
            np.deg2rad(60.0),
        ),
        acceleration_limits_frd=(
            20.0,
            20.0,
            np.deg2rad(500.0),
        ),
        action='raise',
    )

    # ==================== 3. 创建 S175 模型和积分器 ====================
    # 监视器挂在积分器上，每个仿真步都会自动检查一次。
    simulator = PlanarSimulator3DOF(
        S175IdentifiedFull3DOF(),
        stability_monitor=monitor,
    )

    # ==================== 4. 设置初始状态和固定命令 ====================
    state = SimulationState3DOF(
        pose_ned=np.zeros(3),
        velocity_frd=np.zeros(3),
    )
    command = S175PwmRudderCommand(
        pwm_us=arguments.pwm_us,
        rudder_angle_rad=np.deg2rad(arguments.rudder_deg),
    )

    # ==================== 5. 计算需要执行的仿真步数 ====================
    step_count = int(round(arguments.duration / arguments.dt))

    # ==================== 6. 开始固定步长仿真循环 ====================
    try:
        for _ in range(step_count):
            # 当前状态和固定命令 -> 下一状态 -> 自动稳定性检查。
            state = simulator.step(state, command, arguments.dt)
    except ModelStabilityError as error:
        # ==================== 7A. 发现异常 -> 报警并停止 ====================
        print('STABILITY ALARM')
        print(error)
        return

    # ==================== 7B. 正常结束 -> 打印最终状态 ====================
    print('Simulation completed without a stability alarm.')
    print(
        'Final FRD velocity [u, v, r]: '
        f'{state.velocity_frd}'
    )


if __name__ == '__main__':
    main()
