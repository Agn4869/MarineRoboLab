# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Demonstrate wrapped degree angles in S175 heading control."""

import argparse
from pathlib import Path

import numpy as np

from simulation.control.pid import PIDController
from simulation.core.angles import shortest_angle_difference_rad
from simulation.core.simulator_3dof import (
    PlanarSimulator3DOF,
    SimulationState3DOF,
)
from simulation.dynamics.s175_identified_3dof import (
    S175IdentifiedFull3DOF,
    S175PwmRudderCommand,
)


def wrap_heading_deg(angle_deg):
    """Normalize a user-facing heading to the interval [0, 360)."""
    return float(angle_deg) % 360.0


def simulate_heading_control(
    initial_heading_deg,
    target_heading_deg,
    pwm_us,
    kp,
    rudder_limit_deg,
    duration_s,
    dt,
):
    """Run one S175 heading-control experiment and return histories."""
    # ==================== 1. 检查仿真输入 ====================
    if rudder_limit_deg <= 0.0:
        raise ValueError('rudder_limit_deg must be positive')
    if duration_s <= 0.0:
        raise ValueError('duration_s must be positive')
    if dt <= 0.0:
        raise ValueError('dt must be positive')

    # ==================== 2. 创建模型和控制器 ====================
    # S175 负责根据速度、PWM 和舵角计算加速度。
    # PlanarSimulator3DOF 负责运动学和数值积分。
    simulator = PlanarSimulator3DOF(
        S175IdentifiedFull3DOF()
    )

    # 当前示例只设置 Kp，所以它实际是带舵角限幅的 P 控制器。
    rudder_limit_rad = np.deg2rad(rudder_limit_deg)
    controller = PIDController(
        kp=kp,
        output_limits=(-rudder_limit_rad, rudder_limit_rad),
    )

    # ==================== 3. 设置初始状态 ====================
    # pose_ned = [north, east, heading]
    # velocity_frd = [surge u, sway v, yaw rate r]
    state = SimulationState3DOF(
        pose_ned=np.array(
            [0.0, 0.0, np.deg2rad(initial_heading_deg)]
        ),
        velocity_frd=np.zeros(3),
    )

    # ==================== 4. 准备仿真时间和记录数组 ====================
    target_heading = wrap_heading_deg(target_heading_deg)
    target_heading_rad = np.deg2rad(target_heading)
    step_count = int(round(duration_s / dt))
    time = np.arange(step_count + 1, dtype=float) * dt
    pose_history = np.empty((step_count + 1, 3), dtype=float)
    heading_history_deg = np.empty(step_count + 1, dtype=float)
    error_history_deg = np.empty(step_count + 1, dtype=float)
    rudder_history_deg = np.empty(step_count + 1, dtype=float)

    # ==================== 5. 开始固定步长仿真循环 ====================
    for index in range(step_count + 1):
        # ---------- 5.1 当前状态 -> 罗盘航向 ----------
        # 内部 heading 是弧度；控制示例使用 [0°, 360°) 航向。
        measured_heading = wrap_heading_deg(
            np.rad2deg(state.pose_ned[2])
        )

        # ---------- 5.2 目标航向和当前航向 -> 最短误差 ----------
        # 例如目标 10°、当前 350°，最短误差是 +20°。
        heading_error_rad = shortest_angle_difference_rad(
            target_heading_rad,
            state.pose_ned[2],
        )

        # ---------- 5.3 航向误差 -> 舵角命令 ----------
        rudder_command_rad = controller.update(heading_error_rad, dt)

        # ---------- 5.4 保存当前时刻的数据 ----------
        pose_history[index] = state.pose_ned
        heading_history_deg[index] = measured_heading
        error_history_deg[index] = np.rad2deg(heading_error_rad)
        rudder_history_deg[index] = np.rad2deg(rudder_command_rad)

        # 最后一个时刻只记录状态，不再继续推进。
        if index == step_count:
            break

        # ---------- 5.5 舵角和 PWM -> S175 模型命令 ----------
        # 控制器和动力学模型内部统一使用弧度。
        command = S175PwmRudderCommand(
            pwm_us=float(pwm_us),
            rudder_angle_rad=rudder_command_rad,
        )

        # ---------- 5.6 当前状态和命令 -> 下一时刻状态 ----------
        # step() 内部依次完成动力学、运动学和 Euler 积分。
        state = simulator.step(state, command, dt)

    # ==================== 6. 返回完整仿真历史 ====================
    return (
        time,
        pose_history,
        heading_history_deg,
        error_history_deg,
        rudder_history_deg,
        target_heading,
    )


def save_plot(
    time,
    pose_history,
    heading_history_deg,
    error_history_deg,
    rudder_history_deg,
    target_heading_deg,
    output_path,
    show,
):
    """Save trajectory and wrapped-angle histories using Matplotlib."""
    # ==================== 1. 加载可选画图库 ====================
    try:
        import matplotlib.pyplot as plt
    except ModuleNotFoundError as error:
        raise RuntimeError(
            'Matplotlib is not installed. Run: '
            'sudo apt install python3-matplotlib'
        ) from error

    # ==================== 2. 从状态历史提取坐标 ====================
    north = pose_history[:, 0]
    east = pose_history[:, 1]

    # ==================== 3. 创建轨迹和控制响应图 ====================
    figure, axes = plt.subplots(2, 2, figsize=(11, 8))

    axes[0, 0].plot(east, north)
    axes[0, 0].scatter(east[0], north[0], label='start')
    axes[0, 0].scatter(east[-1], north[-1], label='end')
    axes[0, 0].set_xlabel('East [m]')
    axes[0, 0].set_ylabel('North [m]')
    axes[0, 0].set_title('S175 heading-control trajectory')
    axes[0, 0].axis('equal')
    axes[0, 0].grid(True)
    axes[0, 0].legend()

    axes[0, 1].plot(time, heading_history_deg, label='heading')
    axes[0, 1].axhline(
        target_heading_deg,
        linestyle='--',
        label='target',
    )
    axes[0, 1].set_xlabel('Time [s]')
    axes[0, 1].set_ylabel('Heading [deg]')
    axes[0, 1].set_title('Wrapped heading [0, 360)')
    axes[0, 1].grid(True)
    axes[0, 1].legend()

    axes[1, 0].plot(time, error_history_deg)
    axes[1, 0].axhline(0.0, color='black', linewidth=0.8)
    axes[1, 0].set_xlabel('Time [s]')
    axes[1, 0].set_ylabel('Error [deg]')
    axes[1, 0].set_title('Shortest heading error [-180, 180)')
    axes[1, 0].grid(True)

    axes[1, 1].plot(time, rudder_history_deg)
    axes[1, 1].axhline(0.0, color='black', linewidth=0.8)
    axes[1, 1].set_xlabel('Time [s]')
    axes[1, 1].set_ylabel('Rudder [deg]')
    axes[1, 1].set_title('Controller output')
    axes[1, 1].grid(True)

    # ==================== 4. 保存并按需显示图片 ====================
    figure.tight_layout()
    output = Path(output_path).expanduser().resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output, dpi=160)

    if show:
        plt.show()
    else:
        plt.close(figure)

    return output


def parse_arguments():
    """Parse command-line experiment settings."""
    parser = argparse.ArgumentParser(
        description='Control S175 heading across the 0/360 boundary.',
    )
    parser.add_argument(
        '--initial-heading-deg',
        type=float,
        default=350.0,
    )
    parser.add_argument(
        '--target-heading-deg',
        type=float,
        default=10.0,
    )
    parser.add_argument('--pwm-us', type=float, default=1500.0)
    parser.add_argument('--kp', type=float, default=0.8)
    parser.add_argument(
        '--rudder-limit-deg',
        type=float,
        default=15.0,
    )
    parser.add_argument('--duration', type=float, default=60.0)
    parser.add_argument('--dt', type=float, default=0.01)
    parser.add_argument(
        '--output',
        default='s175_heading_control.png',
    )
    parser.add_argument(
        '--no-plot',
        action='store_true',
        help='Only simulate and print the result.',
    )
    parser.add_argument(
        '--show',
        action='store_true',
        help='Show the plot window after saving the PNG.',
    )
    return parser.parse_args()


def main():
    """Run the wrapped-heading control demonstration."""
    # ==================== 1. 命令行 -> 仿真参数 ====================
    arguments = parse_arguments()

    # ==================== 2. 仿真参数 -> 状态历史 ====================
    (
        time,
        pose_history,
        heading_history_deg,
        error_history_deg,
        rudder_history_deg,
        target_heading_deg,
    ) = simulate_heading_control(
        initial_heading_deg=arguments.initial_heading_deg,
        target_heading_deg=arguments.target_heading_deg,
        pwm_us=arguments.pwm_us,
        kp=arguments.kp,
        rudder_limit_deg=arguments.rudder_limit_deg,
        duration_s=arguments.duration,
        dt=arguments.dt,
    )

    # ==================== 3. 状态历史 -> 终端摘要 ====================
    print(
        f'initial heading: {heading_history_deg[0]:.3f} deg'
    )
    print(f'target heading: {target_heading_deg:.3f} deg')
    print(f'initial shortest error: {error_history_deg[0]:.3f} deg')
    print(f'initial rudder command: {rudder_history_deg[0]:.3f} deg')
    print(f'final heading: {heading_history_deg[-1]:.3f} deg')
    print(f'final heading error: {error_history_deg[-1]:.3f} deg')
    print(
        'final NED position [north m, east m]: '
        f'[{pose_history[-1, 0]:.3f}, {pose_history[-1, 1]:.3f}]'
    )

    # ==================== 4. 状态历史 -> 结果图片 ====================
    if not arguments.no_plot:
        output = save_plot(
            time=time,
            pose_history=pose_history,
            heading_history_deg=heading_history_deg,
            error_history_deg=error_history_deg,
            rudder_history_deg=rudder_history_deg,
            target_heading_deg=target_heading_deg,
            output_path=arguments.output,
            show=arguments.show,
        )
        print(f'plot saved to: {output}')


if __name__ == '__main__':
    main()
