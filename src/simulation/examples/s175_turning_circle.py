# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Run and plot a fixed-rudder S175 turning-circle experiment."""

import argparse
from pathlib import Path

import numpy as np

from simulation.core.simulator_3dof import (
    PlanarSimulator3DOF,
    SimulationState3DOF,
)
from simulation.dynamics.s175_identified_3dof import (
    S175IdentifiedFull3DOF,
    S175PwmRudderCommand,
)


def simulate_turning_circle(pwm_us, rudder_deg, duration_s, dt):
    """Return time and state histories for one fixed-rudder experiment."""
    # ==================== 1. 检查仿真输入 ====================
    if duration_s <= 0.0:
        raise ValueError('duration_s must be positive')
    if dt <= 0.0:
        raise ValueError('dt must be positive')

    # ==================== 2. 创建 S175 模型和积分器 ====================
    simulator = PlanarSimulator3DOF(
        S175IdentifiedFull3DOF()
    )

    # ==================== 3. 设置初始状态和固定命令 ====================
    # pose_ned = [north, east, heading]
    # velocity_frd = [surge u, sway v, yaw rate r]
    state = SimulationState3DOF(
        pose_ned=np.zeros(3),
        velocity_frd=np.zeros(3),
    )

    # 回转试验的 PWM 和舵角在整个仿真过程中保持不变。
    command = S175PwmRudderCommand(
        pwm_us=float(pwm_us),
        rudder_angle_rad=np.deg2rad(rudder_deg),
    )

    # ==================== 4. 准备仿真时间和记录数组 ====================
    step_count = int(round(duration_s / dt))
    time = np.arange(step_count + 1, dtype=float) * dt
    pose_history = np.empty((step_count + 1, 3), dtype=float)
    velocity_history = np.empty((step_count + 1, 3), dtype=float)
    pose_history[0] = state.pose_ned
    velocity_history[0] = state.velocity_frd

    # ==================== 5. 开始固定步长仿真循环 ====================
    for index in range(1, step_count + 1):
        # ---------- 5.1 当前状态和固定命令 -> 下一状态 ----------
        state = simulator.step(state, command, dt)

        # ---------- 5.2 保存下一时刻的位姿和速度 ----------
        pose_history[index] = state.pose_ned
        velocity_history[index] = state.velocity_frd

    # ==================== 6. 返回完整仿真历史 ====================
    return time, pose_history, velocity_history


def save_plot(
    time,
    pose_history,
    velocity_history,
    rudder_deg,
    output_path,
    show,
):
    """Save trajectory and state histories using optional Matplotlib."""
    # ==================== 1. 加载可选画图库 ====================
    try:
        import matplotlib.pyplot as plt
    except ModuleNotFoundError as error:
        raise RuntimeError(
            'Matplotlib is not installed. Run: '
            'sudo apt install python3-matplotlib'
        ) from error

    # ==================== 2. 从状态历史提取物理量 ====================
    north = pose_history[:, 0]
    east = pose_history[:, 1]
    heading_deg = np.rad2deg(pose_history[:, 2])
    surge = velocity_history[:, 0]
    sway = velocity_history[:, 1]
    yaw_rate_deg_s = np.rad2deg(velocity_history[:, 2])

    # ==================== 3. 创建轨迹和状态响应图 ====================
    figure, axes = plt.subplots(2, 2, figsize=(11, 8))

    trajectory_axis = axes[0, 0]
    trajectory_axis.plot(east, north, label='S175 trajectory')
    trajectory_axis.scatter(east[0], north[0], label='start')
    trajectory_axis.scatter(east[-1], north[-1], label='end')
    trajectory_axis.set_xlabel('East [m]')
    trajectory_axis.set_ylabel('North [m]')
    trajectory_axis.set_title(
        f'Fixed-rudder turn: {rudder_deg:.1f} deg'
    )
    trajectory_axis.axis('equal')
    trajectory_axis.grid(True)
    trajectory_axis.legend()

    axes[0, 1].plot(time, heading_deg)
    axes[0, 1].set_xlabel('Time [s]')
    axes[0, 1].set_ylabel('Heading [deg]')
    axes[0, 1].set_title('Heading')
    axes[0, 1].grid(True)

    axes[1, 0].plot(time, surge, label='surge u')
    axes[1, 0].plot(time, sway, label='sway v')
    axes[1, 0].set_xlabel('Time [s]')
    axes[1, 0].set_ylabel('Velocity [m/s]')
    axes[1, 0].set_title('Body velocity')
    axes[1, 0].grid(True)
    axes[1, 0].legend()

    axes[1, 1].plot(time, yaw_rate_deg_s)
    axes[1, 1].set_xlabel('Time [s]')
    axes[1, 1].set_ylabel('Yaw rate [deg/s]')
    axes[1, 1].set_title('Yaw rate')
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
        description='Run an S175 fixed-rudder turning experiment.',
    )
    parser.add_argument('--pwm-us', type=float, default=1500.0)
    parser.add_argument('--rudder-deg', type=float, default=5.0)
    parser.add_argument('--duration', type=float, default=60.0)
    parser.add_argument('--dt', type=float, default=0.01)
    parser.add_argument(
        '--output',
        default='s175_turning_circle.png',
    )
    parser.add_argument(
        '--no-plot',
        action='store_true',
        help='Only simulate and print the final state.',
    )
    parser.add_argument(
        '--show',
        action='store_true',
        help='Show the plot window after saving the PNG.',
    )
    return parser.parse_args()


def main():
    """Run the experiment, print its result and optionally draw a plot."""
    # ==================== 1. 命令行 -> 仿真参数 ====================
    arguments = parse_arguments()

    # ==================== 2. 仿真参数 -> 状态历史 ====================
    time, pose_history, velocity_history = simulate_turning_circle(
        pwm_us=arguments.pwm_us,
        rudder_deg=arguments.rudder_deg,
        duration_s=arguments.duration,
        dt=arguments.dt,
    )

    # ==================== 3. 状态历史 -> 终端摘要 ====================
    final_pose = pose_history[-1]
    final_velocity = velocity_history[-1]
    print(f'simulated steps: {len(time) - 1}')
    print(
        'final NED pose [north m, east m, heading deg]: '
        f'[{final_pose[0]:.3f}, {final_pose[1]:.3f}, '
        f'{np.rad2deg(final_pose[2]):.3f}]'
    )
    print(
        'final FRD velocity [u m/s, v m/s, r deg/s]: '
        f'[{final_velocity[0]:.3f}, {final_velocity[1]:.3f}, '
        f'{np.rad2deg(final_velocity[2]):.3f}]'
    )

    # ==================== 4. 状态历史 -> 结果图片 ====================
    if not arguments.no_plot:
        output = save_plot(
            time=time,
            pose_history=pose_history,
            velocity_history=velocity_history,
            rudder_deg=arguments.rudder_deg,
            output_path=arguments.output,
            show=arguments.show,
        )
        print(f'plot saved to: {output}')


if __name__ == '__main__':
    main()
