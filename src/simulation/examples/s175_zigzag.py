# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Run and plot a heading-triggered S175 zigzag experiment."""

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


def simulate_zigzag(
    pwm_us,
    rudder_deg,
    switch_heading_deg,
    duration_s,
    dt,
):
    """Return histories for a heading-triggered zigzag experiment."""
    # ==================== 1. 检查仿真输入 ====================
    if rudder_deg <= 0.0:
        raise ValueError('rudder_deg must be positive')
    if switch_heading_deg <= 0.0:
        raise ValueError('switch_heading_deg must be positive')
    if duration_s <= 0.0:
        raise ValueError('duration_s must be positive')
    if dt <= 0.0:
        raise ValueError('dt must be positive')

    # ==================== 2. 创建 S175 模型和积分器 ====================
    simulator = PlanarSimulator3DOF(
        S175IdentifiedFull3DOF()
    )

    # ==================== 3. 设置初始状态 ====================
    # 船从 NED 原点、零航向和静止状态开始运动。
    state = SimulationState3DOF(
        pose_ned=np.zeros(3),
        velocity_frd=np.zeros(3),
    )

    # ==================== 4. 准备仿真时间和记录数组 ====================
    step_count = int(round(duration_s / dt))
    time = np.arange(step_count + 1, dtype=float) * dt
    pose_history = np.empty((step_count + 1, 3), dtype=float)
    velocity_history = np.empty((step_count + 1, 3), dtype=float)
    rudder_history_deg = np.empty(step_count + 1, dtype=float)

    pose_history[0] = state.pose_ned
    velocity_history[0] = state.velocity_frd

    # ==================== 5. 设置 Z 字操舵状态 ====================
    # 首先施加正舵；达到正航向阈值后换负舵，反之亦然。
    current_rudder_deg = float(rudder_deg)
    rudder_history_deg[0] = current_rudder_deg
    positive_limit = np.deg2rad(switch_heading_deg)
    negative_limit = -positive_limit
    switch_events = []

    # ==================== 6. 开始固定步长仿真循环 ====================
    for index in range(1, step_count + 1):
        # ---------- 6.1 当前舵角和 PWM -> S175 模型命令 ----------
        command = S175PwmRudderCommand(
            pwm_us=float(pwm_us),
            rudder_angle_rad=np.deg2rad(current_rudder_deg),
        )

        # ---------- 6.2 当前状态和命令 -> 下一状态 ----------
        state = simulator.step(state, command, dt)

        # ---------- 6.3 保存下一时刻的状态和本次舵角 ----------
        pose_history[index] = state.pose_ned
        velocity_history[index] = state.velocity_frd
        rudder_history_deg[index] = current_rudder_deg

        # ---------- 6.4 读取新航向并判断是否需要换舵 ----------
        heading = state.pose_ned[2]
        should_switch_negative = (
            current_rudder_deg > 0.0
            and heading >= positive_limit
        )
        should_switch_positive = (
            current_rudder_deg < 0.0
            and heading <= negative_limit
        )

        # ---------- 6.5 达到阈值 -> 切换舵角方向 ----------
        if should_switch_negative:
            current_rudder_deg = -float(rudder_deg)
            switch_events.append(
                (time[index], np.rad2deg(heading), current_rudder_deg)
            )
        elif should_switch_positive:
            current_rudder_deg = float(rudder_deg)
            switch_events.append(
                (time[index], np.rad2deg(heading), current_rudder_deg)
            )

    # ==================== 7. 返回完整仿真历史 ====================
    return (
        time,
        pose_history,
        velocity_history,
        rudder_history_deg,
        switch_events,
    )


def save_plot(
    time,
    pose_history,
    velocity_history,
    rudder_history_deg,
    switch_heading_deg,
    output_path,
    show,
):
    """Save zigzag trajectory and response histories using Matplotlib."""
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
    yaw_rate_deg_s = np.rad2deg(velocity_history[:, 2])

    # ==================== 3. 创建轨迹和操舵响应图 ====================
    figure, axes = plt.subplots(2, 2, figsize=(11, 8))

    axes[0, 0].plot(east, north)
    axes[0, 0].scatter(east[0], north[0], label='start')
    axes[0, 0].scatter(east[-1], north[-1], label='end')
    axes[0, 0].set_xlabel('East [m]')
    axes[0, 0].set_ylabel('North [m]')
    axes[0, 0].set_title('S175 zigzag trajectory')
    axes[0, 0].axis('equal')
    axes[0, 0].grid(True)
    axes[0, 0].legend()

    axes[0, 1].plot(time, heading_deg, label='heading')
    axes[0, 1].axhline(
        switch_heading_deg,
        linestyle='--',
        label='switch limits',
    )
    axes[0, 1].axhline(-switch_heading_deg, linestyle='--')
    axes[0, 1].set_xlabel('Time [s]')
    axes[0, 1].set_ylabel('Heading [deg]')
    axes[0, 1].set_title('Heading response')
    axes[0, 1].grid(True)
    axes[0, 1].legend()

    axes[1, 0].step(time, rudder_history_deg, where='post')
    axes[1, 0].set_xlabel('Time [s]')
    axes[1, 0].set_ylabel('Rudder [deg]')
    axes[1, 0].set_title('Rudder command')
    axes[1, 0].grid(True)

    axes[1, 1].plot(time, surge, label='surge [m/s]')
    axes[1, 1].plot(
        time,
        yaw_rate_deg_s,
        label='yaw rate [deg/s]',
    )
    axes[1, 1].set_xlabel('Time [s]')
    axes[1, 1].set_title('Velocity response')
    axes[1, 1].grid(True)
    axes[1, 1].legend()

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
        description='Run an S175 heading-triggered zigzag experiment.',
    )
    parser.add_argument('--pwm-us', type=float, default=1500.0)
    parser.add_argument('--rudder-deg', type=float, default=10.0)
    parser.add_argument(
        '--switch-heading-deg',
        type=float,
        default=10.0,
    )
    parser.add_argument('--duration', type=float, default=180.0)
    parser.add_argument('--dt', type=float, default=0.01)
    parser.add_argument('--output', default='s175_zigzag.png')
    parser.add_argument(
        '--no-plot',
        action='store_true',
        help='Only simulate and print switching events.',
    )
    parser.add_argument(
        '--show',
        action='store_true',
        help='Show the plot window after saving the PNG.',
    )
    return parser.parse_args()


def main():
    """Run the zigzag experiment and print each rudder switch."""
    # ==================== 1. 命令行 -> 仿真参数 ====================
    arguments = parse_arguments()

    # ==================== 2. 仿真参数 -> 状态和换舵历史 ====================
    (
        time,
        pose_history,
        velocity_history,
        rudder_history_deg,
        switch_events,
    ) = simulate_zigzag(
        pwm_us=arguments.pwm_us,
        rudder_deg=arguments.rudder_deg,
        switch_heading_deg=arguments.switch_heading_deg,
        duration_s=arguments.duration,
        dt=arguments.dt,
    )

    # ==================== 3. 换舵历史 -> 终端摘要 ====================
    print(f'simulated steps: {len(time) - 1}')
    print(f'rudder switches: {len(switch_events)}')
    for switch_time, heading_deg, next_rudder_deg in switch_events:
        print(
            f't={switch_time:7.2f} s, '
            f'heading={heading_deg:7.3f} deg, '
            f'next rudder={next_rudder_deg:6.1f} deg'
        )

    final_pose = pose_history[-1]
    print(
        'final NED pose [north m, east m, heading deg]: '
        f'[{final_pose[0]:.3f}, {final_pose[1]:.3f}, '
        f'{np.rad2deg(final_pose[2]):.3f}]'
    )

    # ==================== 4. 状态历史 -> 结果图片 ====================
    if not arguments.no_plot:
        output = save_plot(
            time=time,
            pose_history=pose_history,
            velocity_history=velocity_history,
            rudder_history_deg=rudder_history_deg,
            switch_heading_deg=arguments.switch_heading_deg,
            output_path=arguments.output,
            show=arguments.show,
        )
        print(f'plot saved to: {output}')


if __name__ == '__main__':
    main()
