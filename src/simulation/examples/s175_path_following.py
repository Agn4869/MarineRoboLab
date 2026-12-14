# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Follow a local NED waypoint path with LOS, PID and the S175 model."""


# 读取命令行参数
import argparse

# 处理图片输出路径、创建文件夹等
from pathlib import Path

# 数组和向量 三角函数 角度与弧度转换
import numpy as np

from simulation.control.pid import PIDController
from simulation.core.angles import shortest_angle_difference_rad
from simulation.visualization.angles import unwrap_angle_sequence
from simulation.core.mission import MissionLifecycle
from simulation.core.simulator_3dof import (
    PlanarSimulator3DOF,
    SimulationState3DOF,
)
from simulation.core.trace import SignalTrace
from simulation.diagnostics.path_following import (
    summarize_path_following,
)
from simulation.dynamics.s175_identified_3dof import (
    S175IdentifiedFull3DOF,
    S175PwmRudderCommand,
)
from simulation.environment.current import ConstantCurrentNED
from simulation.environment.disturbance import (
    AccelerationDisturbance3DOF,
)
from simulation.guidance.alos import AdaptiveLineOfSightGuidance
from simulation.guidance.los import LineOfSightGuidance
from simulation.planning.waypoint_path import (
    Waypoint,
    WaypointPath,
    WaypointTracker,
)
from simulation.sensors.compass import (
    CompassNoiseConfig,
    CompassSensor,
)



# 在当前 30 m 航点、0.2 m/s 水流和罗盘扰动下，能够稳定完成路径。
# TUNED = tuned（英文原形：tune）调优完毕的

# 推进器基准PWM（微秒）代表固定前进推力，航速恒定
TUNED_S175_PWM_US = 1400.0

# 舵最大转角限制：±25°
TUNED_S175_RUDDER_LIMIT_DEG = 25.0

# 航向PID系数
TUNED_S175_HEADING_KP = 1.0
TUNED_S175_HEADING_KI = 0.0
TUNED_S175_HEADING_KD = 1.5

# 纯跟踪前视距离 L（lookahead，单位m）
# 制导核心参数：向前看路径上3米处的虚拟目标点。
# L越小：路径跟踪精度高，但容易震荡；L越大：行驶平滑，容易切航迹、抄近道。
TUNED_S175_LOOKAHEAD_M = 3.0

# 自适应前视距离增益
# 用于动态调整Lookahead：离路径远 → 缩短前视距离快速回航；贴近路径 → 拉长，行驶更平稳。
# 0代表完全禁用自适应，固定使用3m前视。
TUNED_S175_ADAPTIVE_GAIN = 0.04

# 自适应调节阈值门限（横向误差阈值，m）
TUNED_S175_ADAPTIVE_GATE_M = 1.0

# 航点切换距离（到达判定半径）
TUNED_S175_SWITCH_DISTANCE_M = 4.0


def default_waypoints():
    """Return one small NED path for the first closed-loop example."""
    return [
        Waypoint(0.0, 0.0, acceptance_radius_m=5.0),
        Waypoint(0.0, 30.0, acceptance_radius_m=5.0),
        Waypoint(30.0, 30.0, acceptance_radius_m=5.0),
        Waypoint(30.0, -30.0, acceptance_radius_m=5.0),
        Waypoint(-30.0, -30.0, acceptance_radius_m=5.0),
        Waypoint(-30.0, 0.0, acceptance_radius_m=5.0),
        Waypoint(-5.0, 0.0, acceptance_radius_m=5.0),
    ]


def simulate_path_following(
    waypoints,
    pwm_us,
    kp,
    ki,
    kd,
    rudder_limit_deg,
    lookahead_distance_m,
    initial_surge_m_s,
    duration_s,
    dt,
    switch_distance_m=TUNED_S175_SWITCH_DISTANCE_M,
    guidance_mode='alos',
    adaptive_gain=TUNED_S175_ADAPTIVE_GAIN,
    adaptive_gate_m=TUNED_S175_ADAPTIVE_GATE_M,
    current_speed_m_s=0.2,
    current_direction_deg=45.0,
    compass_noise_enabled=True,
    yaw_acceleration_disturbance_rad_s2=0.0,
):
    """Run an observable S175 path-following closed loop."""
    # ==================== 1. 检查仿真输入 ====================
    if duration_s <= 0.0:
        raise ValueError('持续时间必须是正')
    if dt <= 0.0:
        raise ValueError('dt必须是正数')
    if rudder_limit_deg <= 0.0:
        raise ValueError('舵角限幅必须是正')
    if switch_distance_m < 0.0:
        raise ValueError('切换距离必须是非负')
    if guidance_mode.lower() not in ('los', 'alos'):
        raise ValueError("制导模式选择 'los' 或 'alos'")

    # ==================== 2. 航点 -> 路径与航段跟踪器 ====================
    path = WaypointPath(waypoints)
    tracker = WaypointTracker(
        path,
        switch_distance_m=switch_distance_m,
    )

    # ==================== 3. 创建制导、控制和船舶模型 ====================
    if guidance_mode.lower() == 'alos':
        guidance = AdaptiveLineOfSightGuidance(
            lookahead_distance_m=lookahead_distance_m,
            adaptive_gain=adaptive_gain,
            adaptive_gate_m=adaptive_gate_m,
        )
    else:
        guidance = LineOfSightGuidance(lookahead_distance_m)
    rudder_limit_rad = np.deg2rad(rudder_limit_deg)
    heading_controller = PIDController(
        kp=kp,
        ki=ki,
        kd=kd,
        output_limits=(-rudder_limit_rad, rudder_limit_rad),
    )
    simulator = PlanarSimulator3DOF(
        S175IdentifiedFull3DOF()
    )
    current = ConstantCurrentNED(
        speed_m_s=current_speed_m_s,
        direction_heading_rad=np.deg2rad(current_direction_deg),
    )
    compass_config = (
        CompassNoiseConfig()
        if compass_noise_enabled
        else CompassNoiseConfig(
            variance_deg2=0.0,
            bias_deg=0.0,
        )
    )
    compass = CompassSensor(compass_config)
    disturbance = AccelerationDisturbance3DOF(
        yaw_rad_s2=yaw_acceleration_disturbance_rad_s2,
    )

    # ==================== 4. 设置初始状态 ====================
    # tracker 在这里只提供“当前第一航段”的路径几何信息；
    # 它并不接收、保存或推进船舶模型状态。
    # The tracker only supplies the active first-segment geometry here; it
    # does not receive, store, or advance vessel state.
    first_segment = tracker.current_segment

    # 首段位移 = 终点 NE 坐标 - 起点 NE 坐标。从起点指向终点的位移向量
    # First-segment displacement = end NE position - start NE position.
    first_displacement = (
        first_segment.end.position_ne - first_segment.start.position_ne
    )

    # NED 航向角从北轴指向东轴，因此 atan2(东向位移, 北向位移)。
    # NED heading is measured from north toward east, hence
    # atan2(east displacement, north displacement).
    # 默认首段 (0, 0) -> (0, 30) 的位移是 [0, 30]，所以初始航向
    # 是 atan2(30, 0) = pi/2，即向东，而不是 atan2(0, 0)。
    initial_heading_rad = np.arctan2(
        first_displacement[1],
        first_displacement[0],
    )
    # pose_ned = [north, east, heading]：前两项是世界坐标系中的位置，
    # 第三项才是航向角；负 north 表示向南，负 east 表示向西。
    # velocity_frd = [surge, sway, yaw_rate]：它位于船体 FRD 坐标系，
    # surge=0.4 表示沿船头前进。默认船头朝东，因此初速度也朝东。
    state = SimulationState3DOF(
        pose_ned=np.array(
            [
                waypoints[0].north_m,
                waypoints[0].east_m,
                initial_heading_rad,
            ],
            dtype=float,
        ),
        velocity_frd=np.array(
            [initial_surge_m_s, 0.0, 0.0],
            dtype=float,
        ),
    )

    # ==================== 5. 准备历史数据 ====================
    trace = SignalTrace()
    step_count = int(round(duration_s / dt))
    lifecycle = MissionLifecycle(max_duration_s=duration_s)
    mission_status = None

    # ==================== 6. 开始固定步长闭环 ====================
    for index in range(step_count):
        # ---------- 6.1 状态 -> 当前 North/East 位置 ----------
        # 循环开始时的 state 是当前采样时刻 t_k 的状态。
        # pose_ned[:2] 只切出 [north, east]，排除索引 2 的 heading；
        # 航段切换和 LOS 路径几何只需要平面位置。
        position_ne = state.pose_ned[:2]

        # ---------- 6.2 当前位置 -> 航点和航段切换 ----------
        # tracker 是航段进度跟踪器：它只判断是否应切换到下一航段，
        # 不计算期望方向，也不推进船舶动力学状态。
        tracker.update(position_ne)
        # evaluate 返回 None 表示任务继续；返回 MissionStatus 表示已经
        # 完成、超时或因其他终止条件结束，随后跳出闭环。
        mission_status = lifecycle.evaluate(
            elapsed_time_s=index * dt,
            step_count=index,
            completed=tracker.finished,
        )
        if mission_status is not None:
            break

        # ---------- 6.3 当前航段 -> LOS 期望 course ----------
        # lower() 把字符串统一转成小写，因此 ALOS、Alos 和 alos
        # 都会进入自适应 LOS 分支。
        if guidance_mode.lower() == 'alos':
            guidance_command = guidance.calculate(
                position_ne,
                tracker.current_segment,
                dt,
            )
        else:
            guidance_command = guidance.calculate(
                position_ne,
                tracker.current_segment,
            )

        # ---------- 6.4 V0 假设：期望 course 等于期望 heading ----------
        # 当前没有海流和侧滑；加入这些因素后，这个等式需要被替换。
        desired_heading_rad = guidance_command.desired_course_rad

        # ---------- 6.5 真实 heading -> 罗盘测量 ----------
        measured_heading_rad = compass.measure_heading_rad(
            true_heading_rad=state.pose_ned[2],
            simulation_time_s=index * dt,
            dt=dt,
        )

        # ---------- 6.6 航向误差 -> PID 舵角 ----------
        # 航向角是周期量，必须取 [-pi, pi] 内的最短转向误差。
        # 例如期望 359 deg、测量 0 deg 时，误差应是 -1 deg，
        # 而不是让船按 +359 deg 的方向几乎绕一整圈。
        error_rad = shortest_angle_difference_rad(
            desired_heading_rad,
            measured_heading_rad,
        )
        rudder_angle_rad = heading_controller.update(error_rad, dt)

        # ---------- 6.7 固定 PWM 和舵角 -> S175 命令 ----------
        command = S175PwmRudderCommand(
            pwm_us=float(pwm_us),
            rudder_angle_rad=rudder_angle_rad,
        )

        # ---------- 6.8 环境、动力学和积分 -> 下一时刻状态 ----------
        # step_result 是“本步结果包”，不是“新状态”的同义词：
        # - step_result.state 是积分后得到的 state_(k+1)；
        # - ground_velocity、course、sideslip 和 acceleration 等字段
        #   是用积分前的 state_k 与本步 command 计算出的中间量。
        step_result = simulator.step_observed(
            state,
            command,
            dt,
            current=current,
            acceleration_disturbance=disturbance,
        )

        # ---------- 6.9 抓取本步所有重要中间量 ----------
        # 这里记录的一整行对应 t_k：旧 pose/velocity、由它们产生的
        # 制导与控制量，以及 step_observed 在积分前计算的中间量。
        # 虽然这些中间量存放在 step_result 中，但它们并非新状态量。
        trace.record(
            time_s=index * dt,
            pose_ned=state.pose_ned,
            velocity_frd=state.velocity_frd,
            desired_course_rad=desired_heading_rad,
            measured_heading_rad=measured_heading_rad,
            cross_track_error_m=(
                guidance_command.cross_track_error_m
            ),
            rudder_angle_rad=rudder_angle_rad,
            segment_index=tracker.segment_index,
            ground_velocity_ned=step_result.ground_velocity_ned,
            current_velocity_ned=step_result.current_velocity_ned,
            course_rad=step_result.course_rad,
            sideslip_rad=step_result.sideslip_rad,
            estimated_sideslip_rad=getattr(
                guidance_command,
                'estimated_sideslip_rad',
                0.0,
            ),
            compass_noise_deg=compass.noise_deg,
            compass_bias_deg=compass.bias_deg,
            model_acceleration_frd=(
                step_result.model_acceleration_frd
            ),
            disturbance_acceleration_frd=(
                step_result.disturbance_acceleration_frd
            ),
            total_acceleration_frd=(
                step_result.total_acceleration_frd
            ),
        )
        # 记录完成后才把新状态交给下一轮；下一次循环中的 state
        # 才是当前 step_result.state，即 state_(k+1)。
        state = step_result.state

    # ==================== 7. 返回仿真结果 ====================
    if mission_status is None:
        mission_status = lifecycle.evaluate(
            elapsed_time_s=step_count * dt,
            step_count=step_count,
            completed=tracker.finished,
        )

    result = trace.as_dict()
    result.update({
        'final_state': state,
        'finished': tracker.finished,
        'termination_reason': mission_status.reason.value,
        'elapsed_time_s': mission_status.elapsed_time_s,
        'path': path,
        'trace': trace,
        'guidance_mode': guidance_mode.lower(),
    })
    return result


def save_plot(result, output_path, show):
    """Plot the path-following trajectory and key closed-loop signals."""
    # ==================== 1. 加载可选画图库 ====================
    try:
        import matplotlib.pyplot as plt
    except ModuleNotFoundError as error:
        raise RuntimeError(
            'Matplotlib is not installed. Run: '
            'sudo apt install python3-matplotlib'
        ) from error

    # ==================== 2. 读取仿真结果 ====================
    pose = result['pose_ned']
    time = result['time_s']
    waypoints = result['path'].waypoints
    waypoint_north = [point.north_m for point in waypoints]
    waypoint_east = [point.east_m for point in waypoints]

    # 控制和状态仍使用标准的包角范围；这里只为时间曲线建立连续视图，
    # 防止 179° -> -179° 被画成一条并不存在的竖直跳变。
    heading_continuous = unwrap_angle_sequence(pose[:, 2])
    desired_course_continuous = unwrap_angle_sequence(
        result['desired_course_rad']
    )
    ground_course_continuous = unwrap_angle_sequence(
        result['course_rad']
    )
    compass_continuous = unwrap_angle_sequence(
        result['measured_heading_rad']
    )

    # ==================== 3. 创建轨迹和闭环响应图 ====================
    figure, axes = plt.subplots(3, 2, figsize=(12, 11))

    axes[0, 0].plot(waypoint_east, waypoint_north, 'o--', label='path')
    axes[0, 0].plot(pose[:, 1], pose[:, 0], label='S175')
    axes[0, 0].set_xlabel('East [m]')
    axes[0, 0].set_ylabel('North [m]')
    axes[0, 0].set_title('NED waypoint path following')
    axes[0, 0].axis('equal')
    axes[0, 0].grid(True)
    axes[0, 0].legend()

    axes[0, 1].plot(
        time,
        np.rad2deg(heading_continuous),
        label='heading',
    )
    axes[0, 1].plot(
        time,
        np.rad2deg(desired_course_continuous),
        '--',
        label='desired course',
    )
    axes[0, 1].plot(
        time,
        np.rad2deg(ground_course_continuous),
        label='ground course',
    )
    axes[0, 1].plot(
        time,
        np.rad2deg(compass_continuous),
        ':',
        label='compass',
    )
    axes[0, 1].set_xlabel('Time [s]')
    axes[0, 1].set_ylabel('Angle [deg]')
    axes[0, 1].set_title('Heading and LOS command (continuous view)')
    axes[0, 1].grid(True)
    axes[0, 1].legend()

    axes[1, 0].plot(time, result['cross_track_error_m'])
    axes[1, 0].axhline(0.0, color='black', linewidth=0.8)
    axes[1, 0].set_xlabel('Time [s]')
    axes[1, 0].set_ylabel('Cross-track error [m]')
    axes[1, 0].set_title('LOS cross-track error')
    axes[1, 0].grid(True)

    axes[1, 1].plot(
        time,
        np.rad2deg(result['rudder_angle_rad']),
    )
    axes[1, 1].axhline(0.0, color='black', linewidth=0.8)
    axes[1, 1].set_xlabel('Time [s]')
    axes[1, 1].set_ylabel('Rudder [deg]')
    axes[1, 1].set_title('PID rudder command')
    axes[1, 1].grid(True)

    axes[2, 0].plot(
        time,
        np.rad2deg(result['sideslip_rad']),
        label='beta',
    )
    axes[2, 0].plot(
        time,
        np.rad2deg(result['estimated_sideslip_rad']),
        '--',
        label='hatAlpha',
    )
    axes[2, 0].set_xlabel('Time [s]')
    axes[2, 0].set_ylabel('Angle [deg]')
    axes[2, 0].set_title('Sideslip and ALOS estimate')
    axes[2, 0].grid(True)
    axes[2, 0].legend()

    acceleration = result['total_acceleration_frd']
    axes[2, 1].plot(time, acceleration[:, 0], label='u_dot')
    axes[2, 1].plot(time, acceleration[:, 1], label='v_dot')
    axes[2, 1].plot(time, acceleration[:, 2], label='r_dot')
    axes[2, 1].plot(
        time,
        result['disturbance_acceleration_frd'][:, 2],
        ':',
        label='yaw disturbance',
    )
    axes[2, 1].set_xlabel('Time [s]')
    axes[2, 1].set_ylabel('Acceleration')
    axes[2, 1].set_title('Model and injected acceleration')
    axes[2, 1].grid(True)
    axes[2, 1].legend()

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
    """Parse command-line settings for the path-following example."""
    parser = argparse.ArgumentParser(
        description='Follow NED waypoints using LOS, PID and S175.',
    )
    parser.add_argument(
        '--pwm-us',
        type=float,
        default=TUNED_S175_PWM_US,
    )
    parser.add_argument('--kp', type=float, default=TUNED_S175_HEADING_KP)
    parser.add_argument('--ki', type=float, default=TUNED_S175_HEADING_KI)
    parser.add_argument('--kd', type=float, default=TUNED_S175_HEADING_KD)
    parser.add_argument(
        '--rudder-limit-deg',
        type=float,
        default=TUNED_S175_RUDDER_LIMIT_DEG,
    )
    parser.add_argument(
        '--guidance',
        choices=('los', 'alos'),
        default='alos',
    )
    parser.add_argument(
        '--lookahead-distance-m',
        type=float,
        default=TUNED_S175_LOOKAHEAD_M,
    )
    parser.add_argument(
        '--adaptive-gain',
        type=float,
        default=TUNED_S175_ADAPTIVE_GAIN,
    )
    parser.add_argument(
        '--adaptive-gate-m',
        type=float,
        default=TUNED_S175_ADAPTIVE_GATE_M,
    )
    parser.add_argument(
        '--switch-distance-m',
        type=float,
        default=TUNED_S175_SWITCH_DISTANCE_M,
        help='Switch to the next segment this many metres before its end.',
    )
    parser.add_argument('--current-speed-m-s', type=float, default=0.2)
    parser.add_argument('--current-direction-deg', type=float, default=45.0)
    parser.add_argument(
        '--disable-compass-noise',
        action='store_true',
        help='Use true heading instead of noisy biased compass feedback.',
    )
    parser.add_argument(
        '--yaw-acceleration-disturbance-rad-s2',
        type=float,
        default=0.0,
        help=(
            'Add an explicit yaw-acceleration disturbance to the '
            'identified model.'
        ),
    )
    parser.add_argument('--initial-surge-m-s', type=float, default=0.4)
    parser.add_argument(
        '--timeout',
        '--duration',
        dest='duration',
        type=float,
        default=180.0,
        help='Maximum mission duration in seconds.',
    )
    parser.add_argument('--dt', type=float, default=0.01)
    parser.add_argument('--output', default='s175_path_following.png')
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
    """Run the minimal S175 waypoint path-following example."""
    # ==================== 1. 命令行 -> 仿真参数 ====================
    arguments = parse_arguments()

    # ==================== 2. 仿真参数 -> 闭环状态历史 ====================
    result = simulate_path_following(
        waypoints=default_waypoints(),
        pwm_us=arguments.pwm_us,
        kp=arguments.kp,
        ki=arguments.ki,
        kd=arguments.kd,
        rudder_limit_deg=arguments.rudder_limit_deg,
        lookahead_distance_m=arguments.lookahead_distance_m,
        initial_surge_m_s=arguments.initial_surge_m_s,
        duration_s=arguments.duration,
        dt=arguments.dt,
        switch_distance_m=arguments.switch_distance_m,
        guidance_mode=arguments.guidance,
        adaptive_gain=arguments.adaptive_gain,
        adaptive_gate_m=arguments.adaptive_gate_m,
        current_speed_m_s=arguments.current_speed_m_s,
        current_direction_deg=arguments.current_direction_deg,
        compass_noise_enabled=not arguments.disable_compass_noise,
        yaw_acceleration_disturbance_rad_s2=(
            arguments.yaw_acceleration_disturbance_rad_s2
        ),
    )

    # ==================== 3. 状态历史 -> 终端摘要 ====================
    final_state = result['final_state']
    print(f"path finished: {result['finished']}")
    print(f"termination reason: {result['termination_reason']}")
    print(f"simulation samples: {len(result['time_s'])}")
    print(
        'final NED pose [north m, east m, heading deg]: '
        f'[{final_state.pose_ned[0]:.3f}, '
        f'{final_state.pose_ned[1]:.3f}, '
        f'{np.rad2deg(final_state.pose_ned[2]):.3f}]'
    )
    print(
        'final FRD velocity [u m/s, v m/s, r rad/s]: '
        f'{final_state.velocity_frd}'
    )

    # ==================== 4. 状态历史 -> 控制效果诊断 ====================
    diagnostics = summarize_path_following(
        result,
        rudder_limit_rad=np.deg2rad(arguments.rudder_limit_deg),
    )
    metrics = diagnostics['metrics']
    print(
        'cross-track max/rms [m]: '
        f"{metrics['max_abs_cross_track_m']:.3f} / "
        f"{metrics['rms_cross_track_m']:.3f}"
    )
    print(
        'rudder saturation ratio: '
        f"{metrics['rudder_saturation_ratio']:.1%}"
    )
    print(
        'diagnostic findings: '
        + ', '.join(
            finding['code']
            for finding in diagnostics['findings']
        )
    )
    if len(result['time_s']) > 0:
        print(
            'final course / beta / hatAlpha / compass [deg]: '
            f"{np.rad2deg(result['course_rad'][-1]):.3f} / "
            f"{np.rad2deg(result['sideslip_rad'][-1]):.3f} / "
            f"{np.rad2deg(result['estimated_sideslip_rad'][-1]):.3f} / "
            f"{np.rad2deg(result['measured_heading_rad'][-1]):.3f}"
        )
        print(
            'recorded signals: '
            + ', '.join(result['trace'].names)
        )

    # ==================== 5. 状态历史 -> 结果图片 ====================
    if not arguments.no_plot:
        output = save_plot(
            result=result,
            output_path=arguments.output,
            show=arguments.show,
        )
        print(f'plot saved to: {output}')


if __name__ == '__main__':
    main()
