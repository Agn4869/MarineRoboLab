# Copyright 2026 WangHR
# Licensed under the MIT License.

"""High-level depth-reference environment with an inner PID loop."""

from dataclasses import dataclass, field
import math

from marine_rl.common.scenario import (
    DepthScenario,
    DepthStatus,
    episode_info,
    evaluate_depth_status,
    initial_state_or_default,
)
from marine_rl.tasks.depth_reference_planning.action import (
    advance_reference,
)
from marine_rl.tasks.depth_reference_planning.observation import (
    build_observation,
    OBSERVATION_SIZE,
)
from marine_rl.tasks.depth_reference_planning.reward import compute_reward
from simulation.control.command_levels import DepthReference
from simulation.control.depth_pid_armsauv import (
    DepthPIDControllerArmsAUV,
)
from simulation.dynamics.armsauv_longitudinal import (
    ArmsAUVLongitudinalModel,
)


@dataclass(frozen=True)
class DepthReferencePlanningConfig:
    """Configure the slower reference policy and inner PID loop."""

    scenario: DepthScenario = field(default_factory=DepthScenario)
    control_substeps: int = 10
    maximum_reference_rate_m_s: float = 0.25
    pid_kp: float = 0.12
    pid_ki: float = 0.0
    pid_kd: float = 0.08
    reference_action_weight: float = 0.02

    def __post_init__(self):
        """Validate multi-rate and PID settings."""
        if not isinstance(self.scenario, DepthScenario):
            raise TypeError('scenario must be a DepthScenario')
        if (
            not isinstance(self.control_substeps, int)
            or self.control_substeps <= 0
        ):
            raise ValueError('control_substeps must be positive')
        values = (
            self.maximum_reference_rate_m_s,
            self.pid_kp,
            self.pid_ki,
            self.pid_kd,
            self.reference_action_weight,
        )
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('reference-planning settings must be finite')
        if self.maximum_reference_rate_m_s <= 0.0:
            raise ValueError('maximum reference rate must be positive')
        if any(value < 0.0 for value in values[1:]):
            raise ValueError(
                'PID gains and action weight must be non-negative'
            )

    @property
    def task(self):
        """Return the scenario under the former task property name."""
        return self.scenario

    @classmethod
    def from_mapping(cls, values):
        """Create a planning config from a JSON-compatible mapping."""
        if not isinstance(values, dict):
            raise TypeError('planning config values must be a mapping')
        payload = dict(values)
        scenario_values = payload.pop('scenario', {})
        payload['scenario'] = DepthScenario.from_mapping(
            scenario_values
        )
        return cls(**payload)


class DepthReferenceEnv:
    """Let a policy command depth-reference rate above a PID controller."""

    observation_size = OBSERVATION_SIZE
    action_size = 1

    def __init__(self, config=None, model=None, controller=None):
        """Store planning, plant and inner-loop dependencies."""
        self.config = config or DepthReferencePlanningConfig()
        if not isinstance(self.config, DepthReferencePlanningConfig):
            raise TypeError(
                'config must be a DepthReferencePlanningConfig'
            )
        self.scenario = self.config.scenario
        self.model = model or ArmsAUVLongitudinalModel()
        if not isinstance(self.model, ArmsAUVLongitudinalModel):
            raise TypeError('model must be an ArmsAUVLongitudinalModel')
        self.controller = controller or DepthPIDControllerArmsAUV(
            kp=self.config.pid_kp,
            ki=self.config.pid_ki,
            kd=self.config.pid_kd,
            stern_limit_rad=self.scenario.stern_limit_rad,
            propeller_force_n=self.scenario.propeller_force_n,
        )
        if not isinstance(
            self.controller,
            DepthPIDControllerArmsAUV,
        ):
            raise TypeError(
                'controller must be a DepthPIDControllerArmsAUV'
            )
        self._done = True

    @property
    def state(self):
        """Return the current deterministic plant state."""
        return self._state

    @property
    def reference_depth_m(self):
        """Return the high-level policy's current depth reference."""
        return self._reference_depth_m

    def reset(self, *, initial_state=None):
        """Start a multi-rate episode and return ``(observation, info)``."""
        self._state = initial_state_or_default(initial_state)
        self._reference_depth_m = self._state.depth_m
        self._previous_stern_rad = 0.0
        self._steps = 0
        self._physics_steps = 0
        self._status = DepthStatus(success_hold_steps=0)
        self._done = False
        self.controller.reset()
        observation = build_observation(
            self._state,
            self.scenario.target_depth_m,
            self._reference_depth_m,
            self._previous_stern_rad,
        )
        return observation, self._info()

    def step(self, action):
        """Advance one high-level decision and several PID plant steps."""
        if self._done:
            raise RuntimeError('reset must be called before step')

        rewards = []
        terminated = False
        stern_angle_rad = self._previous_stern_rad
        normalized_action = 0.0

        for _ in range(self.config.control_substeps):
            (
                normalized_action,
                reference_rate,
                self._reference_depth_m,
            ) = advance_reference(
                action,
                self._reference_depth_m,
                self.config.maximum_reference_rate_m_s,
                self.scenario,
            )
            reference = DepthReference(
                desired_depth_m=self._reference_depth_m,
                desired_depth_rate_m_s=reference_rate,
            )
            command = self.controller.update(
                reference,
                self._state,
                self.scenario.dt,
            )
            next_state = self.model.step(
                self._state,
                command,
                self.scenario.dt,
            )
            rewards.append(compute_reward(
                next_state,
                self.scenario.target_depth_m,
                command.stern_angle_rad,
                stern_angle_rad,
                normalized_action,
                self.config.reference_action_weight,
            ))
            self._state = next_state
            stern_angle_rad = command.stern_angle_rad
            self._physics_steps += 1
            self._status = evaluate_depth_status(
                self.scenario,
                self._state,
                self._status.success_hold_steps,
            )
            if self._status.termination_reason is not None:
                terminated = True
                break

        self._steps += 1
        reward = sum(rewards) / len(rewards)
        if self._status.success:
            reward += self.scenario.success_bonus
        truncated = (
            self._steps >= self.scenario.max_steps
            and not terminated
        )
        if truncated:
            self._status = DepthStatus(
                success_hold_steps=self._status.success_hold_steps,
                termination_reason='time_limit',
            )
        self._done = terminated or truncated
        self._previous_stern_rad = stern_angle_rad

        observation = build_observation(
            self._state,
            self.scenario.target_depth_m,
            self._reference_depth_m,
            self._previous_stern_rad,
        )
        return (
            observation,
            reward,
            terminated,
            truncated,
            self._info(),
        )

    def _info(self):
        info = episode_info(
            self.scenario,
            self._state,
            self._previous_stern_rad,
            self._status,
        )
        info.update({
            'reference_depth_m': self._reference_depth_m,
            'physics_steps': self._physics_steps,
        })
        return info


DepthReferenceTaskConfig = DepthReferencePlanningConfig
