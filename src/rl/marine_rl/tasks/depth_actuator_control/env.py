# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Synchronous low-level environment with direct actuator actions."""

from marine_rl.common.scenario import (
    DepthScenario,
    DepthStatus,
    episode_info,
    evaluate_depth_status,
    initial_state_or_default,
)
from marine_rl.tasks.depth_actuator_control.action import (
    command_from_action,
)
from marine_rl.tasks.depth_actuator_control.observation import (
    build_observation,
    OBSERVATION_SIZE,
)
from marine_rl.tasks.depth_actuator_control.reward import compute_reward
from simulation.dynamics.armsauv_longitudinal import (
    ArmsAUVLongitudinalModel,
)


class DepthActuatorEnv:
    """Let a policy map depth state directly to a stern command."""

    observation_size = OBSERVATION_SIZE
    action_size = 1

    def __init__(self, scenario=None, model=None, config=None):
        """Store one scenario and a deterministic plant model."""
        if scenario is not None and config is not None:
            raise ValueError('pass scenario or config, not both')
        self.scenario = scenario or config or DepthScenario()
        if not isinstance(self.scenario, DepthScenario):
            raise TypeError('scenario must be a DepthScenario')
        self.model = model or ArmsAUVLongitudinalModel()
        if not isinstance(self.model, ArmsAUVLongitudinalModel):
            raise TypeError('model must be an ArmsAUVLongitudinalModel')
        self._done = True

    @property
    def config(self):
        """Return the scenario under the legacy config property name."""
        return self.scenario

    @property
    def state(self):
        """Return the current deterministic plant state."""
        return self._state

    def reset(self, *, initial_state=None):
        """Start an episode and return ``(observation, info)``."""
        self._state = initial_state_or_default(initial_state)
        self._steps = 0
        self._status = DepthStatus(success_hold_steps=0)
        self._previous_stern_rad = 0.0
        self._done = False
        observation = build_observation(
            self._state,
            self.scenario.target_depth_m,
            self._previous_stern_rad,
        )
        return observation, self._info()

    def step(self, action):
        """Apply one normalized stern action and advance one plant step."""
        if self._done:
            raise RuntimeError('reset must be called before step')

        _, command = command_from_action(action, self.scenario)
        next_state = self.model.step(
            self._state,
            command,
            self.scenario.dt,
        )
        reward = compute_reward(
            next_state,
            self.scenario.target_depth_m,
            command.stern_angle_rad,
            self._previous_stern_rad,
        )
        self._state = next_state
        self._steps += 1
        self._status = evaluate_depth_status(
            self.scenario,
            self._state,
            self._status.success_hold_steps,
        )
        terminated = self._status.termination_reason is not None
        truncated = self._steps >= self.scenario.max_steps and not terminated
        if self._status.success:
            reward += self.scenario.success_bonus
        if truncated:
            self._status = DepthStatus(
                success_hold_steps=self._status.success_hold_steps,
                termination_reason='time_limit',
            )
        self._done = terminated or truncated
        self._previous_stern_rad = command.stern_angle_rad

        observation = build_observation(
            self._state,
            self.scenario.target_depth_m,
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
        return episode_info(
            self.scenario,
            self._state,
            self._previous_stern_rad,
            self._status,
        )
