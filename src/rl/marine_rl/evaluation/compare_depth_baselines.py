# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Run low-level and high-level deterministic depth baselines."""

import argparse
import json
from pathlib import Path

from marine_rl.common.metrics import summarize_episode
from marine_rl.common.scenario import DepthScenario
from marine_rl.evaluation.rollout import rollout
from marine_rl.policies.baselines import (
    DepthActuatorPolicy,
    DepthReferencePolicy,
)
from marine_rl.tasks.depth_actuator_control.env import DepthActuatorEnv
from marine_rl.tasks.depth_reference_planning.env import (
    DepthReferenceEnv,
    DepthReferencePlanningConfig,
)


def evaluate_depth_baselines(scenario=None):
    """Return comparable summaries for direct and reference control."""
    scenario = scenario or DepthScenario()
    direct_rows = rollout(
        DepthActuatorEnv(scenario=scenario),
        DepthActuatorPolicy(),
    )
    reference_rows = rollout(
        DepthReferenceEnv(
            config=DepthReferencePlanningConfig(scenario=scenario),
        ),
        DepthReferencePolicy(),
    )
    arguments = {
        'target_depth_m': scenario.target_depth_m,
        'tolerance_m': scenario.success_depth_tolerance_m,
    }
    return {
        'direct_actuator': summarize_episode(
            direct_rows,
            **arguments,
        ).as_dict(),
        'reference_pid': summarize_episode(
            reference_rows,
            **arguments,
        ).as_dict(),
    }


def main(argv=None):
    """Parse an optional scenario file and print JSON summaries."""
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', type=Path)
    arguments = parser.parse_args(argv)
    scenario = None
    if arguments.config is not None:
        with arguments.config.open(encoding='utf-8') as stream:
            scenario = DepthScenario.from_mapping(json.load(stream))
    print(json.dumps(
        evaluate_depth_baselines(scenario),
        ensure_ascii=False,
        indent=2,
    ))


if __name__ == '__main__':
    main()
