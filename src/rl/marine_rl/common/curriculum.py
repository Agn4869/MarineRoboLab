# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Small evidence-driven curriculum for depth-control tasks."""

from dataclasses import dataclass

from marine_rl.common.metrics import EpisodeSummary


@dataclass(frozen=True)
class CurriculumStage:
    """Describe one training stage and its observable exit condition."""

    name: str
    purpose: str
    exit_condition: str


DEPTH_CURRICULUM = (
    CurriculumStage(
        name='reach',
        purpose='enter the target-depth band at least once',
        exit_condition='first_hit_step is available',
    ),
    CurriculumStage(
        name='hold',
        purpose='remain stable in the target band',
        exit_condition='episode terminates with success',
    ),
)


def recommend_depth_stage(summary):
    """Return the next minimal stage justified by one episode summary."""
    if not isinstance(summary, EpisodeSummary):
        raise TypeError('summary must be an EpisodeSummary')
    if summary.first_hit_step is None:
        return 'reach'
    if not summary.success:
        return 'hold'
    return 'complete'
