# Copyright 2026 WangHR
# Licensed under the MIT License.

"""ROS-independent topic matching."""

import re


def _topic_pattern(template: str) -> re.Pattern:
    if template.count('{vessel_id}') != 1:
        raise ValueError(
            'topic template must contain exactly one {vessel_id}'
        )
    prefix, suffix = template.split('{vessel_id}')
    return re.compile(
        rf'^{re.escape(prefix)}(?P<vessel_id>[^/]+){re.escape(suffix)}$'
    )


def _vessel_id_from_topic(template: str, topic_name: str) -> str | None:
    """Extract one vessel ID from a topic matching the configured template."""
    match = _topic_pattern(template).fullmatch(topic_name)
    if match is None:
        return None
    vessel_id = match.group('vessel_id').strip()
    return vessel_id or None
