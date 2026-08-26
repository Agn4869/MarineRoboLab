# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Check Python source style with flake8."""

from ament_flake8.main import main_with_errors
import pytest


@pytest.mark.flake8
@pytest.mark.linter
def test_flake8():
    """Run flake8 and report all style errors."""
    return_code, errors = main_with_errors(argv=[])
    assert return_code == 0, (
        'Found %d code style errors / warnings:\n' % len(errors)
        + '\n'.join(errors)
    )
