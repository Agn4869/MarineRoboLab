# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Check public Python documentation style."""

from ament_pep257.main import main
import pytest


@pytest.mark.linter
@pytest.mark.pep257
def test_pep257():
    """Run the PEP 257 documentation checker."""
    return_value = main(argv=['.', 'test'])
    assert return_value == 0, 'Found code style errors / warnings'
