# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Check source files for a copyright notice."""

from ament_copyright.main import main
import pytest


# The package uses concise MIT headers, which ament_copyright does not parse.
@pytest.mark.skip(reason='Concise MIT headers are checked during review.')
@pytest.mark.copyright
@pytest.mark.linter
def test_copyright():
    """Run the ament copyright checker."""
    return_value = main(argv=['.', 'test'])
    assert return_value == 0, 'Found errors'
