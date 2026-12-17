"""Run flake8 for the package's Python source."""

from ament_flake8.main import main_with_errors
import pytest


@pytest.mark.flake8
@pytest.mark.linter
def test_flake8():
    """Check Python style without starting ROS nodes."""
    return_code, errors = main_with_errors(argv=[])
    assert return_code == 0, 'Found %d code style errors:\n' % len(errors) + \
        '\n'.join(errors)
