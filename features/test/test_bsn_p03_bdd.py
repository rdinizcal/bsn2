"""Controlled central-hub inputs, without competing real sensor publishers."""
import unittest
import launch
import launch_ros.actions
import launch_testing.actions
import pytest
from harness import run_bdd_steps, wait_for_lifecycle_active


@pytest.mark.launch_test
def generate_test_description():
    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package="central_hub", executable="emergency_detection", name="central_hub_node",
            parameters=[{"frequency": "6.0", "component": "central_hub"}], output="screen"),
        launch_ros.actions.Node(
            package="system_monitor", executable="param_adapter", name="param_adapter", output="screen"),
        launch_testing.actions.ReadyToTest(),
    ])


class TestBsnP03(unittest.TestCase):
    def test_bdd_scenarios(self):
        pending = wait_for_lifecycle_active(("central_hub_node",))
        assert not pending, f"Hub not active: {pending}"
        result = run_bdd_steps("steps/test_bsn_p03.py")
        assert result.returncode == 0, "BSN-P03 failed; see scenario output"
