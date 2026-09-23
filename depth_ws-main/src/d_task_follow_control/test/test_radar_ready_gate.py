import runpy
import time
from pathlib import Path
from types import SimpleNamespace

import pytest
import rclpy
from std_msgs.msg import Bool

from d_task_follow_control.radar_ready_gate import RadarReadyGate


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
LAUNCH_FUNCTIONS = runpy.run_path(
    str(PACKAGE_ROOT / 'launch' / 'd_task_follow.launch.py'))
START_MISSION_NODES = LAUNCH_FUNCTIONS['_start_mission_nodes']


def setup_module():
    rclpy.init()


def teardown_module():
    rclpy.shutdown()


def test_gate_ignores_false_and_releases_on_true():
    node = RadarReadyGate()
    try:
        node._on_ready(Bool(data=False))
        assert node.exit_code is None

        node._on_ready(Bool(data=True))
        assert node.exit_code == 0
    finally:
        node.destroy_node()


def test_gate_fails_after_timeout():
    node = RadarReadyGate()
    try:
        node._started_at = time.monotonic() - node._timeout_s - 1.0
        node._check_timeout()
        assert node.exit_code == 1
    finally:
        node.destroy_node()


def test_launch_releases_nodes_only_after_successful_gate_exit():
    mission_nodes = [object(), object()]

    result = START_MISSION_NODES(
        SimpleNamespace(returncode=0),
        SimpleNamespace(is_shutdown=False),
        mission_nodes,
    )
    assert result == mission_nodes

    with pytest.raises(RuntimeError, match='exited with code 1'):
        START_MISSION_NODES(
            SimpleNamespace(returncode=1),
            SimpleNamespace(is_shutdown=False),
            mission_nodes,
        )


def test_gate_exit_during_shutdown_does_not_release_nodes():
    result = START_MISSION_NODES(
        SimpleNamespace(returncode=-2),
        SimpleNamespace(is_shutdown=True),
        [object()],
    )
    assert result == []
