import subprocess
from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
START_SCRIPT = PACKAGE_ROOT / 'scripts' / 'start_d_task_follow.sh'
SERVICE_UNIT = PACKAGE_ROOT / 'systemd' / 'd-task-follow.service'
SERVO_SCRIPT = PACKAGE_ROOT / 'scripts' / 'servo_driver_node'


def test_start_script_is_valid_and_uses_required_environment():
    subprocess.run(['/bin/bash', '-n', str(START_SCRIPT)], check=True)
    content = START_SCRIPT.read_text(encoding='utf-8')

    setup_files = [
        '/opt/ros/humble/setup.bash',
        '/home/banana/fastlio_ws/install/setup.bash',
        '/home/banana/depth_ws-main/install/setup.bash',
    ]
    positions = [content.index(path) for path in setup_files]
    assert positions == sorted(positions)
    assert '/dev/i2c-2' in content
    assert 'usb-1a86_USB_Serial-if00-port0' in content
    assert 'usb-muselab-tech.com_CMSIS-DAP' in content
    assert 'RADAR_INTERFACE:-enp1s0' in content
    assert 'RADAR_HOST_CIDR:-192.168.2.50/24' in content
    assert 'RADAR_READY_TIMEOUT_S:-120' in content
    assert 'ip -4 -o address show dev' in content
    assert 'Startup warning - missing devices:' in content
    assert 'Startup warning - missing radar address:' in content
    assert 'Waiting for required devices:' not in content
    assert 'Waiting for radar address:' not in content
    assert 'exec ros2 launch d_task_follow_control d_task_follow.launch.py' in content
    assert 'radar_ready_timeout_s:="${RADAR_READY_TIMEOUT_S}"' in content


def test_systemd_unit_runs_as_banana_and_stops_ros_cleanly():
    content = SERVICE_UNIT.read_text(encoding='utf-8')

    assert 'After=network-online.target' in content
    assert 'User=banana' in content
    assert 'SupplementaryGroups=dialout i2c plugdev' in content
    assert 'Restart=on-failure' in content
    assert 'RestartSec=5s' in content
    assert 'KillSignal=SIGINT' in content
    assert 'KillMode=control-group' in content
    assert 'Environment=RADAR_READY_TIMEOUT_S=120' in content
    assert (
        'ExecStart=/bin/bash /home/banana/depth_ws-main/install/'
        'd_task_follow_control/lib/d_task_follow_control/'
        'start_d_task_follow.sh'
    ) in content


def test_servo_entrypoint_uses_system_python_without_virtualenv():
    content = SERVO_SCRIPT.read_text(encoding='utf-8')

    assert content.startswith('#!/usr/bin/python3\n')
    assert '.venv' not in content
