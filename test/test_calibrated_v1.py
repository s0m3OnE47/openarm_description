"""Contracts for the calibrated bimanual entry next to the stock presets."""

import xml.etree.ElementTree as ET

import pytest
from support import expand, ROOT
import yaml


V1 = ROOT / 'assets/robot/openarm_v1.0'


def initial_positions(robot):
    path = "state_interface[@name='position']/param[@name='initial_value']"
    return {
        j.get('name'): float(j.findtext(path))
        for j in robot.findall('ros2_control/joint')
    }


def test_hanging_is_a_state_and_does_not_redefine_joints():
    """The preview, fake system, and true encoder frames must stay consistent."""
    args = {'version': 'v1.0', 'bimanual': True, 'can_fd': False}
    mock = expand(**args, ros2_control=True, use_fake_hardware=True)
    real = expand(**args, ros2_control=True, use_fake_hardware=False)
    model = expand(**args, ros2_control=False)
    assert model.get('name') == 'openarm'
    assert model.find("link[@name='camera_head']") is not None
    expected = yaml.safe_load((V1 / 'config/arm/hanging.yaml').read_text())
    actual = initial_positions(mock)
    assert len(actual) == 16
    assert {j: q for j, q in actual.items() if q} == expected
    assert initial_positions(real) == dict.fromkeys(actual, 0.0)
    for side in ('left', 'right'):
        shoulder = f'openarm_{side}_joint1'
        joint = model.find(f"joint[@name='{shoulder}']")
        assert joint.find('axis').get('xyz') == '0 0 1'
        yaw = float(joint.find('origin').get('rpy').split()[2])
        assert abs(yaw) == pytest.approx(0.878)
        assert actual[shoulder] == pytest.approx(-yaw)
        assert actual[f'openarm_{side}_joint4'] == pytest.approx(0.05)
        tcp = model.find(f"joint[@name='openarm_{side}_hand_tcp_joint']")
        assert float(tcp.find('origin').get(
            'xyz').split()[2]) == pytest.approx(0.09)
    for name, value in actual.items():
        limit = model.find(f"joint[@name='{name}']/limit")
        assert float(limit.get('lower')) <= value <= float(limit.get('upper'))
    for robot, plugin in ((mock, 'mock_components/GenericSystem'),
                          (real, 'openarm_hardware/OpenArm_v10HW')):
        systems = robot.findall('ros2_control')
        assert len(systems) == 2
        for system in systems:
            assert system.findtext('hardware/plugin') == plugin
            robot.remove(system)
        assert ET.tostring(robot) == ET.tostring(model)


def test_left_wrist_turns_the_way_the_robot_does():
    """Both wrists turn about +Y; the left one is not a mirrored axis."""
    model = expand(version='v1.0', bimanual=True, can_fd=False, ros2_control=False)
    for side in ('left', 'right'):
        joint = model.find(f"joint[@name='openarm_{side}_joint7']")
        assert joint.find('axis').get('xyz') == '0 1 0'
        limit = joint.find('limit')
        assert float(limit.get('lower')) == -float(limit.get('upper'))


def test_explicit_v1_preset_is_independent():
    """Stock components remain selectable without the local joint offset."""
    stock = expand(version='v1.0', robot_preset='default_bimanual')
    assert stock.find("link[@name='camera_head']") is None
    joint = stock.find("joint[@name='openarm_left_joint1']")
    assert float(joint.find('origin').get('rpy').split()[2]) == 0
