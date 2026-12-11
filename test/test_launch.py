"""bridge.launch.py reads the calibration offsets from the yaml for the drive sliders.

Needs ROS 2 (launch_ros), so it runs in the container (skipped elsewhere)."""
import importlib.util
import math
from pathlib import Path

import pytest

pytest.importorskip('launch_ros')

ROOT = Path(__file__).resolve().parents[1]


def load_bridge_launch():
    spec = importlib.util.spec_from_file_location('bridge_launch', ROOT / 'launch' / 'bridge.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_slider_zeros_from_the_shipped_config_are_the_stand_pose():
    zeros = load_bridge_launch().slider_zeros_from_config(ROOT / 'config' / 'bridge.yaml')
    assert zeros['R1'] == pytest.approx(math.radians(135))
    assert zeros['R3'] == pytest.approx(math.radians(180))


def test_slider_zeros_follow_the_offsets_in_the_config(tmp_path):
    cfg = tmp_path / 'bridge.yaml'
    cfg.write_text('coconut_bridge:\n  ros__parameters:\n'
                   '    zero_offsets_deg: [5, 0, 0, 0, 0, 0, 0, 0]\n')
    zeros = load_bridge_launch().slider_zeros_from_config(cfg)
    assert zeros['R1'] == pytest.approx(math.radians(130))
