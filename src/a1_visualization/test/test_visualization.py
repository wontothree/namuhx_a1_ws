"""Validate visualization installation and data paths without a display or Gazebo."""

from pathlib import Path
import runpy

from ament_index_python.packages import get_package_share_path
from launch_ros.actions import Node
import yaml

from a1_visualization import mppi


def test_rviz_launch_owns_one_process():
    """Attaching RViz must not start a second navigation or simulation stack."""
    share = get_package_share_path('a1_visualization')
    launch = runpy.run_path(str(share / 'launch/rviz.launch.py'))
    description = launch['generate_launch_description']()
    nodes = [action for action in description.entities if isinstance(action, Node)]
    assert len(nodes) == 1
    assert nodes[0].node_package == 'rviz2'


def test_display_contract():
    """Keep manual goals, sensor QoS and both MPPI visualizations wired."""
    config = get_package_share_path('a1_visualization') / 'rviz/a1_nav2.rviz'
    manager = yaml.safe_load(config.read_text())['Visualization Manager']
    assert manager['Global Options']['Fixed Frame'] == 'map'
    topics = {d['Topic']['Value']: d for d in manager['Displays'] if 'Topic' in d}
    assert topics['/map']['Topic']['Durability Policy'] == 'Transient Local'
    for name in ('/scan_front', '/scan_back'):
        assert topics[name]['Topic']['Reliability Policy'] == 'Best Effort'
    for name in ('/plan', '/optimal_trajectory'):
        assert topics[name]['Class'] == 'rviz_default_plugins/Path'
    assert topics['/trajectories']['Class'] == 'rviz_default_plugins/MarkerArray'
    assert [t['Topic']['Value'] for t in manager['Tools'] if 'Topic' in t] == ['/goal_pose']


def test_dashboard_resources():
    """Load the decoder and both web views from the installed Python package."""
    assert mppi.Sampling(1800, 80, 0.05, 100, 8).shape == (18, 10)
    root = Path(mppi.__file__).parent
    for name in ('mission_board/prediction.js', 'mission_board/index.html', 'viewer/viewer.js'):
        assert (root / name).is_file()
