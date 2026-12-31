"""Exercise the installed navigation package with only its ROS dependencies."""

import ast
from pathlib import Path

from ament_index_python.packages import get_package_share_path
import pytest
import yaml

from navigation_manager import config


def test_standalone_package():
    share = get_package_share_path('navigation_manager')
    assert config.mission_binary().is_file()
    assert all(p.is_file() for p in config.PROFILES)
    forbidden = {'self_drive_sim', 'namuhx_a1_gazebo', 'a1_visualization',
                 'ros_gz_interfaces', 'gazebo_msgs', 'gz', 'viser'}
    for base in (Path(config.__file__).parent, share / 'launch'):
        for file in base.rglob('*.py'):
            for node in ast.walk(ast.parse(file.read_bytes())):
                if isinstance(node, ast.Import):
                    names = [entry.name for entry in node.names]
                elif isinstance(node, ast.ImportFrom):
                    names = [node.module or '']
                else:
                    continue
                assert not {name.split('.')[0] for name in names} & forbidden, file


def test_config_is_scoped_to_one_launch(tmp_path):
    path = tmp_path / 'example.yaml'
    path.write_text('image: example.pgm\n')
    config.build_nav_params(tmp_path, path, 350, use_sim_time=False, mppi_traces=True)
    params = yaml.safe_load((tmp_path / 'nav2.yaml').read_text())
    for key, node in params.items():
        assert node.get(key, node)['ros__parameters']['use_sim_time'] is False
    assert params['map_server']['ros__parameters']['yaml_filename'] == str(path)
    assert params['bt_navigator']['ros__parameters']['default_server_timeout'] == 350
    controller = params['controller_server']['ros__parameters']['FollowPath']
    assert controller['visualize']
    assert controller['TrajectoryVisualizer']['trajectory_step'] == 100
    assert controller['TrajectoryVisualizer']['time_step'] == 8
    original = config.navigation_parameters(path)
    assert original['controller_server']['ros__parameters']['use_sim_time']
    assert not original['controller_server']['ros__parameters']['FollowPath']['visualize']
    with pytest.raises(FileExistsError):
        config.build_nav_params(tmp_path, path)


def test_reject_invalid_inputs(tmp_path):
    with pytest.raises(FileNotFoundError):
        config.navigation_parameters(tmp_path / 'unknown.yaml')
    with pytest.raises(ValueError):
        config.navigation_parameters(tmp_path)
    path = tmp_path / 'map.yaml'
    path.touch()
    with pytest.raises(ValueError):
        config.navigation_parameters(path, 0)
