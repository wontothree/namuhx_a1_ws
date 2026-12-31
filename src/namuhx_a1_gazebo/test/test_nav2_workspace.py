"""Check installed assets and entry points without starting a simulator."""

import os
from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_prefix, get_package_share_path

from namuhx_a1_gazebo import nav2


PACKAGE = 'namuhx_a1_gazebo'


def test_entry_points_and_launches():
    executables = Path(get_package_prefix(PACKAGE)) / 'lib' / PACKAGE
    for name in ('train', 'test', 'debug', 'actor_collision', 'gz_spawner', 'nav2'):
        assert os.access(executables / name, os.X_OK)
    share = get_package_share_path(PACKAGE)
    for name in ('nav2_launch_small_house.py', 'small_house_sim.launch.py', 'sim.launch.py'):
        assert (share / 'launch' / name).is_file()
    for name in ('track.yaml', 'maps/home2.yaml', 'worlds/small_house.world'):
        assert (share / 'tracks/circle_track' / name).is_file()


def test_small_house_resources():
    resources = get_package_share_path(PACKAGE) / 'small_house'
    model = get_package_share_path('namuhx-a1')
    assert (model / 'urdf/a1.xacro').is_file()
    assert (model / 'meshes/base.stl').is_file()
    roots = {'small_house': resources, PACKAGE: Path(nav2.__file__).parent}
    for entry in (resources / 'deploy/source-files.txt').read_text().splitlines():
        prefix, name = entry.split('/', 1)
        if prefix in roots:
            assert (roots[prefix] / name).is_file(), entry


def test_help_outside_workspace(tmp_path):
    executable = Path(get_package_prefix(PACKAGE)) / 'lib' / PACKAGE / 'nav2'
    result = subprocess.run(
        [executable, '--help'], check=True, text=True, capture_output=True,
        cwd=tmp_path, timeout=10, env=dict(os.environ, XDG_CACHE_HOME=str(tmp_path)),
    )
    assert 'Gazebo Harmonic' in result.stdout
    assert not (tmp_path / PACKAGE).exists()
