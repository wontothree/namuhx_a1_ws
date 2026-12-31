"""Assemble the per-run Nav2 profile without editing its source files."""

from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_path
import yaml


PROJECT = get_package_share_path('navigation_manager') / 'config'
LOCALIZATION = PROJECT / 'localization/amcl.yaml'
PROFILES = (
    LOCALIZATION,
    PROJECT / 'navigation/planning.yaml',
    PROJECT / 'perception/costmaps.yaml',
    PROJECT / 'navigation/behavior.yaml',
    PROJECT / 'control/velocity.yaml',
)
MPPI_SAMPLING = {'trajectory_step': 100, 'time_step': 8}


def mission_binary():
    return Path(get_package_prefix('navigation_manager')) / 'lib/navigation_manager/a1_mission'


def navigation_parameters(map_yaml, nav_server_timeout_ms=None, *, use_sim_time=True):
    """Load the installed profiles for one map, without a world or simulator dependency."""
    params = {}
    for path in PROFILES:
        nodes = yaml.safe_load(path.read_text(encoding='utf-8'))
        if duplicate := params.keys() & nodes.keys():
            raise ValueError(f'Duplicate Nav2 nodes in {path}: {sorted(duplicate)}')
        params.update(nodes)
    server = params['map_server']['ros__parameters']
    path = Path(map_yaml).expanduser().resolve(strict=True)
    if not path.is_file():
        raise ValueError(f'Expected a map YAML file: {path}')
    server['yaml_filename'] = str(path)
    for name, node in params.items():
        # Costmap parameters are nested under the costmap namespace.
        node.get(name, node)['ros__parameters']['use_sim_time'] = use_sim_time
    if nav_server_timeout_ms is not None:
        if nav_server_timeout_ms <= 0:
            raise ValueError('nav_server_timeout_ms must be positive')
        params['bt_navigator']['ros__parameters']['default_server_timeout'] = nav_server_timeout_ms
    return params


def build_nav_params(work, map_yaml, nav_server_timeout_ms=None, *, mppi_traces=False,
                     use_sim_time=True):
    params = navigation_parameters(map_yaml, nav_server_timeout_ms, use_sim_time=use_sim_time)
    if mppi_traces:
        # Enable sampling before controller activation. Changing MPPI parameters
        # while following a path can reset the optimizer's warm start.
        follow = params['controller_server']['ros__parameters']['FollowPath']
        follow['visualize'] = True
        follow['TrajectoryVisualizer'].update(MPPI_SAMPLING)
    with (work / 'nav2.yaml').open('x', encoding='utf-8') as stream:
        yaml.safe_dump(params, stream, sort_keys=False)
