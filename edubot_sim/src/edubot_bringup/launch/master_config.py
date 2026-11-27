"""Central config loading and Nav2 parameter overrides (no ROS imports)."""
import json
import math
import os
from pathlib import Path
import yaml


def load_master(path=''):
    explicit = path or os.environ.get('EDUBOT_MASTER_CONFIG')
    if explicit:
        file = Path(explicit).expanduser().resolve()
    elif os.environ.get('EDUBOT_WS'):
        file = Path(os.environ['EDUBOT_WS']) / 'master.yaml'
    else:
        candidates = [p / 'master.yaml' for root in (Path.cwd(), Path(__file__).resolve().parent)
                      for p in (root, *root.parents) if (p / 'src').is_dir()]
        file = next((p for p in candidates if p.is_file()), None)
        if file is None:
            raise RuntimeError('master.yaml not found; source utils/env.sh or pass master_config:=/path/master.yaml')
    with open(file) as stream:
        cfg = yaml.safe_load(stream)
    validate(cfg)
    return cfg, str(file)


def number(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f'{label} must be a finite number')
    return float(value)


def validate(cfg):
    if not isinstance(cfg, dict) or not isinstance(cfg.get('world'), str) or not cfg['world']:
        raise ValueError('master.yaml requires a nonempty world string')
    if cfg.get('map') is not None and not isinstance(cfg['map'], str):
        raise ValueError('map must be a filename or null')
    pose = cfg.get('initial_pose')
    if pose is not None:
        if not isinstance(pose, dict) or set(pose) != {'x', 'y', 'yaw'}:
            raise ValueError('initial_pose requires x, y, yaw or null')
        for k, v in pose.items():
            number(v, k)
    for key in ('spawn_pose', 'map_from_world'):
        value = cfg.get(key)
        if value is not None:
            if not isinstance(value, dict) or set(value) != {'x', 'y', 'yaw'}:
                raise ValueError(key + ' requires x, y, yaw or null')
            for k, v in value.items():
                number(v, key + '.' + k)
    if cfg.get('spawn_pose') is not None and pose is not None:
        raise ValueError('Set spawn_pose OR initial_pose, not both')
    domain = cfg['simulation'].get('ros_domain_id', 73)
    if type(domain) is not int or not 0 <= domain <= 101:
        raise ValueError('ros_domain_id must be an integer in 0..101')
    nav = cfg['navigation']
    p = nav['footprint']
    if not isinstance(p, list) or len(p) < 3 or any(not isinstance(v, list) or len(v) != 2 for v in p):
        raise ValueError('footprint requires at least three [x, y] points')
    p = [[number(x, 'footprint x'), number(y, 'footprint y')] for x, y in p]
    # Strictly convex, ordered polygon containing the base origin; avoids crossing edges.
    signs = []
    for i, a in enumerate(p):
        b, c = p[(i+1)%len(p)], p[(i+2)%len(p)]
        cross = (b[0]-a[0])*(c[1]-b[1])-(b[1]-a[1])*(c[0]-b[0])
        origin = a[0]*b[1]-a[1]*b[0]
        if abs(cross) < 1e-9 or abs(origin) < 1e-9 or cross*origin <= 0:
            raise ValueError('footprint must be a strictly convex ordered polygon containing (0,0)')
        signs.append(cross > 0)
    if len(set(signs)) != 1:
        raise ValueError('footprint vertices must follow the perimeter')
    r = number(nav['obstacle_detection_range'], 'detection range')
    clear = clearing_range(nav)
    if not 0.3 <= r <= clear <= 12:
        raise ValueError('require 0.3 <= detection <= clearing <= 12 metres (LiDAR limits)')
    if number(nav['inflation_radius'], 'inflation radius') <= 0:
        raise ValueError('inflation radius must be positive')
    if number(nav['cost_scaling_factor'], 'cost scaling factor') <= 0:
        raise ValueError('cost_scaling_factor must be positive')
    safety = cfg['safety']
    for k in ('enabled','stop_on_inflation','slowdown_enabled','auto_resume','stop_on_stale_data','lidar_stop_enabled'):
        if type(safety[k]) is not bool:
            raise ValueError(k + ' must be boolean')
    for k in ('prediction_time','check_frequency','data_timeout','command_timeout'):
        if number(safety[k], k) <= 0:
            raise ValueError(k + ' must be positive')
    for k in ('slowdown_distance','safety_margin'):
        if number(safety[k], k) < 0:
            raise ValueError(k + ' must be nonnegative')
    if type(safety['stop_cost_threshold']) is not int or not 1 <= safety['stop_cost_threshold'] <= 254:
        raise ValueError('stop_cost_threshold must be an integer in 1..254')
    if number(cfg['simulation']['startup_timeout'], 'startup_timeout') <= 0:
        raise ValueError('startup_timeout must be positive')
    if type(cfg['simulation']['world_clock']) is not bool:
        raise ValueError('world_clock must be boolean')
    size = nav['local_costmap_size']
    if size is not None and (isinstance(size, bool) or not isinstance(size, int) or size < 1):
        raise ValueError('local_costmap_size must be null or a positive integer in metres')


def clearing_range(nav):
    value = nav['obstacle_clearing_range']
    return min(12.0, float(nav['obstacle_detection_range']) + 0.5) if value is None else number(value, 'clearing range')


def local_size(nav):
    if nav['local_costmap_size'] is not None:
        return nav['local_costmap_size']
    # Cover the clearing distance plus sensor offset in all directions.
    return max(4, math.ceil(2 * (clearing_range(nav) + 0.35)))


def apply_navigation(params, cfg):
    nav = cfg['navigation']
    for name, layer in [('local_costmap', 'voxel_layer'), ('global_costmap', 'obstacle_layer')]:
        p = params[name][name]['ros__parameters']
        p['footprint'] = json.dumps(nav['footprint'])
        p.pop('robot_radius', None)
        p['inflation_layer']['inflation_radius'] = float(nav['inflation_radius'])
        p['inflation_layer']['cost_scaling_factor'] = float(nav['cost_scaling_factor'])
        if name == 'global_costmap':
            p[layer]['plugin'] = 'edubot/DetourObstacleLayer'
            p[layer]['planning_clearance'] = max(math.hypot(*point) for point in nav['footprint']) + cfg['safety']['safety_margin']
        scan = p[layer]['scan']
        scan['inf_is_valid'] = float(nav['obstacle_detection_range']) < 11.99
        scan['obstacle_max_range'] = float(nav['obstacle_detection_range'])
        scan['raytrace_max_range'] = clearing_range(nav)
        if name == 'local_costmap':
            p['width'] = p['height'] = local_size(nav)
    return params



def apply_mission_replanning(params, options, map_resolution, smac_share=None):
    """Extend only active automatic missions. Preserve the GridBased action ID."""
    grid = params['global_costmap']['global_costmap']['ros__parameters']
    if options.get('planner', 'navfn') == 'lattice':
        if not math.isclose(map_resolution, 0.05):
            raise ValueError('The supplied differential-drive lattice requires a 0.05 m map. '
                             'Select mission.replanning.planner: navfn for other resolutions.')
        base = Path(smac_share) / 'sample_primitives/5cm_resolution'
        candidates = sorted(base.glob('*/diff/output.json'))
        if not candidates:
            raise ValueError(f'Missing differential-drive primitives under {base}')
        preferred = base / '0.5m_turning_radius/diff/output.json'
        primitives = preferred if preferred in candidates else candidates[0]
        params['planner_server']['ros__parameters']['GridBased'] = {
            'plugin': 'nav2_smac_planner/SmacPlannerLattice',
            'lattice_filepath': str(primitives),
            'allow_unknown': False, 'cache_obstacle_heuristic': False,
            'smooth_path': False, 'tolerance': 0.1,
        }
    if 'global_detection_range' in options:
        scan = grid['obstacle_layer']['scan']
        distance = float(options['global_detection_range'])
        scan['obstacle_max_range'] = distance
        scan['raytrace_max_range'] = max(scan['raytrace_max_range'], min(12., distance + 0.5))
        scan['inf_is_valid'] = distance < 11.99


def compose(a, b):
    """SE(2): apply pose b in frame a."""
    c, s = math.cos(a['yaw']), math.sin(a['yaw'])
    return dict(x=a['x']+c*b['x']-s*b['y'], y=a['y']+s*b['x']+c*b['y'],
                yaw=math.atan2(math.sin(a['yaw']+b['yaw']), math.cos(a['yaw']+b['yaw'])))


def inverse(a):
    c, s = math.cos(a['yaw']), math.sin(a['yaw'])
    return dict(x=-c*a['x']-s*a['y'], y=s*a['x']-c*a['y'], yaw=-a['yaw'])


def resolve_poses(cfg, entry, use_master=True, initial_override=None, custom_map=False):
    """Use one physical spawn pose and derive map pose using registered frame alignment."""
    anchor = {k: float(entry['spawn'][k]) for k in ('x','y','yaw')}
    map_anchor = entry['initial_pose']
    alignment = compose(map_anchor, inverse(anchor))
    if use_master and cfg.get('map_from_world') is not None:
        alignment = cfg['map_from_world']
    elif custom_map:
        raise ValueError('Custom map requires map_from_world in master.yaml (world origin expressed in map coordinates)')
    spawn = dict(anchor)
    if use_master and cfg.get('spawn_pose') is not None:
        spawn.update(cfg['spawn_pose'])
    pose = compose(alignment, spawn)
    if use_master and cfg.get('initial_pose') is not None:
        pose = dict(cfg['initial_pose'])
    if initial_override:
        pose.update(initial_override)
    spawn = compose(inverse(alignment), pose)
    return spawn, pose
