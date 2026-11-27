#!/usr/bin/env python3
"""ROS-independent regression tests for root master.yaml and active costmap wiring."""
import copy
import json
import os
from pathlib import Path
import runpy
import tempfile
import unittest
import yaml

ROOT = Path(__file__).resolve().parents[1]
HELPER = runpy.run_path(str(ROOT / 'src/edubot_bringup/launch/master_config.py'))
BASE = ROOT / 'src/edubot_controller/config/nav2_params.yaml'


class MasterConfigTests(unittest.TestCase):
    def setUp(self):
        self.cfg, _ = HELPER['load_master'](str(ROOT / 'master.yaml'))
        self.params = yaml.safe_load(BASE.read_text())

    def test_default_equivalence(self):
        # JSON formatting may differ but polygon values and all other parameters must match.
        expected = copy.deepcopy(self.params)
        actual = HELPER['apply_navigation'](self.params, self.cfg)
        for tree in (expected, actual):
            for name in ('local_costmap', 'global_costmap'):
                p = tree[name][name]['ros__parameters']
                p['footprint'] = json.loads(p['footprint'])
        self.assertEqual(expected, actual)

    def test_overrides_both_layers(self):
        self.cfg['navigation'].update(footprint=[[0.5, 0.3], [0.5, -0.3], [-0.2, -0.3], [-0.2, 0.3]],
                                      inflation_radius=0.8, obstacle_detection_range=4.0)
        HELPER['validate'](self.cfg)
        result = HELPER['apply_navigation'](self.params, self.cfg)
        for name, layer in [('local_costmap','voxel_layer'), ('global_costmap','obstacle_layer')]:
            p = result[name][name]['ros__parameters']
            self.assertEqual(json.loads(p['footprint']), self.cfg['navigation']['footprint'])
            self.assertEqual(p['inflation_layer']['inflation_radius'], 0.8)
            self.assertEqual(p[layer]['scan']['obstacle_max_range'], 4.0)
            self.assertEqual(p[layer]['scan']['raytrace_max_range'], 4.5)
        self.assertEqual(result['local_costmap']['local_costmap']['ros__parameters']['width'], 10)

    def test_explicit_size_and_clearing(self):
        self.cfg['navigation'].update(obstacle_detection_range=3.0, obstacle_clearing_range=3.7, local_costmap_size=6)
        HELPER['validate'](self.cfg)
        self.assertEqual(HELPER['local_size'](self.cfg['navigation']), 6)
        self.assertEqual(HELPER['clearing_range'](self.cfg['navigation']), 3.7)

    def test_invalid_tuning(self):
        for key, value in [('footprint', [[1,1],[-1,-1],[1,-1],[-1,1]]), ('inflation_radius', -1),
                           ('obstacle_detection_range', 13), ('obstacle_clearing_range', 1), ('local_costmap_size', 0)]:
            bad = copy.deepcopy(self.cfg)
            bad['navigation'][key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                HELPER['validate'](bad)

    def test_explicit_file_loaded(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'alternative.yaml'
            self.cfg['world'] = 'hall1demo'
            path.write_text(yaml.safe_dump(self.cfg))
            cfg, chosen = HELPER['load_master'](str(path))
            self.assertEqual(cfg['world'], 'hall1demo')
            self.assertEqual(chosen, str(path))

    def test_linked_poses(self):
        registry = yaml.safe_load((ROOT/'src/edubot_bringup/config/worlds.yaml').read_text())
        for name, entry in registry['worlds'].items():
            spawn, pose = HELPER['resolve_poses'](self.cfg, entry)
            for k in ('x','y','yaw'):
                self.assertAlmostEqual(spawn[k], entry['spawn'][k])
                self.assertAlmostEqual(pose[k], entry['initial_pose'][k])
        self.cfg['spawn_pose'] = {'x': 2., 'y': 3., 'yaw': .2}
        spawn, pose = HELPER['resolve_poses'](self.cfg, registry['worlds']['simple_room'])
        for k in spawn:
            self.assertAlmostEqual(spawn[k], self.cfg['spawn_pose'][k])
            self.assertAlmostEqual(pose[k], spawn[k])
        self.cfg['spawn_pose'] = None
        self.cfg['initial_pose'] = {'x': 1., 'y': 2., 'yaw': .5}
        spawn, pose = HELPER['resolve_poses'](self.cfg, registry['worlds']['hall1demo'])
        alignment = HELPER['compose'](registry['worlds']['hall1demo']['initial_pose'], HELPER['inverse'](registry['worlds']['hall1demo']['spawn']))
        mapped = HELPER['compose'](alignment, spawn)
        for k in pose: self.assertAlmostEqual(mapped[k], pose[k])

    def test_custom_map_alignment(self):
        entry = yaml.safe_load((ROOT/'src/edubot_bringup/config/worlds.yaml').read_text())['worlds']['simple_room']
        with self.assertRaises(ValueError): HELPER['resolve_poses'](self.cfg, entry, custom_map=True)
        self.cfg['map_from_world'] = {'x': 10., 'y': 0., 'yaw': 0.}
        spawn, pose = HELPER['resolve_poses'](self.cfg, entry, custom_map=True)
        self.assertAlmostEqual(pose['x'], 9.)
        self.assertAlmostEqual(spawn['x'], -1.)

    def test_dynamic_mission_uses_live_global_grid(self):
        local = copy.deepcopy(self.params['local_costmap'])
        options = dict(self.cfg['mission']['replanning'], planner='lattice')
        with tempfile.TemporaryDirectory() as share:
            lattice = Path(share) / 'sample_primitives/5cm_resolution/0.5m_turning_radius/diff/output.json'
            lattice.parent.mkdir(parents=True)
            lattice.touch()
            HELPER['apply_mission_replanning'](self.params, options, 0.05, share)
            planner = self.params['planner_server']['ros__parameters']['GridBased']
            self.assertEqual(planner['lattice_filepath'], str(lattice))
            self.assertFalse(planner['cache_obstacle_heuristic'])
            with self.assertRaises(ValueError):
                HELPER['apply_mission_replanning'](self.params, options, 0.1, share)
        scan = self.params['global_costmap']['global_costmap']['ros__parameters']['obstacle_layer']['scan']
        self.assertTrue(scan['marking'] and scan['clearing'] and scan['inf_is_valid'])
        self.assertEqual(scan['obstacle_max_range'], options['global_detection_range'])
        self.assertGreater(scan['raytrace_max_range'], scan['obstacle_max_range'])
        self.assertEqual(local, self.params['local_costmap'])

    def test_legacy_replanning_settings_preserve_planner(self):
        original = copy.deepcopy(self.params)
        HELPER['apply_mission_replanning'](self.params, {'enabled': True, 'frequency': 1.0}, 0.1)
        self.assertEqual(original, self.params)

    def test_rviz_receives_retained_full_costmaps(self):
        rviz = yaml.safe_load((ROOT / 'src/edubot_bringup/rviz/nav2.rviz').read_text())
        displays = rviz['Visualization Manager']['Displays']
        for scope in ('global', 'local'):
            name = scope + '_costmap'
            topic = '/' + name + '/costmap'
            display = next(d for d in displays if d.get('Topic', {}).get('Value') == topic)
            self.assertTrue(display['Enabled'])
            self.assertEqual(display['Topic']['Durability Policy'], 'Transient Local')
            self.assertEqual(display['Topic']['Reliability Policy'], 'Reliable')
            self.assertTrue(self.params[name][name]['ros__parameters']['always_send_full_costmap'])

    def test_registry_assets(self):
        registry = yaml.safe_load((ROOT/'src/edubot_bringup/config/worlds.yaml').read_text())
        for entry in registry['worlds'].values():
            self.assertTrue((ROOT/'src/edubot_description/worlds'/entry['world']).is_file())
            if entry['map']:
                path = ROOT/'src/edubot_controller/maps'/entry['map']
                self.assertTrue(path.is_file())
                self.assertTrue((path.parent/yaml.safe_load(path.read_text())['image']).is_file())


if __name__ == '__main__':
    unittest.main(verbosity=2)
