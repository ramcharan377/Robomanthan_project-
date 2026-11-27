#!/usr/bin/env python3
"""Offline tests for mission validation, map geometry and actual default goals."""
import copy
import math
from pathlib import Path
import random
import sys
import unittest
import yaml
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/edubot_autonomy'))
from edubot_autonomy.goal_selector import Grid, validate, region_key

class MissionTests(unittest.TestCase):
    def setUp(self):
        self.cfg=yaml.safe_load((ROOT/'master.yaml').read_text()); self.m=self.cfg['mission']
    def test_roaming_defaults(self):
        self.assertEqual(self.m['mode'], 'random')
        self.assertFalse(self.m['auto_start'])
        self.assertTrue(self.m['enabled'] and self.m['loop'])
        self.assertEqual(self.m['replanning']['planner'], 'navfn')
        self.assertTrue(self.m['replanning']['enabled'])

    def test_region_selection(self):
        poses = [dict(x=-1.2, y=3.1), dict(x=-1.1, y=3.2), dict(x=3.1, y=3.2)]
        keys = [region_key(p, 2.0) for p in poses]
        self.assertEqual(keys[0], keys[1])
        self.assertNotEqual(keys[0], keys[2])
        self.assertEqual(region_key(poses[0], 0), (-2, 3))

    def test_modes(self):
        for mode in ('manual','single_goal','waypoints','patrol','random'):
            m=copy.deepcopy(self.m); m['mode']=mode; self.assertIs(validate(m),m)
    def test_bad_values(self):
        for key,value in [('mode','invalid'),('auto_start','true'),('waypoints',[]),('destination',{'x':1})]:
            m=copy.deepcopy(self.m); m['mode']='waypoints'; m[key]=value
            with self.assertRaises(ValueError): validate(m)
    def test_clearance(self):
        data=[0]*100; data[55]=100; data[22]=-1
        g=Grid(10,10,1,0,0,0,data)
        self.assertFalse(g.clear(5.5,5.5,.1)); self.assertFalse(g.clear(4.8,5.5,.3))
        self.assertFalse(g.clear(2.5,2.5,.1)); self.assertFalse(g.clear(.1,3,.2)); self.assertTrue(g.clear(7.5,7.5,.5))
    def test_rotated_map(self):
        g=Grid(4,4,1,10,20,math.pi/2,[0]*16)
        x,y=g.world(1,2); self.assertAlmostEqual(x,7.5); self.assertAlmostEqual(y,21.5); self.assertTrue(g.clear(x,y,.3))
    def test_random(self):
        g=Grid(10,10,1,0,0,0,[0]*100)
        start=dict(x=5,y=5); a=list(g.candidates(start,.6,2,10,random.Random(42)))
        self.assertEqual(len(a),10); self.assertEqual(a,list(g.candidates(start,.6,2,10,random.Random(42))))
        for p in a:
            self.assertTrue(g.clear(p['x'],p['y'],.6)); self.assertGreaterEqual(math.hypot(p['x']-5,p['y']-5),2)
    def test_blocked_map(self):
        g=Grid(10,10,1,0,0,0,[100]*100)
        self.assertEqual(list(g.candidates(dict(x=5,y=5),.6,2,10,random.Random(1))),[])
    def test_saved_map(self):
        p=ROOT/'src/edubot_controller/maps/simple_room.pgm'
        with p.open('rb') as f:
            self.assertEqual(f.readline().strip(),b'P5'); line=f.readline()
            while line.startswith(b'#'): line=f.readline()
            w,h=map(int,line.split()); self.assertEqual(int(f.readline()),255); pixels=f.read()
        data=[0 if v>=254 else (100 if v==0 else -1) for row in range(h-1,-1,-1) for v in pixels[row*w:(row+1)*w]]
        g=Grid(w,h,.05,-6.5,-5.5,0,data)
        radius=max(math.hypot(*p) for p in self.cfg['navigation']['footprint'])+self.cfg['safety']['safety_margin']
        points=[self.m['destination'],*self.m['waypoints'],dict(x=-1,y=0)]
        for p in points: self.assertTrue(g.clear(p['x'],p['y'],radius),p)
        # Conservative grid connectivity across partition (4-connected flood fill, disk clearance).
        from collections import deque
        step=5; cells={(i,j) for i in range(0,w,step) for j in range(0,h,step) if g.clear(*g.world(i,j),radius)}
        def nearest(p): return min(cells,key=lambda ij: math.hypot(g.world(*ij)[0]-p['x'],g.world(*ij)[1]-p['y']))
        start=nearest(points[-1]); seen={start}; q=deque([start])
        while q:
            i,j=q.popleft()
            for n in [(i+step,j),(i-step,j),(i,j+step),(i,j-step)]:
                if n in cells and n not in seen: seen.add(n); q.append(n)
        for p in points: self.assertIn(nearest(p),seen)

if __name__=='__main__': unittest.main(verbosity=2)
