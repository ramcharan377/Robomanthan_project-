"""ROS-independent configuration and occupancy-grid goal selection."""
import math
import random

MODES = ('manual', 'single_goal', 'waypoints', 'patrol', 'random')


def finite(v):
    return type(v) in (float, int) and math.isfinite(v)


def pose_valid(p):
    return isinstance(p, dict) and set(p) == {'x', 'y', 'yaw'} and all(finite(v) for v in p.values())


def validate(m):
    if not isinstance(m, dict) or m.get('mode') not in MODES:
        raise ValueError('mission.mode must be one of '+str(MODES))
    for k in ('enabled','auto_start','loop','return_to_home'):
        if type(m[k]) is not bool: raise ValueError('mission.'+k+' must be boolean')
    if not pose_valid(m['destination']): raise ValueError('destination requires finite x,y,yaw')
    if not isinstance(m['waypoints'], list) or not all(pose_valid(p) for p in m['waypoints']):
        raise ValueError('waypoints must be a list of x,y,yaw poses')
    if m['mode'] in ('waypoints','patrol') and not m['waypoints']: raise ValueError('waypoints cannot be empty')
    r, rec, rp = m['random_navigation'], m['recovery'], m['replanning']
    if rp.get('planner', 'navfn') not in ('lattice', 'navfn'):
        raise ValueError('mission.replanning.planner must be lattice or navfn')
    if 'global_detection_range' in rp:
        distance = rp['global_detection_range']
        if not finite(distance) or not 0.3 <= distance < 12:
            raise ValueError('global_detection_range must be at least 0.3 and below 12 metres')
    for obj,k in [(r,'number_of_goals'),(r,'max_candidates'),(rec,'max_retries')]:
        if type(obj[k]) is not int or obj[k] < (0 if k=='max_retries' else 1): raise ValueError(k+' invalid integer')
    if r['seed'] is not None and type(r['seed']) is not int: raise ValueError('seed must be integer or null')
    for obj,k in [(rec,'enabled'),(rec,'skip_unreachable_goal'),(rp,'enabled')]:
        if type(obj[k]) is not bool: raise ValueError(k+' must be boolean')
    for obj,k in [(m,'wait_at_waypoint'),(r,'minimum_goal_distance'),(r,'minimum_obstacle_clearance'),(rec,'retry_delay'),(rec,'goal_timeout'),(rp,'frequency')]:
        if not finite(obj[k]) or obj[k]<0 or (k in ('goal_timeout','frequency') and obj[k]<=0): raise ValueError(k+' invalid number')
    return m


def region_key(pose, spacing):
    """Group nearby goals so roaming favours less-visited parts of the map."""
    size = max(1.0, spacing)
    return math.floor(pose['x'] / size), math.floor(pose['y'] / size)


def yaw_of(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


class Grid:
    def __init__(self, width, height, resolution, origin_x, origin_y, origin_yaw, data):
        self.w,self.h,self.r=width,height,resolution
        self.x,self.y=origin_x,origin_y
        self.c,self.s=math.cos(origin_yaw),math.sin(origin_yaw)
        self.data=data
        if width<=0 or height<=0 or resolution<=0 or len(data)!=width*height: raise ValueError('invalid occupancy grid')

    def world(self, i,j):
        a,b=(i+.5)*self.r,(j+.5)*self.r
        return self.x+self.c*a-self.s*b,self.y+self.s*a+self.c*b

    def clear(self,x,y,radius):
        dx,dy=x-self.x,y-self.y
        a,b=(self.c*dx+self.s*dy)/self.r,(-self.s*dx+self.c*dy)/self.r
        rr=radius/self.r
        for j in range(math.floor(b-rr),math.floor(b+rr)+1):
            for i in range(math.floor(a-rr),math.floor(a+rr)+1):
                # Exact disk vs square cell intersection; unknown and map exterior prohibited.
                if math.hypot(max(i-a,0,a-i-1),max(j-b,0,b-j-1))<=rr:
                    if not (0<=i<self.w and 0<=j<self.h) or self.data[j*self.w+i]!=0: return False
        return True

    def candidates(self, current, clearance, distance, limit, rng):
        # Bounded random sampling without scanning every cell of a huge map.
        count=self.w*self.h
        for idx in rng.sample(range(count), min(count,max(limit*30,limit))):
            if self.data[idx]!=0: continue
            x,y=self.world(idx%self.w,idx//self.w)
            if math.hypot(x-current['x'],y-current['y'])<distance: continue
            if self.clear(x,y,clearance):
                yield dict(x=x,y=y,yaw=math.atan2(y-current['y'],x-current['x']))
                limit-=1
                if not limit: break
