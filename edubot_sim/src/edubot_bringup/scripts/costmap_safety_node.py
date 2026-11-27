#!/usr/bin/env python3
"""Final velocity gate: costmap footprint sweep plus independent LiDAR check."""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rclpy.time import Time
from rclpy.clock import Clock, ClockType
from geometry_msgs.msg import Twist
from nav2_msgs.msg import Costmap
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener, TransformException


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def transform(poly, x, y, a):
    c, s = math.cos(a), math.sin(a)
    return [(x+c*u-s*v, y+s*u+c*v) for u,v in poly]


def distance(poly, x, y):
    signs, d = [], float('inf')
    for a,b in zip(poly, poly[1:]+poly[:1]):
        u,v = b[0]-a[0], b[1]-a[1]
        p,q = x-a[0], y-a[1]
        signs.append(u*q-v*p)
        t = max(0., min(1., (p*u+q*v)/(u*u+v*v)))
        d = min(d, math.hypot(p-t*u,q-t*v))
    return 0. if min(signs)>=0 or max(signs)<=0 else d


def blocked(grid, poly, margin, threshold):
    m = grid.metadata
    r = m.resolution
    if r <= 0 or len(grid.data)!=m.size_x*m.size_y:
        return True
    a = -yaw(m.origin.orientation)
    c,s = math.cos(a),math.sin(a)
    p = [(c*(x-m.origin.position.x)-s*(y-m.origin.position.y),
          s*(x-m.origin.position.x)+c*(y-m.origin.position.y)) for x,y in poly]
    pad = margin+r/math.sqrt(2)
    lo = math.floor((min(x for x,y in p)-pad)/r)
    hi = math.floor((max(x for x,y in p)+pad)/r)
    bot = math.floor((min(y for x,y in p)-pad)/r)
    top = math.floor((max(y for x,y in p)+pad)/r)
    if lo<0 or bot<0 or hi>=m.size_x or top>=m.size_y:
        return True
    return any(grid.data[j*m.size_x+i]>=threshold and
               distance(p,(i+.5)*r,(j+.5)*r)<=pad
               for j in range(bot,top+1) for i in range(lo,hi+1))


def motion(v,w,t):
    return (v*t,0.,w*t) if abs(w)<1e-8 else (v/w*math.sin(w*t),v/w*(1-math.cos(w*t)),w*t)


class Gate(Node):
    def __init__(self):
        super().__init__('costmap_safety')
        import json
        defaults = dict(footprint='[]', stop_on_inflation=False, stop_cost_threshold=254,
                        slowdown_enabled=True, slowdown_distance=.20, safety_margin=.05,
                        prediction_time=1., check_frequency=30., auto_resume=True,
                        stop_on_stale_data=True, data_timeout=1., lidar_stop_enabled=True,
                        command_timeout=.5)
        self.p = {k:self.declare_parameter(k,v).value for k,v in defaults.items()}
        self.poly = [tuple(p) for p in json.loads(self.p['footprint'])]
        self.grid = self.scan = self.cmd = None
        self.received = {}
        self.latched = False
        self.reason = ''
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf,self)
        self.pub = self.create_publisher(Twist,'/diff_cont/cmd_vel_unstamped',10)
        self.create_subscription(Twist,'/cmd_vel_safety_input',lambda m:self.put('cmd',m),10)
        self.create_subscription(Costmap,'/local_costmap/costmap_raw',lambda m:self.put('grid',m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(LaserScan,'/scan',lambda m:self.put('scan',m),qos_profile_sensor_data)
        # Wall timer still stops when simulation clock pauses.
        self.timer=self.create_timer(1/self.p['check_frequency'],self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def put(self,key,msg):
        setattr(self,key,msg)
        self.received[key]=time.monotonic()

    def fresh(self,key):
        msg=getattr(self,key)
        if msg is None: return False
        timeout=self.p['command_timeout' if key=='cmd' else 'data_timeout']
        if time.monotonic()-self.received[key]>timeout: return False
        if key=='cmd': return True
        age=(self.get_clock().now()-Time.from_msg(msg.header.stamp)).nanoseconds/1e9
        return -.1<=age<=timeout

    def stop(self,reason):
        self.pub.publish(Twist())
        if reason!=self.reason:
            self.get_logger().warn(reason)
            self.reason=reason

    def tick(self):
        try:
            self.evaluate()
        except (TransformException, ValueError, IndexError, ArithmeticError) as e:
            self.stop('Safety data/TF unavailable: '+str(e))

    def evaluate(self):
        p=self.p
        if not self.fresh('cmd'): return self.stop('No fresh velocity command')
        if self.grid is None or self.scan is None: return self.stop('Waiting for costmap and LiDAR')
        if p['stop_on_stale_data'] and not all(self.fresh(k) for k in ('grid','scan')):
            return self.stop('Stale costmap or LiDAR')
        # Require a transform at the scan timestamp, not just a latest transform.
        scan_tf=self.tf.lookup_transform(self.grid.header.frame_id,self.scan.header.frame_id,Time.from_msg(self.scan.header.stamp)).transform
        base_msg=self.tf.lookup_transform(self.grid.header.frame_id,'base_link',Time())
        if p['stop_on_stale_data']:
            age=(self.get_clock().now()-Time.from_msg(base_msg.header.stamp)).nanoseconds/1e9
            if not -.1<=age<=p['data_timeout']: return self.stop('Stale base TF')
        base=base_msg.transform
        a=yaw(base.rotation)
        sa=yaw(scan_tf.rotation)
        points=[]
        if p['lidar_stop_enabled']:
            for i,r in enumerate(self.scan.ranges):
                if math.isfinite(r) and self.scan.range_min<=r<=self.scan.range_max:
                    angle=self.scan.angle_min+i*self.scan.angle_increment+sa
                    points.append((scan_tf.translation.x+r*math.cos(angle),scan_tf.translation.y+r*math.sin(angle)))
        v,w=self.cmd.linear.x,self.cmd.angular.z
        if not math.isfinite(v) or not math.isfinite(w): return self.stop('Invalid velocity')
        # Inflation is a soft planner cost in normal mode. Checking the full
        # footprint against 253 would double-count the inscribed radius.
        threshold=p['stop_cost_threshold'] if p['stop_on_inflation'] else 254
        radius=max(math.hypot(x,y) for x,y in self.poly)
        travel=(abs(v)+radius*abs(w))*p['prediction_time']
        steps=max(1,math.ceil(travel/max(.005,self.grid.metadata.resolution/2)))
        if steps > 200: return self.stop('Prediction exceeds safe computational bound')
        # Discard scan points too distant to intersect any swept footprint.
        bound=radius+travel+p['safety_margin']+p['slowdown_distance']
        points=[(x,y) for x,y in points if math.hypot(x-base.translation.x,y-base.translation.y)<=bound]
        def sweep(scale, extra=0.0):
            swept=travel*scale
            n=max(1,math.ceil(swept/max(.005,self.grid.metadata.resolution/2)))
            for i in range(n+1):
                x,y,h=motion(v*scale,w*scale,p['prediction_time']*i/n)
                c,s=math.cos(a),math.sin(a)
                poly=transform(self.poly,base.translation.x+c*x-s*y,base.translation.y+s*x+c*y,a+h)
                margin=p['safety_margin']+swept/(2*n)+extra
                if blocked(self.grid,poly,margin,threshold) or any(distance(poly,x,y)<=margin for x,y in points):
                    return False
            return True
        if self.latched: return self.stop('Safety stop latched; restart to reset')
        # Slow the same arc if full-speed prediction is unsafe. Every candidate,
        # including the slowed one, is independently checked before publication.
        scales=(1.0,.5,.25,.125) if p['slowdown_enabled'] else (1.0,)
        for scale in scales:
            if not sweep(scale): continue
            if scale==1.0 and p['slowdown_enabled'] and not sweep(1.0,p['slowdown_distance']):
                continue
            out=Twist(); out.linear.x=v*scale; out.angular.z=w*scale
            self.pub.publish(out)
            self.reason=''
            return
        if not p['auto_resume']: self.latched=True
        return self.stop('Predicted footprint intersects prohibited cost or LiDAR obstacle')


def main():
    rclpy.init(); node=Gate()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        if rclpy.ok(): node.pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__=='__main__': main()
