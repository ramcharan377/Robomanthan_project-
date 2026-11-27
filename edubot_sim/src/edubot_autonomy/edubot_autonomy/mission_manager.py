"""Mission-level orchestration; Nav2 remains responsible for driving and recovery."""
import math
import os
import random
import time
import yaml
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateToPose, ComputePathToPose
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, TransformException
from ament_index_python.packages import get_package_share_directory
from .goal_selector import Grid, validate, yaw_of, region_key


class MissionManager(Node):
    def __init__(self):
        super().__init__('mission_manager')
        path=self.declare_parameter('master_config','').value
        with open(path) as f: cfg=yaml.safe_load(f)
        self.m=validate(cfg['mission']); self.rec=self.m['recovery']; self.r=self.m['random_navigation']
        self.clearance=max(math.hypot(*p) for p in cfg['navigation']['footprint'])+cfg['safety']['safety_margin']
        self.random_clearance=max(self.clearance,self.r['minimum_obstacle_clearance'])
        self.visits = {}
        self.rng=random.Random(self.r['seed']); self.grid=None
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        self.sub=self.create_subscription(OccupancyGrid,'/map',self.map_cb,qos)
        self.status_pub=self.create_publisher(String,'/mission/status',qos)
        self.start_srv=self.create_service(Trigger,'/mission/start',self.start_cb)
        self.stop_srv=self.create_service(Trigger,'/mission/stop',self.stop_cb)
        self.buf=Buffer(node=self); self.listener=TransformListener(self.buf,self)
        self.nav=ActionClient(self,NavigateToPose,'/navigate_to_pose')
        self.plan=ActionClient(self,ComputePathToPose,'/compute_path_to_pose')
        self.active=False; self.requested=self.m['auto_start']; self.stop_requested=False; self.fatal=False
        self.bt_path=self.make_tree(); self.status('IDLE: waiting for mission start')

    def make_tree(self):
        rp=self.m['replanning']
        if not rp['enabled']:
            return os.path.join(get_package_share_directory('edubot_autonomy'),'behavior_trees','single_plan.xml')
        # The navigator default is generated from master.yaml for RViz and mission goals.
        return ''

    def map_cb(self,msg):
        if msg.header.frame_id!='map': return
        o=msg.info.origin
        try: self.grid=Grid(msg.info.width,msg.info.height,msg.info.resolution,o.position.x,o.position.y,yaw_of(o.orientation),msg.data)
        except ValueError as e:
            self.grid=None; self.get_logger().error(str(e))

    def status(self,s):
        self.get_logger().info(s); self.status_pub.publish(String(data=s))

    def start_cb(self,req,res):
        if self.fatal or self.active or self.requested or not self.m['enabled'] or self.m['mode']=='manual':
            res.success=False; res.message='Mission already running, disabled, manual, or cancellation unconfirmed'; return res
        self.stop_requested=False; self.requested=True; res.success=True; res.message='Mission queued'; return res

    def stop_cb(self,req,res):
        self.requested=False; self.stop_requested=True; res.success=True; res.message='Stop requested; wait for terminal mission status'; return res

    def spin(self): rclpy.spin_once(self,timeout_sec=.1)

    def pause(self,seconds):
        end=time.monotonic()+seconds
        while rclpy.ok() and not self.stop_requested and time.monotonic()<end: self.spin()
        return rclpy.ok() and not self.stop_requested

    def current(self):
        try:
            t=self.buf.lookup_transform('map','base_link',Time()).transform
            return dict(x=t.translation.x,y=t.translation.y,yaw=yaw_of(t.rotation))
        except TransformException: return None

    def pose(self,p):
        msg=PoseStamped(); msg.header.frame_id='map'; msg.header.stamp=self.get_clock().now().to_msg()
        msg.pose.position.x=float(p['x']); msg.pose.position.y=float(p['y'])
        msg.pose.orientation.z=math.sin(p['yaw']/2); msg.pose.orientation.w=math.cos(p['yaw']/2)
        return msg

    def wait_future(self,future,timeout,interrupt=True):
        end=time.monotonic()+timeout
        while rclpy.ok() and not future.done() and time.monotonic()<end:
            if interrupt and self.stop_requested: break
            self.spin()
        return future.done()

    def action(self,client,goal,timeout,feedback=None):
        """Wait for terminal result; never send another goal after uncertain cancellation."""
        if self.stop_requested or not client.server_is_ready(): return None
        future=client.send_goal_async(goal,feedback_callback=feedback)
        try:
            if not self.wait_future(future,15,False):
                self.fatal=True; self.status('ERROR: action acceptance unknown; restart simulation'); return None
            handle=future.result()
            if not handle.accepted: return None
            result=handle.get_result_async()
            if not self.wait_future(result,timeout):
                self.status('Cancelling action (stop request or timeout)')
                cancel=handle.cancel_goal_async()
                self.wait_future(cancel,10,False)
                if not self.wait_future(result,20,False):
                    self.fatal=True; self.status('ERROR: action cancellation unconfirmed; no further goals; stop simulation'); return None
                return None
            return result.result()
        except Exception as e:
            self.fatal=True; self.status('ERROR: action state uncertain: '+str(e)); return None

    def reachable(self,p):
        if self.grid is None or not self.grid.clear(p['x'],p['y'],self.clearance): return False
        goal=ComputePathToPose.Goal(); goal.goal=self.pose(p); goal.planner_id='GridBased'; goal.use_start=False
        res=self.action(self.plan,goal,20)
        if res is None or res.status!=GoalStatus.STATUS_SUCCEEDED or not res.result.path.poses: return False
        end=res.result.path.poses[-1].pose.position
        # Reject NavFn tolerance fallback to a materially different goal.
        return math.hypot(end.x-p['x'],end.y-p['y'])<=.15

    def feedback(self,msg):
        now=time.monotonic()
        if now-getattr(self,'last_feedback',0)>5:
            self.last_feedback=now
            self.status('NAVIGATING: distance remaining %.2f m'%msg.feedback.distance_remaining)

    def visit(self,p,preflight_done=False):
        attempts=1+(self.rec['max_retries'] if self.rec['enabled'] else 0)
        for i in range(attempts):
            if self.stop_requested or self.fatal or not rclpy.ok(): return False
            self.status('GOAL %s attempt %d/%d'%(p,i+1,attempts))
            if (preflight_done and i == 0) or self.reachable(p):
                goal=NavigateToPose.Goal(); goal.pose=self.pose(p); goal.behavior_tree=self.bt_path
                res=self.action(self.nav,goal,self.rec['goal_timeout'],self.feedback)
                if res is not None and res.status==GoalStatus.STATUS_SUCCEEDED:
                    self.status('REACHED: '+str(p)); return True
            else: self.status('Goal failed map clearance or path preflight')
            if i+1<attempts and not self.pause(self.rec['retry_delay']): break
        return False

    def random_goal(self):
        current=self.current()
        if current is None or self.grid is None: return None
        spacing = self.r['minimum_goal_distance']
        candidates = self.grid.candidates(current, self.random_clearance, spacing,
                                          self.r['max_candidates'], self.rng)
        for p in sorted(candidates, key=lambda pose: self.visits.get(region_key(pose, spacing), 0)):
            if self.stop_requested or self.fatal: break
            if self.reachable(p): return p
        return None

    def run_mission(self):
        self.active=True; self.requested=False; self.stop_requested=False
        try:
            self.status('WAITING: map, TF and Nav2 action servers')
            end=time.monotonic()+120
            while rclpy.ok() and not self.stop_requested and time.monotonic()<end:
                home=self.current()
                if self.grid is not None and home and self.nav.server_is_ready() and self.plan.server_is_ready(): break
                self.spin()
            else: self.status('Mission stopped or readiness timed out'); return
            mode=self.m['mode']; self.status('STARTED: '+mode)
            if mode=='single_goal': goals=[self.m['destination']]
            elif mode=='random': goals=[None]*self.r['number_of_goals']
            else: goals=self.m['waypoints']
            loop=mode=='patrol' or (mode in ('waypoints','random') and self.m['loop'])
            reached=skipped=0
            while rclpy.ok() and not self.stop_requested and not self.fatal:
                cycle_reached=0
                for target in goals:
                    if self.stop_requested or self.fatal or not rclpy.ok(): break
                    p=target if target is not None else self.random_goal()
                    ok=p is not None and self.visit(p, preflight_done=target is None)
                    if self.stop_requested or self.fatal: break
                    if ok:
                        reached += 1
                        cycle_reached += 1
                        if mode == 'random':
                            key = region_key(p, self.r['minimum_goal_distance'])
                            self.visits[key] = self.visits.get(key, 0) + 1
                    else:
                        skipped+=1; self.status('UNREACHABLE: '+str(p))
                        if not self.rec['skip_unreachable_goal']: self.status('FAILED: mission halted'); return
                    if not self.pause(self.m['wait_at_waypoint']): break
                if not loop: break
                if cycle_reached == 0:
                    if mode != 'random':
                        self.status('FAILED: no reachable goals in entire cycle')
                        return
                    self.status('WAITING: no reachable goal this cycle; will sample again')
                    self.pause(max(1.0, self.rec['retry_delay']))
            if self.stop_requested or self.fatal or not rclpy.ok(): self.status('STOPPED or action state uncertain'); return
            if self.m['return_to_home']:
                self.status('RETURNING HOME')
                if not self.visit(home): self.status('FAILED: return home unsuccessful'); return
            self.status('COMPLETED: %d reached, %d skipped'%(reached,skipped))
        finally: self.active=False


def main():
    rclpy.init(); node=None
    try:
        node=MissionManager()
        while rclpy.ok():
            if node.requested and node.m['enabled'] and node.m['mode']!='manual' and not node.fatal: node.run_mission()
            else: node.spin()
    except KeyboardInterrupt: pass
    finally:
        if node:
            node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
