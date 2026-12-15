"""Run in sourced ROS 2 environment. Read-only telemetry; explicit goal publishing opt-in."""
import os, time, math, threading
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
import json
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from visualization_msgs.msg import MarkerArray
from std_msgs.msg import String

class Bridge(Node):
    def __init__(self):
        super().__init__('gogun_web_bridge'); self.lock=threading.Lock(); self.data={}; self.goal=None
        self.enabled=os.getenv('GOGUN_ENABLE_GOAL')=='1'; self.frame=os.getenv('GOGUN_FRAME','map')
        qos=QoSProfile(depth=5,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sub=self.create_subscription(Odometry,os.getenv('GOGUN_ODOM','/localization/kinematic_state'),self.odom,qos)
        self.markers=self.create_publisher(MarkerArray,'/gogun/goal_markers',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.pub=self.create_publisher(PoseStamped,os.getenv('GOGUN_GOAL','/planning/mission_planning/goal'),10)
        self.status=self.create_subscription(String,'/gogun/perception_status',self.perception,10)
        self.route=self.create_subscription(String,'/gogun/route_xy',self.route_cb,10)
        self.create_timer(.2,self.publish_pending); self.pending=None
    def odom(self,m):
        p=m.pose.pose.position; v=m.twist.twist.linear
        with self.lock: self.data.update(x=p.x,y=p.y,frame=m.header.frame_id,speed=math.hypot(v.x,v.y)*3.6,odom_at=time.monotonic())
    def perception(self,m):
        try:
            d=json.loads(m.data)
            with self.lock: self.data.update(perception={k:str(d.get(k,'미수신')) for k in ('lane','signal','obstacle')},perception_at=time.monotonic())
        except (ValueError,AttributeError): pass
    def route_cb(self,m):
        try:
            d=json.loads(m.data); pts=[[float(p[0]),float(p[1])] for p in d['points']]; assert d['frame_id']==self.frame and all(math.isfinite(v) for p in pts for v in p)
            with self.lock: self.data.update(route=pts,route_at=time.monotonic())
        except (ValueError,KeyError,TypeError,IndexError,AssertionError): pass
    def publish_pending(self):
        from visualization_msgs.msg import Marker
        with self.lock: g=self.pending; self.pending=None
        if g is None: return
        m=PoseStamped(); m.header.frame_id=self.frame; m.header.stamp=self.get_clock().now().to_msg(); m.pose.position.x=g['x']; m.pose.position.y=g['y']; m.pose.orientation.z=math.sin(g['yaw']/2); m.pose.orientation.w=math.cos(g['yaw']/2)
        marker=Marker(); marker.header=m.header; marker.ns='gogun'; marker.id=1; marker.type=Marker.ARROW; marker.action=Marker.ADD; marker.pose=m.pose; marker.scale.x=3.; marker.scale.y=.7; marker.scale.z=.7; marker.color.r=1.; marker.color.g=.7; marker.color.a=1.; self.markers.publish(MarkerArray(markers=[marker]))
        if g['dispatch'] and self.enabled: self.pub.publish(m)
    def snapshot(self):
        with self.lock: d=dict(self.data); d['goal']=self.goal
        now=time.monotonic(); d['fresh']=now-d.pop('odom_at',-1e9)<3; d['perception_fresh']=now-d.pop('perception_at',-1e9)<3; d['route_fresh']=now-d.pop('route_at',-1e9)<3; d['enabled']=self.enabled; return d

def main():
    rclpy.init(); node=Bridge()
    class Handler(BaseHTTPRequestHandler):
        def reply(self,d,status=200):
            b=json.dumps(d).encode(); self.send_response(status); self.send_header('Content-Type','application/json'); self.send_header('Content-Length',str(len(b))); self.end_headers(); self.wfile.write(b)
        def do_GET(self):
            if self.path=='/telemetry': self.reply(node.snapshot())
            else: self.reply({'error':'not found'},404)
        def do_POST(self):
            try:
                if self.path!='/goal': raise ValueError('unknown endpoint')
                d=json.loads(self.rfile.read(min(int(self.headers['Content-Length']),8192))); g={k:float(d[k]) for k in ('x','y','yaw')}; g['dispatch']=d.get('dispatch') is True
                if not all(math.isfinite(v) for k,v in g.items() if k!='dispatch') or d['frame_id']!=node.frame: raise ValueError('invalid goal/frame')
                if g['dispatch'] and (not node.enabled or not node.snapshot()['fresh'] or node.snapshot().get('frame')!=node.frame): raise ValueError('dispatch disabled or localization unavailable')
                with node.lock: node.goal=g; node.pending=g; node.data.pop('route',None); node.data.pop('route_at',None)
                self.reply({'queued':True,'dispatch':g['dispatch']})
            except (ValueError,KeyError,TypeError) as e: self.reply({'error':str(e)},400)
    server=ThreadingHTTPServer(('127.0.0.1',8765),Handler); threading.Thread(target=server.serve_forever,daemon=True).start()
    try: rclpy.spin(node)
    finally: server.shutdown(); node.destroy_node(); rclpy.shutdown()
if __name__=='__main__': main()
