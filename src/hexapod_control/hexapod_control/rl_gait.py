#!/usr/bin/env python3
import json
import os
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu,JointState
from trajectory_msgs.msg import JointTrajectory,JointTrajectoryPoint

def elu(x):
    return np.where(x>0,x,np.expm1(np.minimum(x,0.0)))

def default_base():
    try:
        return os.path.join(get_package_share_directory("hexapod_control"),"policies","hexa_policy")
    except Exception:
        return "hexa_policy"

class Pacer:
    """fires once per dt of SIM time (the IMU stamp), so the policy runs at 62.5 Hz per simulated second at any real-time factor"""
    def __init__(s,dt):
        s.dt=dt
        s.nxt=None
    def due(s,t):
        if s.nxt is None:
            s.nxt=t+s.dt
            return False
        if t<s.nxt:
            return False
        s.nxt+=s.dt
        if s.nxt<=t:
            s.nxt=t+s.dt
        return True

class RLGait(Node):
    def __init__(self):
        super().__init__("rl_gait")
        self.declare_parameter("policy_base",default_base())
        self.declare_parameter("pace","wall")
        self.declare_parameter("joint_prefix","hexa_")
        self.declare_parameter("topic","/hexapod_joint_trajectory_controller/joint_trajectory")
        self.declare_parameter("stand_time",2.0)
        self.declare_parameter("cmd_timeout",0.5)
        self.declare_parameter("speed_scale",1.0)
        self.declare_parameter("yaw_hold",True)
        self.declare_parameter("yaw_kp",1.0)
        self.declare_parameter("yaw_max",0.3)
        self.declare_parameter("track_hold",True)
        self.declare_parameter("track_kp",0.8)
        self.declare_parameter("track_max",0.1)
        self.declare_parameter("track_ki",0.3)
        self.declare_parameter("debug",False)
        self.declare_parameter("hold_idle",True)
        self.declare_parameter("idle_time",0.2)
        self.declare_parameter("stand_move",0.6)

        base=self.get_parameter("policy_base").value
        w=np.load(base+".npz")
        c=json.load(open(base+".json"))
        self.c=c
        self.W=[w["W"+str(i)] for i in range(4)]
        self.B=[w["B"+str(i)] for i in range(4)]
        assert self.W[0].shape[1]==63 and self.W[-1].shape[0]==18,"unexpected network shape"

        pre=self.get_parameter("joint_prefix").value
        self.names=[pre+n for n in c["joint_names"]]
        self.idx={n:i for i,n in enumerate(self.names)}
        self.dp=np.array(c["dp"],dtype=np.float32)
        self.lo=np.array(c["ctrl_lo"],dtype=np.float32)
        self.hi=np.array(c["ctrl_hi"],dtype=np.float32)
        self.dt=c["dt"]
        self.cs=np.array([c["slv"],c["slv"],c["sav"]],dtype=np.float32)
        self.cmax=np.array([c["vx"],c["vy"],c["wz"]],dtype=np.float32)
        self.stand_ticks=int(self.get_parameter("stand_time").value/self.dt)
        self.to_ticks=int(self.get_parameter("cmd_timeout").value/self.dt)
        self.hold=bool(self.get_parameter("hold_idle").value)
        self.idle_ticks=max(1,int(self.get_parameter("idle_time").value/self.dt))
        self.idle_n=0
        self.ss=float(self.get_parameter("speed_scale").value)
        self.yh=bool(self.get_parameter("yaw_hold").value)
        self.ykp=float(self.get_parameter("yaw_kp").value)
        self.ymax=float(self.get_parameter("yaw_max").value)
        self.yref=None
        self.th=bool(self.get_parameter("track_hold").value)
        self.tkp=float(self.get_parameter("track_kp").value)
        self.tmax=float(self.get_parameter("track_max").value)
        self.tki=float(self.get_parameter("track_ki").value)
        self.dbg=bool(self.get_parameter("debug").value)
        self.ti=0.0
        self.tref=None
        self.tang=0.0
        self.tth=0.0
        self.pos=None
        self.oyaw=0.0
        self.standing=False

        self.q=np.zeros(18,dtype=np.float32)
        self.dq=np.zeros(18,dtype=np.float32)
        self.seen=np.zeros(18,dtype=bool)
        self.quat=None
        self.gyro=np.zeros(3,dtype=np.float32)
        self.cmd=np.zeros(3,dtype=np.float32)
        self.cmd_tick=-10**9
        self.a=np.zeros(18,dtype=np.float32)
        self.n=0
        self.started=False
        self.stamp=0.0
        self.w0=None
        self.s0=0.0
        self.nimu=0
        self.njs=0
        self.nstep=0
        self.err=[]
        self.last_target=None

        self.pub=self.create_publisher(JointTrajectory,self.get_parameter("topic").value,10)
        self.create_subscription(Imu,"/imu",self.imu_cb,qos_profile_sensor_data)
        self.create_subscription(JointState,"/joint_states",self.joint_cb,10)
        self.create_subscription(Twist,"/cmd_vel",self.cmd_cb,10)
        self.create_subscription(Odometry,"/odom",self.odom_cb,10)
        if self.get_parameter("pace").value=="sim":
            self.pacer=Pacer(self.dt)
            self.timer=self.create_timer(0.004,self.tick)
        else:
            self.timer=self.create_timer(self.dt,self.update)
        self.get_logger().info("waiting for /imu and /joint_states")

    def imu_cb(self,m):
        o=m.orientation
        self.quat=(o.w,o.x,o.y,o.z)
        self.stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        self.nimu+=1
        g=m.angular_velocity
        self.gyro=np.array([g.x,g.y,g.z],dtype=np.float32)

    def joint_cb(self,m):
        self.njs+=1
        has_v=len(m.velocity)==len(m.name)
        for k,n in enumerate(m.name):
            i=self.idx.get(n)
            if i is None:
                continue
            self.q[i]=m.position[k]
            if has_v:
                self.dq[i]=m.velocity[k]
            self.seen[i]=True

    def odom_cb(self,m):
        p=m.pose.pose.position
        o=m.pose.pose.orientation
        self.pos=(p.x,p.y)
        self.oyaw=float(np.arctan2(2*(o.w*o.z+o.x*o.y),1-2*(o.y*o.y+o.z*o.z)))

    def cmd_cb(self,m):
        self.cmd=np.array([m.linear.x,m.linear.y,m.angular.z],dtype=np.float32)
        self.cmd_tick=self.n

    def gravity_body(self):
        w,x,y,z=self.quat
        return np.array([-2*(x*z-w*y),-2*(y*z+w*x),-(1-2*(x*x+y*y))],dtype=np.float32)

    def yaw(self):
        w,x,y,z=self.quat
        return float(np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z)))

    def build_obs(self,cmd):
        c=self.c
        o=np.concatenate((self.gyro*c["sav"],self.gravity_body(),cmd*self.cs,(self.q-self.dp)*c["sdq"],self.dq*c["sdv"],self.a))
        return np.clip(o,-c["clo"],c["clo"]).astype(np.float32)

    def policy(self,o):
        x=o
        for i in range(3):
            x=elu(self.W[i]@x+self.B[i])
        return self.W[3]@x+self.B[3]

    def publish(self,pos,t=0.0):
        m=JointTrajectory()
        m.joint_names=self.names
        p=JointTrajectoryPoint()
        p.positions=[float(v) for v in pos]
        p.time_from_start=Duration(sec=int(t),nanosec=int((t%1.0)*1e9))
        m.points=[p]
        self.pub.publish(m)

    def tick(self):
        if self.quat is not None and self.pacer.due(self.stamp):
            self.update()

    def update(self):
        if self.quat is None or not self.seen.all():
            return
        if not self.started:
            self.started=True
            self.n=0
            self.publish(self.dp,self.get_parameter("stand_time").value)
            self.get_logger().info("standing, policy starts after stand_time")
            return
        self.n+=1
        if self.n<self.stand_ticks:
            return
        cmd=np.clip(self.cmd*self.ss,-self.cmax,self.cmax)
        if self.n-self.cmd_tick>self.to_ticks or np.linalg.norm(cmd[:2])<0.02:
            cmd=cmd*0.0 if self.n-self.cmd_tick>self.to_ticks else np.array([0.0,0.0,cmd[2]],dtype=np.float32)
        if self.hold:
            idle=bool(np.all(np.abs(cmd)<0.02))
            self.idle_n=self.idle_n+1 if idle else 0
            if idle:
                self.yref=None
                self.tref=None
                if self.idle_n>=self.idle_ticks and not self.standing:
                    self.standing=True
                    self.a=np.zeros(18,dtype=np.float32)
                    self.last_target=None
                    self.publish(self.dp,self.get_parameter("stand_move").value)
                    self.get_logger().info("no command: policy paused, holding the stand pose")
                self.report()
                return
            if self.standing:
                self.standing=False
                self.get_logger().info("command received: policy running")
        straight=abs(cmd[2])<0.02 and float(np.linalg.norm(cmd[:2]))>=0.02
        if self.yh:
            if straight:
                y=self.yaw()
                if self.yref is None:
                    self.yref=y
                e=(self.yref-y+np.pi)%(2*np.pi)-np.pi
                cmd=np.array([cmd[0],cmd[1],np.clip(self.ykp*e,-self.ymax,self.ymax)],dtype=np.float32)
            else:
                self.yref=None
        if self.th and self.pos is not None:
            if straight:
                ang=float(np.arctan2(cmd[1],cmd[0]))
                if self.tref is None or abs((ang-self.tang+np.pi)%(2*np.pi)-np.pi)>0.15:
                    self.tref=self.pos
                    self.tang=ang
                    self.tth=self.oyaw+ang
                    self.ti=0.0
                nx,ny=-np.sin(self.tth),np.cos(self.tth)
                e=(self.pos[0]-self.tref[0])*nx+(self.pos[1]-self.tref[1])*ny
                raw=-(self.tkp*e+self.tki*self.ti)
                c=float(np.clip(raw,-self.tmax,self.tmax))
                if abs(raw)<self.tmax:
                    self.ti+=e*self.dt
                if self.dbg and self.n%62==0:
                    self.get_logger().info(f"track: off-line {e:+.3f} m | lateral correction {c:+.3f} m/s | cmd to policy ({cmd[0]:+.2f},{cmd[1]:+.2f},{cmd[2]:+.2f}) | pos ({self.pos[0]:+.2f},{self.pos[1]:+.2f})")
                wx,wy=c*nx,c*ny
                cy,sy=np.cos(self.oyaw),np.sin(self.oyaw)
                cmd=np.clip(np.array([cmd[0]+cy*wx+sy*wy,cmd[1]-sy*wx+cy*wy,cmd[2]],dtype=np.float32),-self.cmax,self.cmax)
            else:
                self.tref=None
        act=self.policy(self.build_obs(cmd))
        self.a=np.clip(act*self.c["asc"],-self.c["acl"],self.c["acl"]).astype(np.float32)
        if self.last_target is not None:
            self.err.append(float(np.mean(np.abs(self.last_target-self.q))))
        self.last_target=np.clip(self.dp+self.a,self.lo,self.hi)
        self.publish(self.last_target)
        self.nstep+=1
        self.report()

    def report(self):
        now=time.monotonic()
        if self.w0 is None:
            self.w0=now
            self.s0=self.stamp
            return
        if now-self.w0<3.0:
            return
        ws=now-self.w0
        ss=self.stamp-self.s0
        if ss>0:
            e=float(np.mean(self.err)) if self.err else 0.0
            self.get_logger().info(f"real-time factor {ss/ws:.2f} | policy steps per sim s {self.nstep/ss:.1f} (want {1/self.dt:.1f}) | imu {self.nimu/ss:.0f} Hz | joint_states {self.njs/ss:.0f} Hz | mean tracking err {e:.3f} rad")
        self.w0=now
        self.s0=self.stamp
        self.nimu=0
        self.njs=0
        self.nstep=0
        self.err=[]

def main(args=None):
    rclpy.init(args=args)
    node=RLGait()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()

if __name__=="__main__":
    main()
