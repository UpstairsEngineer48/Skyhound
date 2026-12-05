#!/usr/bin/env python3
"""robot_markers.py - shows WHERE the drone and the hexapod are on the RViz map, and where they are going.

Each robot gets a coloured disc (dark ring around it, so it also shows on the white free space of the map) and an arrow
that starts at the edge of the disc and points along its current VELOCITY. The faster it moves the longer the arrow,
up to a cap, so the map stays readable. No arrow while it hovers / stands still (there is no direction then).

  in : /model/X4/odometry (drone)   /odom (hexapod)
  out: /viz/robots  visualization_msgs/MarkerArray   (RViz: MarkerArray display, already in skyhound.rviz)

colours (0..1 rgb): drone cyan, hexapod magenta - neither is red/green/blue, which belong to the victims.
"""
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker,MarkerArray
from hexacopter_control import hexa_common as hc

OUTLINE=(0.05,0.05,0.05)


class Robot:
    def __init__(s,ns,rgb,win,gain,min_len,max_len,radius):
        s.ns,s.rgb,s.gain,s.min_len,s.max_len,s.r=ns,rgb,gain,min_len,max_len,radius
        s.est=hc.VelEstimator(win)
        s.xy=None
        s.yaw=0.0
        s.seen=None            # node-clock seconds of the last odometry (for the stale check)
        s.drawn=False


class RobotMarkers(Node):
    def __init__(s):
        super().__init__('robot_markers')
        d=lambda n,v:s.declare_parameter(n,v).value
        s.drone=Robot('drone',tuple(d('drone_rgb',[0.0,0.9,1.0])),d('drone_window',0.3),d('drone_arrow_gain',0.9),
                      d('drone_arrow_min',0.3),d('drone_arrow_max',1.0),d('drone_radius',0.30))
        s.hexa=Robot('hexapod',tuple(d('hexa_rgb',[1.0,0.0,0.8])),d('hexa_window',0.6),d('hexa_arrow_gain',2.5),
                     d('hexa_arrow_min',0.25),d('hexa_arrow_max',0.8),d('hexa_radius',0.30))
        s.stale=d('stale_s',2.0)
        s.labels=d('labels',False)
        s.min_speed=d('min_speed',0.05)
        # hexapod /odom -> map (same meaning as odom_x/odom_y/odom_yaw of hexa_controller)
        s.ox,s.oy,s.oyaw=d('odom_x',0.0),d('odom_y',0.0),d('odom_yaw',0.0)
        s.create_subscription(Odometry,d('drone_topic','/model/X4/odometry'),s.on_drone,10)
        s.create_subscription(Odometry,d('hexa_topic','/odom'),s.on_hexa,10)
        s.pub=s.create_publisher(MarkerArray,'/viz/robots',10)
        s.create_timer(1.0/d('rate',10.0),s.draw)

    # ---------------------------------------------------------------- input
    def stamp(s,m):
        t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        return t if t>0.0 else s.now()                       # no sim stamp -> node clock

    def now(s):
        return s.get_clock().now().nanoseconds*1e-9

    def feed(s,r,m,x,y,yaw):
        r.xy,r.yaw,r.seen=(x,y),yaw,s.now()
        r.est.add(s.stamp(m),x,y)

    def on_drone(s,m):
        p,q=m.pose.pose.position,m.pose.pose.orientation
        s.feed(s.drone,m,p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))

    def on_hexa(s,m):
        p,q=m.pose.pose.position,m.pose.pose.orientation
        c,sn=math.cos(s.oyaw),math.sin(s.oyaw)
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        s.feed(s.hexa,m,s.ox+c*p.x-sn*p.y,s.oy+sn*p.x+c*p.y,s.oyaw+yaw)

    # ---------------------------------------------------------------- output
    def mk(s,r,i,kind,z,rgb,stamp):
        m=Marker()
        m.header.frame_id,m.header.stamp='map',stamp
        m.ns,m.id,m.type,m.action=r.ns,i,kind,Marker.ADD
        m.pose.position.x,m.pose.position.y,m.pose.position.z=r.xy[0],r.xy[1],z
        m.pose.orientation.w=1.0
        m.color.r,m.color.g,m.color.b,m.color.a=rgb[0],rgb[1],rgb[2],1.0
        return m

    def rm(s,r,i,stamp):
        m=Marker()
        m.header.frame_id,m.header.stamp='map',stamp
        m.ns,m.id,m.action=r.ns,i,Marker.DELETE
        return m

    def robot(s,r,stamp):
        out=[]
        stale=r.xy is None or s.now()-r.seen>s.stale
        if stale:
            if r.drawn:                                     # e.g. the drone was despawned -> take its marker off the map
                out+=[s.rm(r,i,stamp) for i in range(5)]
                r.drawn=False
            return out
        r.drawn=True
        for i,(dia,z,rgb) in enumerate(((2*r.r+0.12,0.05,OUTLINE),(2*r.r,0.06,r.rgb))):      # 0 ring, 1 disc
            m=s.mk(r,i,Marker.CYLINDER,z,rgb,stamp)
            m.scale.x=m.scale.y=dia
            m.scale.z=0.01
            out.append(m)
        vx,vy=r.est.vel()
        sp=math.hypot(vx,vy)
        L=hc.arrow_len(sp,r.gain,r.min_len,r.max_len,s.min_speed)
        if L<=0.0:
            out+=[s.rm(r,2,stamp),s.rm(r,3,stamp)]         # hovering / standing: no direction
        else:
            ux,uy=vx/sp,vy/sp
            a=Point(x=r.xy[0]+ux*r.r,y=r.xy[1]+uy*r.r,z=0.0)                  # starts at the edge of the disc
            b=Point(x=a.x+ux*L,y=a.y+uy*L,z=0.0)
            for i,(z,sh,hd,rgb) in enumerate(((0.07,0.14,0.32,OUTLINE),(0.08,0.08,0.22,r.rgb)),start=2):
                m=s.mk(r,i,Marker.ARROW,z,rgb,stamp)
                m.pose.position.x=m.pose.position.y=m.pose.position.z=0.0
                m.points=[Point(x=a.x,y=a.y,z=z),Point(x=b.x,y=b.y,z=z)]
                m.scale.x,m.scale.y,m.scale.z=sh,hd,0.22    # shaft dia, head dia, head length (same on both -> same tip)
                out.append(m)
        if s.labels:
            m=s.mk(r,4,Marker.TEXT_VIEW_FACING,0.5,r.rgb,stamp)
            m.scale.z=0.35
            m.text=f'{r.ns} {sp:.2f} m/s'
            out.append(m)
        return out

    def draw(s):
        stamp=s.get_clock().now().to_msg()
        ms=s.robot(s.drone,stamp)+s.robot(s.hexa,stamp)
        if ms:
            s.pub.publish(MarkerArray(markers=ms))


def main():
    rclpy.init()
    node=RobotMarkers()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__=='__main__':
    main()
