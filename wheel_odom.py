"""Independent axle odometry. No TF, actuator commands, or /odom publisher."""
import math
import os
import time
from path_ladrc.core import R,L,wheels


class Axle:
    def __init__(self):
        self.x=self.y=self.h=0.
        self.last=None

    def update(self,ns,right,left):
        if ns<=0 or not all(map(math.isfinite,(right,left))):
            raise ValueError('wheel input')
        if self.last is None:
            self.last=(ns,right,left)
            return (0.,)*5
        old,r,l=self.last
        dt=(ns-old)*1e-9
        if not 0<dt<=.12:
            raise ValueError('wheel stamp gap')
        dr,dl=R*(right-r),R*(left-l)
        ds,dh=(dr+dl)/2,(dr-dl)/L
        if max(abs(dr),abs(dl))>2.1*dt+.01:
            raise ValueError('encoder discontinuity')
        arc=ds if abs(dh)<1e-9 else ds*math.sin(dh/2)/(dh/2)
        self.x+=arc*math.cos(self.h+dh/2)
        self.y+=arc*math.sin(self.h+dh/2)
        self.h+=dh
        self.last=(ns,right,left)
        return self.x,self.y,self.h,ds/dt,dh/dt


def state(sources,age,outputs):
    if sources==0:
        return 'NO_JOINT_PUBLISHER'
    if sources>1:
        return 'DUPLICATE_JOINT_PUBLISHERS'
    if age is None:
        return 'WAITING_FOR_JOINT_DATA'
    if age>.12:
        return 'STALE_JOINT_DATA'
    return 'PUBLISHING' if outputs else 'WAITING_FOR_ODOM'


def main():
    import rclpy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import JointState
    from rclpy.qos import qos_profile_sensor_data
    rclpy.init(args=[])
    node=rclpy.create_node('path_axle_check')
    pub=node.create_publisher(Odometry,'/path_ladrc/wheel_odom',10)
    axle=Axle()
    sent=None
    print("path_axle_check /joint_states -> /path_ladrc/wheel_odom",
          "domain",os.getenv('ROS_DOMAIN_ID','default'),
          "localhost",os.getenv('ROS_LOCALHOST_ONLY','default'),flush=True)
    last_report=time.monotonic()
    last_joint=None
    received=published=0
    def report():
        nonlocal received,published,last_report
        now=time.monotonic()
        elapsed=now-last_report
        age=None if last_joint is None else now-last_joint
        sources=node.get_publishers_info_by_topic('/joint_states')
        print(state(len(sources),age,published),
              'sources=',[x.node_name for x in sources],
              'joint_Hz=%.2f odom_Hz=%.2f'%(received/elapsed,published/elapsed),
              'odom_subscribers=',pub.get_subscription_count(),flush=True)
        last_report=now
        received=published=0

    def on_joint(m):
        nonlocal sent,received,published,last_joint
        ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec
        count=node.count_publishers('/joint_states')
        age_ns=node.get_clock().now().nanoseconds-ns
        if count!=1 or not 0<=age_ns<=120000000:
            raise RuntimeError(f'/joint_states publishers={count}, age_ms={age_ns/1e6:.3f}')
        received+=1
        last_joint=time.monotonic()
        pair=wheels(m,['right_wheel_joint','left_wheel_joint'],[1,1],'position')
        x,y,h,v,w=axle.update(ns,*pair)
        if sent is None:
            sent=ns,x,y,h
            return
        old,x0,y0,h0=sent
        if ns-old<18000000:
            return
        dt=(ns-old)*1e-9
        a=Odometry()
        a.header.stamp=m.header.stamp
        a.header.frame_id='path_wheel_origin'
        a.child_frame_id='base_footprint'
        p=a.pose.pose
        p.position.x,p.position.y=x,y
        p.orientation.z,p.orientation.w=math.sin(h/2),math.cos(h/2)
        a.twist.twist.linear.x=((x-x0)*math.cos((h+h0)/2)+(y-y0)*math.sin((h+h0)/2))/dt
        a.twist.twist.angular.z=(h-h0)/dt
        pub.publish(a)
        published+=1
        sent=ns,x,y,h
    node.create_subscription(JointState,'/joint_states',on_joint,qos_profile_sensor_data)
    node.create_timer(2.,report)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()
