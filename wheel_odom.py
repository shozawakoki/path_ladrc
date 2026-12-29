"""Independent axle odometry. No TF, actuator commands, or /odom publisher."""
import math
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
    def on_joint(m):
        nonlocal sent
        ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec
        if node.count_publishers('/joint_states')!=1 or not 0<=node.get_clock().now().nanoseconds-ns<=120000000:
            raise RuntimeError('joint publisher or age')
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
        sent=ns,x,y,h
    node.create_subscription(JointState,'/joint_states',on_joint,qos_profile_sensor_data)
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
