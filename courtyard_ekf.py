"""Experiment-only adapter: no geographical exclusion, one update per new RTK fix."""
import math
from antenna import AXLE_GPS, OFFSET, axle_message
import os
import re
import time
from collections import Counter


class FixGate:
    def __init__(self):
        self.utc=None
        self.pending=None
        self.reason='waiting'

    def accept(self,data,now):
        self.pending=None
        self.reason='invalid'
        try:
            h,g=data.split('GGA:')
            f=g.strip().split(',')
            t=f[1]
            if not f[0].endswith('GGA') or not re.fullmatch(
                    r'(?:[01][0-9]|2[0-3])[0-5][0-9][0-5][0-9](?:\.[0-9]+)?',t):
                return False
            if f[3]!='N' or f[5]!='E' or not h.startswith('HDT:$GNHDT,'):
                return False
            lat,lon,heading,hdop,alt=map(float,(f[2],f[4],h.split(',')[1],f[8],f[9]))
            if not all(map(math.isfinite,(lat,lon,heading,hdop,alt))):
                return False
            if not (0<lat<9000 and 0<lon<18000 and lat%100<60 and lon%100<60
                    and 0<=heading<=360 and hdop>0 and int(f[7])>0):
                return False
            u=int(t[:2])*3600+int(t[2:4])*60+float(t[4:])
            if self.utc is not None and not 0<(u-self.utc)%86400<43200:
                self.reason='utc_repeat_or_reverse'
                return False
            self.utc=u
            if int(f[6])!=4:
                self.reason='not_fixed'
                return False
        except (ValueError,IndexError):
            return False
        self.pending=now
        self.reason='ready'
        return True

    def consume(self,now):
        stamp=self.pending
        self.pending=None
        if stamp is None:
            return self.reason
        self.reason='no_new_fix'
        return 'fix' if 0<=now-stamp<=.3 else 'stale'


def build(base,gps_base,*,publish_axle=False):
    class Experiment(base):
        def __init__(self):
            super().__init__()
            # Only the paired conversion callback below may supply observations.
            if not self.destroy_subscription(self.sub_b):
                raise RuntimeError('could not isolate GPS subscription')
            self.gate=FixGate()
            self.counts=Counter()
            self.ekf_publish_TF=False
            self.last_combine=None

        def sensor_a_callback(self,msg):
            super().sensor_a_callback(msg)
            self.last_combine=time.monotonic()

        def determination_of_R(self):
            self.decision=self.gate.consume(time.monotonic())
            self.gps_rr_flag=int(self.decision=='fix' and self.GpsXY is not None)
            saved=self.GpsXY
            # Reviewed upstream skips its geographic block when GpsXY is None.
            # Restore it BEFORE the existing measurement update.
            self.GpsXY=None
            try:
                result=super().determination_of_R()
            finally:
                self.GpsXY=saved
            if self.gps_rr_flag!=int(self.decision=='fix' and saved is not None):
                raise RuntimeError('unexpected EKF policy')
            return result

        def KalfGPSXY(self,*args,**kwargs):
            if not self.is_initialized or self.decision!='fix':
                raise RuntimeError('unexpected GPS update')
            result=super().KalfGPSXY(*args,**kwargs)
            self.counts['gps_update']+=1
            return result

        def KalfXY(self,*args,**kwargs):
            result=super().KalfXY(*args,**kwargs)
            self.counts['prediction_only']+=1
            self.counts[self.decision]+=1
            return result

    class Receiver(gps_base):
        def __init__(self,filter_node):
            self.ekf=filter_node
            super().__init__()
            if publish_axle:
                self.axle_pub=self.create_publisher(type(self.odom_msg),AXLE_GPS,10)

        def get_gps_data(self,msg):
            e=self.ekf
            if not e.gate.accept(msg.data,time.monotonic()):
                e.counts['rejected_'+e.gate.reason]+=1
                return
            previous=self.odom_msg.header.stamp
            super().get_gps_data(msg)
            if self.odom_msg.header.stamp==previous:
                e.gate.pending=None
                e.gate.reason='no_conversion'
                return
            observation=self.odom_msg
            if publish_axle:
                observation=axle_message(observation)
                self.axle_pub.publish(observation)
            e.sensor_b_callback(observation)
            e.counts['fix_received']+=1
    return Experiment,Receiver


def main():
    if os.getenv('ROS_DOMAIN_ID')!='92' or os.getenv('ROS_LOCALHOST_ONLY')!='1':
        raise SystemExit('local domain 92 only')
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from try_navigation.ekf_myself_gps import ExtendedKalmanFilter
    from orange_gnss.gnss_odom_publisher_ttyUSB import GPSData
    from std_msgs.msg import String
    import json
    rclpy.init(args=['--ros-args','-p','ekf_publish_TF:=false','--log-level','warn'])
    E,G=build(ExtendedKalmanFilter,GPSData,publish_axle=True)
    e=E()
    g=G(e)
    pub=e.create_publisher(String,'/path_ladrc/ekf_stats',10)
    def report():
        for t in (AXLE_GPS,'/fusion/odom','/odom/UM982','/gps_raw','/odom/combine'):
            if e.count_publishers(t)>1:
                raise RuntimeError('duplicate '+t)
        data=dict(mode='no_geographic_exclusion',gps_update=0,prediction_only=0)
        data.update(e.counts)
        data.update(gnss_offset_m=OFFSET,position_point='axle',gnss_topic=AXLE_GPS)
        data['combine_rx_age_s']=None if e.last_combine is None else round(time.monotonic()-e.last_combine,3)
        msg=String()
        msg.data=json.dumps(data)
        pub.publish(msg)
        print(msg.data,flush=True)
    e.create_timer(2.,report)
    executor=SingleThreadedExecutor()
    executor.add_node(e)
    executor.add_node(g)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        g.destroy_node()
        e.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()
