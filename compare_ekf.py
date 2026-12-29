"""Stationary timing comparison. Does not replace or feed the running EKF."""
import csv
import json
import os
import time
from datetime import datetime,timezone
from pathlib import Path
from shadow_timing import stats

EVENT='/path_ladrc/diagnostic/fusion_event'
TOPICS={'input':'/odom/combine','baseline':'/fusion/odom','event':EVENT}


def event_class(base):
    class EventEKF(base):
        def __init__(self):
            super().__init__()
            self.timer.cancel()
            if self.fused_pub.topic_name!=EVENT or self.ekf_publish_TF:
                raise RuntimeError('diagnostic topic isolation failed')
            self.last_input=0

        def sensor_a_callback(self,data):
            stamp=data.header.stamp
            ns=stamp.sec*10**9+stamp.nanosec
            if ns<=self.last_input:
                raise ValueError('combine timestamp')
            self.last_input=ns
            super().sensor_a_callback(data)
            if self.GpsXY is not None:
                self.publish_fused_value()
    return EventEKF


def metrics(rows):
    if len(rows)<2:
        raise ValueError('missing output')
    out={'n':len(rows)}
    for i,k in enumerate(('rx','stamp')):
        dt=[(b[i]-a[i])*1e-6 for a,b in zip(rows,rows[1:])]
        if min(dt)<=0:
            raise ValueError('non-increasing '+k)
        out[k+'_ms']=stats(dt)
        out[k+'_over150']=sum(x>150 for x in dt)
    return out


def main():
    if os.getenv('ROS_DOMAIN_ID')!='92' or os.getenv('ROS_LOCALHOST_ONLY')!='1':
        raise SystemExit('use local domain 92')
    import rclpy
    from nav_msgs.msg import Odometry
    from try_navigation.ekf_myself_gps import ExtendedKalmanFilter
    rclpy.init(args=['--ros-args','-r','__node:=path_event_diagnostic','-r',
                     '/fusion/odom:='+EVENT,'-p','ekf_publish_TF:=false','--log-level','warn'])
    # Monitor must not inherit remaps. A single executor timestamps both outputs.
    monitor=rclpy.create_node('path_event_monitor',use_global_arguments=False)
    node=None
    rows={k:[] for k in TOPICS}
    def take(k,m):
        s=m.header.stamp
        rows[k].append((time.monotonic_ns(),s.sec*10**9+s.nanosec))
    try:
        node=event_class(ExtendedKalmanFilter)()
        for k,topic in TOPICS.items():
            monitor.create_subscription(Odometry,topic,lambda m,k=k:take(k,m),10)
        executor=rclpy.executors.SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(monitor)
        print('Keep stationary. Waiting for input and both EKFs.',flush=True)
        deadline=time.monotonic()+20
        start=None
        check=0
        while rclpy.ok():
            executor.spin_once(timeout_sec=.05)
            now=time.monotonic()
            if now>=check:
                check=now+1
                counts=[monitor.count_publishers(t) for t in (*TOPICS.values(),'/odom/UM982')]
                if max(counts)>1 or monitor.count_publishers('/cmd_vel'):
                    raise RuntimeError('duplicate source or cmd_vel publisher')
                if start is not None and min(counts)<1:
                    raise RuntimeError('source lost')
            if start is None:
                if now>deadline:
                    raise TimeoutError(str({k:len(v) for k,v in rows.items()}))
                if min(counts)==1 and all(len(v)>=10 for v in rows.values()):
                    start=time.monotonic_ns()
                    print('Recording 30 s',flush=True)
            elif time.monotonic_ns()-start>=30000000000:
                break
        if not rclpy.ok():
            return
        root=Path.home()/'ladrc_trials'/'ekf_timing'/datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
        root.mkdir(parents=True)
        print(root)
        result={}
        for k,v in rows.items():
            window=[a for a in v if start<=a[0]<start+30000000000]
            with (root/(k+'.csv')).open('x',newline='') as f:
                w=csv.writer(f)
                w.writerow(['rx_monotonic_ns','stamp_ns'])
                w.writerows(window)
            result[k]=metrics(window)
            result[k]['end_age_ms']=round((start+30000000000-window[-1][0])/1e6,3)
        data=json.dumps(result,indent=2)
        (root/'summary.json').write_text(data+'\n')
        print(data)
    finally:
        if node is not None:
            node.destroy_node()
        monitor.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()
