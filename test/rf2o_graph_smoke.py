"""Actual installed optional launch, independent RF2O process -> native interval graph."""
import math
from rosgraph_msgs.msg import Clock
import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
from std_srvs.srv import Trigger
from diagnostic_msgs.msg import DiagnosticArray
from odom_ros2.msg import RelativeObservation, EstimateStatus
from smoke import until, call

def ns(x):return x.sec*10**9+x.nanosec
def main():
    rclpy.init()
    node=Node("rf2o_graph_fixture")
    with tempfile.TemporaryDirectory() as d:
        wrapper={"backend":"gtsam.fixed_lag","temporal.policy":"fixed_lag","sources":["laser"],
            "source.laser.adapter":"relative_pose","source.laser.model":"relative_pose_se2",
            "source.laser.topic":"/rf2o/relative","source.laser.sensor_frame":"base_link",
            "source.laser.reference_frame":"odom","source.laser.evidence_stream":"fixture",
            "source.laser.provenance.complete":True,"source.laser.provenance.physical_sources":["fixture_lidar"],
            "source.laser.max_interval_ns":2000000000,"source.laser.reliable":True,"publish.local_tf":False,"use_sim_time":True}
        cov=[.001,.0001,0.,.0001,.002,0.,0.,0.,.0005]
        producer={"source_id":"laser","sensor_frame":"base_link","reference_frame":"odom","evidence_stream":"fixture",
            "evidence_epoch":41,"calibration.id":"test_only","calibration.covariance":cov,
            "calibration.min_dt":.01,"calibration.max_dt":2.,"calibration.max_translation":.2,
            "calibration.max_yaw":.1,"calibration.beams":601,"calibration.angle_min":-.7,
            "calibration.angle_increment":.008,"calibration.range_min":.05,"calibration.range_max":20.,
            "calibration.max_scan_duration_s":0.,"status_timeout_s":3.,"use_sim_time":True}
        for name,params in (("odom",wrapper),("rf2o_relative",producer)):
            Path(d,name+".yaml").write_text(yaml.safe_dump({name:{"ros__parameters":params}}))
        child=subprocess.Popen(["ros2","launch","odom_ros2","rf2o.launch.py",
            "odom_params:="+str(Path(d,"odom.yaml")),"rf2o_params:="+str(Path(d,"rf2o_relative.yaml"))],start_new_session=True)
        try:
            out=[];states=[];tf=[];legacy=[];local=[];diags={}
            def diag(msg):
                for x in msg.status:diags[x.name]={k.key:k.value for k in x.values}
            def count(k):return int(diags.get("odom_ros2/source/laser",{}).get(k,0))
            node.create_subscription(RelativeObservation,"/rf2o/relative",out.append,10)
            node.create_subscription(EstimateStatus,"/odom/estimate_status",states.append,10)
            node.create_subscription(DiagnosticArray,"/diagnostics",diag,10)
            node.create_subscription(TFMessage,"/tf",tf.append,10)
            node.create_subscription(Odometry,"/odom_rf2o",legacy.append,10)
            node.create_subscription(Odometry,"/odom",local.append,10)
            scans=node.create_publisher(LaserScan,"/scan",qos_profile_sensor_data)
            clock=node.create_publisher(Clock,"/clock",10)
            tick=10_000_000_000
            life=node.create_client(ChangeState,"/odom/change_state")
            reset=node.create_client(Trigger,"/odom/sources/laser/reset")
            def trans(t):
                req=ChangeState.Request();req.transition.id=t
                assert call(node,life,req).success
            def settle(seconds=.2):
                end=time.monotonic()+seconds
                while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.025)
            def advance(ns_delta=50_000_000):
                nonlocal tick
                tick+=ns_delta
                m=Clock();m.clock.sec=tick//10**9;m.clock.nanosec=tick%10**9
                clock.publish(m);settle(.2)
            def scan(x=.3,y=.4,yaw=0.):
                advance()
                s=LaserScan();s.header.frame_id="base_link";s.header.stamp.sec=tick//10**9;s.header.stamp.nanosec=tick%10**9
                s.angle_min=-.7;s.angle_increment=.008;s.angle_max=-.7+600*.008
                s.range_min=.05;s.range_max=20.
                for i in range(601):
                    a=yaw-.7+i*.008;dx=math.cos(a);dy=math.sin(a)
                    tx=(4-x)/dx if dx>0 else (-3-x)/dx
                    ty=(3-y)/dy if dy>0 else (-2-y)/dy
                    s.ranges.append(min(tx,ty))
                scans.publish(s);settle(.15);return s
            trans(Transition.TRANSITION_CONFIGURE);trans(Transition.TRANSITION_ACTIVATE)
            until(node,lambda:scans.get_subscription_count()>0 and states)
            until(node,lambda:clock.get_subscription_count()>=2)
            advance();advance()
            a=scan();b=scan(.34,.43,.02)
            until(node,lambda:len(out)==1 and count("accepted")==1)
            z=out[-1]
            assert ns(z.start_stamp)==ns(a.header.stamp) and ns(z.end_stamp)==ns(b.header.stamp)
            assert all(abs(a-b)<.015 for a,b in zip(z.delta,[.04,.03,.02]))
            assert list(z.covariance)==cov
            until(node,lambda:ns(states[-1].estimate_stamp)==ns(b.header.stamp))
            assert not states[-1].local_valid and not local
            # On reset, a pending old generation baseline must be discarded.
            # A normal second disjoint interval must be accepted without reset.
            c0=scan();e0=scan(.34,.43,.02)
            until(node,lambda:len(out)==2 and count("accepted")==2)
            assert ns(out[-1].start_stamp)==ns(c0.header.stamp)>ns(b.header.stamp)
            scan();old=z.source_generation
            assert call(node,reset,Trigger.Request()).success
            advance();until(node,lambda:states[-1].source_generations[0]!=old);advance()
            c=scan();assert len(out)==2
            e=scan(.34,.43,.02)
            until(node,lambda:len(out)==3)
            try:
                until(node,lambda:ns(states[-1].estimate_stamp)==ns(e.header.stamp))
            except RuntimeError:
                print("RF2O_RESET_ADMISSION_DEBUG",diags,states[-1],out[-1],flush=True)
                raise
            assert count("accepted")==3
            assert out[-1].source_generation!=old and out[-1].evidence_sequence==3
            assert ns(out[-1].start_stamp)==ns(c.header.stamp)>ns(b.header.stamp)
            assert not tf and not legacy and not local
            print("RF2O_GRAPH_END_TO_END_PASS")
        finally:
            os.killpg(child.pid,signal.SIGINT)
            try:child.wait(timeout=12)
            except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
            node.destroy_node();rclpy.shutdown()
if __name__=="__main__":main()
