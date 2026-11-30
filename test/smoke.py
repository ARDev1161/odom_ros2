"""No-hardware ROS 2 graph smoke, run after sourcing the installed workspace."""
import subprocess
from pathlib import Path
from ament_index_python.packages import get_package_prefix
import time
import rclpy
from rclpy.node import Node
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, Imu
from diagnostic_msgs.msg import DiagnosticArray
from std_srvs.srv import Trigger, SetBool
from odom_ros2.msg import QualityEvidence, EstimateStatus

def until(node, predicate, timeout=15.0):
    end=time.monotonic()+timeout
    while time.monotonic()<end:
        rclpy.spin_once(node,timeout_sec=.05)
        if predicate():
            return
    raise RuntimeError("condition timed out")

def call(node, client, req):
    assert client.wait_for_service(timeout_sec=15.)
    fut=client.call_async(req)
    until(node, fut.done)
    return fut.result()

def main():
    rclpy.init()
    node=Node("odom_smoke")
    child=subprocess.Popen([str(Path(get_package_prefix("odom_ros2"))/"lib"/"odom_ros2"/"odom_node"),"--ros-args",
        "-p","sources:=[wheel,missing,imu]",
        "-p","source.wheel.adapter:=odometry_twist",
        "-p","source.wheel.model:=wheel_planar_twist",
        "-p","source.wheel.topic:=/wheel/test",
        "-p","source.wheel.sensor_frame:=base_link",
        "-p","source.missing.adapter:=odometry_twist",
        "-p","source.missing.model:=lidar_twist_se2",
        "-p","source.missing.topic:=/missing/test",
        "-p","source.missing.sensor_frame:=not_connected",
        "-p","source.missing.quality.scan_topic:=/scan/test",
        "-p","source.missing.quality.scan_max_beams:=8",
        "-p","source.imu.adapter:=imu_gyro",
        "-p","source.imu.model:=gyro_z",
        "-p","source.imu.topic:=/imu/test",
        "-p","source.imu.sensor_frame:=base_link",
        "-p","source.imu.quality.imu_numeric:=true",
        "-p","source.imu.quality.imu_max_gap_ns:=2000000000",
        "-p","source.wheel.quality.metrics:=[slip]",
        "-p","source.wheel.quality.slip.producer:=test",
        "-p","source.wheel.quality.slip.type:=scalar",
        "-p","source.wheel.quality.slip.has_minimum:=true",
        "-p","source.wheel.quality.slip.minimum:=0.0",
        "-p","source.wheel.quality.slip.has_maximum:=true",
        "-p","source.wheel.quality.slip.maximum:=1.0",
        "-p","publish.timeout_s:=0.5"])
    try:
        life=node.create_client(ChangeState,"/odom/change_state")
        reset=node.create_client(Trigger,"/odom/reset_timeline")
        enable=node.create_client(SetBool,"/odom/sources/wheel/enable")
        reset_source=node.create_client(Trigger,"/odom/sources/wheel/reset")
        switch=node.create_client(SetBool,"/odom/use_ukf")
        odoms=[];diags={};states=[]
        node.create_subscription(EstimateStatus,"/odom/estimate_status",states.append,10)
        quality=node.create_publisher(QualityEvidence,"/odom/quality",10)
        node.create_subscription(Odometry,"/odom",lambda x:odoms.append(x),10)
        def diag(msg):
            for d in msg.status:
                diags[d.name]={kv.key:kv.value for kv in d.values}
        node.create_subscription(DiagnosticArray,"/diagnostics",diag,10)
        wheel=node.create_publisher(Odometry,"/wheel/test",10)
        missing=node.create_publisher(Odometry,"/missing/test",10)
        scans=node.create_publisher(LaserScan,"/scan/test",10)
        imu=node.create_publisher(Imu,"/imu/test",10)
        reset_imu=node.create_client(Trigger,"/odom/sources/imu/reset")
        def transition(t):
            req=ChangeState.Request();req.transition.id=t
            assert call(node,life,req).success, f"transition {t} failed"
        def msg(frame="base_link",valid=True):
            x=Odometry();x.header.stamp=node.get_clock().now().to_msg()
            x.header.frame_id="odom";x.child_frame_id=frame
            x.twist.twist.linear.x=.4;x.twist.twist.angular.z=.1
            if valid:
                c=[0.]*36
                for i in (0,1,5):c[i*7]=.01
                x.twist.covariance=c
            return x
        transition(Transition.TRANSITION_CONFIGURE)
        transition(Transition.TRANSITION_ACTIVATE)
        until(node,lambda:wheel.get_subscription_count()>0 and missing.get_subscription_count()>0)
        # All-zero covariance must reject without creating a valid estimate.
        for _ in range(5):
            wheel.publish(msg(valid=False));rclpy.spin_once(node,timeout_sec=.05)
        until(node,lambda:int(diags.get("odom_ros2/source/wheel",{}).get("adapter_rejected",0))>0)
        assert not odoms
        until(node,lambda:len(states)>0 and quality.get_subscription_count()>0)
        state=states[-1]
        assert "mherb.ekf" in diags["odom_ros2/estimate"]["available_backends"]
        assert len(diags["odom_ros2/estimate"]["available_backends"].split(","))>=6
        assert not state.local_valid and state.has_planar_observability
        q=QualityEvidence();q.source_id="wheel";q.generation=state.source_generations[state.source_ids.index("wheel")]
        q.timeline_epoch=state.timeline_epoch;q.stamp=node.get_clock().now().to_msg()
        q.producer="test";q.metric="slip";q.unit="1";q.schema_version=1;q.scalar_value=.2
        quality.publish(q)
        until(node,lambda:int(diags.get("odom_ros2/source/wheel",{}).get("evidence_accepted",0))==1)
        q.scalar_value=2.;q.stamp=node.get_clock().now().to_msg();quality.publish(q)
        until(node,lambda:int(diags.get("odom_ros2/source/wheel",{}).get("evidence_rejected",0))==1)
        q.timeline_epoch+=1;quality.publish(q)
        until(node,lambda:int(diags.get("odom_ros2/estimate",{}).get("adapter_evidence_rejected",0))>0)
        assert not odoms
        until(node,lambda:scans.get_subscription_count()>0)
        scan=LaserScan();scan.header.stamp=node.get_clock().now().to_msg()
        scan.header.frame_id="not_connected";scan.angle_min=0.;scan.angle_increment=.1
        scan.range_min=.1;scan.range_max=10.;scan.ranges=[1.,float("inf"),2.,0.]
        scans.publish(scan)
        until(node,lambda:int(diags.get("odom_ros2/source/missing",{}).get("evidence_accepted",0))==5)
        assert int(diags["odom_ros2/source/missing"]["accepted"])==0 and not odoms
        rejected=int(diags["odom_ros2/estimate"]["adapter_evidence_rejected"])
        scan.header.stamp=node.get_clock().now().to_msg();scan.header.frame_id="wrong_frame";scans.publish(scan)
        until(node,lambda:int(diags["odom_ros2/estimate"]["adapter_evidence_rejected"])>rejected)
        until(node,lambda:imu.get_subscription_count()>0)
        sample=Imu();sample.header.frame_id="base_link";sample.linear_acceleration.z=9.81
        # Unknown covariance still permits objective statistics but no motion update.
        for n in range(4):
            sample.header.stamp=node.get_clock().now().to_msg()
            sample.angular_velocity.z=.01*n;imu.publish(sample)
            expected=2*(n+1)+(2 if n==3 else 0)
            until(node,lambda:int(diags.get("odom_ros2/source/imu",{}).get("evidence_accepted",0))==expected)
        assert int(diags["odom_ros2/source/imu"]["accepted"])==0 and not odoms
        old_generation=diags["odom_ros2/source/imu"]["generation"]
        assert call(node,reset_imu,Trigger.Request()).success
        until(node,lambda:diags["odom_ros2/source/imu"]["generation"]!=old_generation)
        initial=int(diags["odom_ros2/source/imu"]["evidence_accepted"])
        sample.header.stamp=node.get_clock().now().to_msg();imu.publish(sample)
        until(node,lambda:int(diags["odom_ros2/source/imu"]["evidence_accepted"])==initial+2)
        assert not odoms
        missing.publish(msg("not_connected"))
        until(node,lambda:int(diags.get("odom_ros2/source/missing",{}).get("rejected",0))>0)
        end=time.monotonic()+2.
        while time.monotonic()<end:
            wheel.publish(msg())
            rclpy.spin_once(node,timeout_sec=.03)
            time.sleep(.02)
        until(node,lambda:len(odoms)>1)
        until(node,lambda:states[-1].local_valid)
        assert states[-1].supported_rank>=3
        x=odoms[-1]
        assert x.header.frame_id=="odom" and x.child_frame_id=="base_link"
        assert x.pose.covariance[14]>=1000. and abs(x.twist.twist.linear.x-.4)<.05
        stamps=[m.header.stamp.sec*10**9+m.header.stamp.nanosec for m in odoms]
        assert all(a<b for a,b in zip(stamps,stamps[1:])), "duplicate or reversed odometry stamp"
        def feed(duration=.7):
            end=time.monotonic()+duration
            while time.monotonic()<end:
                wheel.publish(msg())
                rclpy.spin_once(node,timeout_sec=.03)
                time.sleep(.02)
        old_generation=diags["odom_ros2/source/wheel"]["generation"]
        assert call(node,switch,SetBool.Request(data=True)).success
        feed()
        until(node,lambda:diags.get("odom_ros2/estimate",{}).get("backend")=="mherb.ukf")
        assert call(node,enable,SetBool.Request(data=False)).success
        until(node,lambda:diags.get("odom_ros2/source/wheel",{}).get("enabled")=="false")
        count=len(odoms);feed(.3);assert len(odoms)==count
        assert call(node,enable,SetBool.Request(data=True)).success
        feed()
        until(node,lambda:diags.get("odom_ros2/source/wheel",{}).get("enabled")=="true")
        assert diags["odom_ros2/source/wheel"]["generation"]!=old_generation
        assert len(odoms)>count
        before=diags["odom_ros2/source/wheel"]["generation"]
        assert call(node,reset_source,Trigger.Request()).success
        feed()
        until(node,lambda:diags.get("odom_ros2/source/wheel",{}).get("generation")!=before)
        assert call(node,switch,SetBool.Request(data=False)).success
        feed()
        until(node,lambda:diags.get("odom_ros2/estimate",{}).get("backend")=="mherb.ekf")
        until(node,lambda:diags.get("odom_ros2/estimate",{}).get("local_valid")=="false")
        count=len(odoms)
        transition(Transition.TRANSITION_DEACTIVATE)
        wheel.publish(msg())
        until(node,lambda:wheel.get_subscription_count()==0 and scans.get_subscription_count()==0 and imu.get_subscription_count()==0 and quality.get_subscription_count()==0)
        assert len(odoms)==count
        assert call(node,reset,Trigger.Request()).success
        transition(Transition.TRANSITION_CLEANUP)
        print("ROS_SMOKE_PASS")
    finally:
        child.terminate()
        try:child.wait(timeout=8)
        except subprocess.TimeoutExpired:child.kill();child.wait()
        node.destroy_node();rclpy.shutdown()
if __name__=="__main__":
    main()
