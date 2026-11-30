"""No-hardware ROS 2 graph smoke, run after sourcing the installed workspace."""
import subprocess
import time
import rclpy
from rclpy.node import Node
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
from nav_msgs.msg import Odometry
from diagnostic_msgs.msg import DiagnosticArray
from std_srvs.srv import Trigger, SetBool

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
    child=subprocess.Popen(["ros2","run","odom_ros2","odom_node","--ros-args",
        "-p","sources:=[wheel,missing]",
        "-p","source.wheel.adapter:=odometry_twist",
        "-p","source.wheel.model:=wheel_planar_twist",
        "-p","source.wheel.topic:=/wheel/test",
        "-p","source.wheel.sensor_frame:=base_link",
        "-p","source.missing.adapter:=odometry_twist",
        "-p","source.missing.model:=wheel_planar_twist",
        "-p","source.missing.topic:=/missing/test",
        "-p","source.missing.sensor_frame:=not_connected",
        "-p","publish.timeout_s:=0.5"])
    try:
        life=node.create_client(ChangeState,"/odom/change_state")
        reset=node.create_client(Trigger,"/odom/reset_timeline")
        enable=node.create_client(SetBool,"/odom/sources/wheel/enable")
        reset_source=node.create_client(Trigger,"/odom/sources/wheel/reset")
        switch=node.create_client(SetBool,"/odom/use_ukf")
        odoms=[];diags={}
        node.create_subscription(Odometry,"/odom",lambda x:odoms.append(x),10)
        def diag(msg):
            for d in msg.status:
                diags[d.name]={kv.key:kv.value for kv in d.values}
        node.create_subscription(DiagnosticArray,"/diagnostics",diag,10)
        wheel=node.create_publisher(Odometry,"/wheel/test",10)
        missing=node.create_publisher(Odometry,"/missing/test",10)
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
        missing.publish(msg("not_connected"))
        until(node,lambda:int(diags.get("odom_ros2/source/missing",{}).get("rejected",0))>0)
        end=time.monotonic()+2.
        while time.monotonic()<end:
            wheel.publish(msg())
            rclpy.spin_once(node,timeout_sec=.03)
            time.sleep(.02)
        until(node,lambda:len(odoms)>1)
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
        until(node,lambda:wheel.get_subscription_count()==0)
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
