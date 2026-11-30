"""Record a deterministic ROS bag, replay in acquisition order under /clock.
The reader drives the ROS graph one sample at a time so CI is not dependent on
wall-clock DDS scheduling. This is a real serialized SQLite rosbag2 fixture."""
import tempfile
import os
import subprocess
import time
import rclpy
from rclpy.node import Node
from rclpy.serialization import serialize_message, deserialize_message
from rclpy.qos import QoSProfile, DurabilityPolicy
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
from std_srvs.srv import Trigger
from odom_ros2.msg import EstimateStatus, GlobalObservation, GlobalCorrection
from geometry_msgs.msg import PoseWithCovarianceStamped
import rosbag2_py
from smoke import until, call
from pathlib import Path
from ament_index_python.packages import get_package_prefix

NS=10**9

def ns(msg):
    return msg.sec*NS+msg.nanosec

def set_time(msg,t):
    msg.sec=t//NS
    msg.nanosec=t%NS

def create_bag(path):
    w=rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=path,storage_id="sqlite3"),
           rosbag2_py.ConverterOptions("cdr","cdr"))
    w.create_topic(rosbag2_py.TopicMetadata(id=0,name="/wheel/bag",type="nav_msgs/msg/Odometry",serialization_format="cdr"))
    for k in range(21):
        t=10*NS+k*100_000_000
        x=Odometry();set_time(x.header.stamp,t);x.header.frame_id="odom";x.child_frame_id="rotated_sensor"
        x.twist.twist.linear.y=-.4
        c=[0.]*36
        for i in (0,1,5):c[7*i]=.0001
        x.twist.covariance=c
        w.write("/wheel/bag",serialize_message(x),t)
    del w

def main():
    with tempfile.TemporaryDirectory() as tmp:
        bag=os.path.join(tmp,"fixture");create_bag(bag)
        r=rosbag2_py.SequentialReader()
        r.open(rosbag2_py.StorageOptions(uri=bag,storage_id="sqlite3"),
               rosbag2_py.ConverterOptions("cdr","cdr"))
        rclpy.init()
        node=Node("odom_bag_fixture")
        child=subprocess.Popen([str(Path(get_package_prefix("odom_ros2"))/"lib"/"odom_ros2"/"odom_node"),"--ros-args",
            "-p","use_sim_time:=true","-p","publish.local_tf:=true",
            "-p","global.enabled:=true","-p","publish.global_tf:=true","-p","global.stream:=fixture_map",
            "-p","sources:=[wheel]","-p","source.wheel.adapter:=odometry_twist",
            "-p","source.wheel.model:=wheel_planar_twist","-p","source.wheel.topic:=/wheel/bag",
            "-p","source.wheel.sensor_frame:=rotated_sensor"])
        try:
            life=node.create_client(ChangeState,"/odom/change_state")
            reset=node.create_client(Trigger,"/odom/reset_timeline")
            global_reset=node.create_client(Trigger,"/odom/reset_global_alignment")
            clock=node.create_publisher(Clock,"/clock",10)
            wheel=node.create_publisher(Odometry,"/wheel/bag",10)
            static=node.create_publisher(TFMessage,"/tf_static",QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
            states=[];out=[];tf=[];global_tf=[];global_poses=[];events=[]
            node.create_subscription(GlobalCorrection,"/odom/global_correction",events.append,QoSProfile(depth=16,durability=DurabilityPolicy.TRANSIENT_LOCAL))
            global_in=node.create_publisher(GlobalObservation,"/odom/global_observation",10)
            node.create_subscription(PoseWithCovarianceStamped,"/global_pose",global_poses.append,10)
            node.create_subscription(EstimateStatus,"/odom/estimate_status",states.append,10)
            node.create_subscription(Odometry,"/odom",out.append,10)
            def on_tf(m):
                for x in m.transforms:
                    (global_tf if x.header.frame_id=="map" else tf).append(x)
            node.create_subscription(TFMessage,"/tf",on_tf,10)
            def transition(t):
                req=ChangeState.Request();req.transition.id=t
                assert call(node,life,req).success
            def tick(t):
                c=Clock();set_time(c.clock,t);clock.publish(c)
                until(node,lambda:states and ns(states[-1].stamp)==t)
            def mount():
                t=TransformStamped();t.header.frame_id="base_link";t.child_frame_id="rotated_sensor"
                t.transform.rotation.z=2**-.5;t.transform.rotation.w=2**-.5
                static.publish(TFMessage(transforms=[t]))
            transition(Transition.TRANSITION_CONFIGURE)
            transition(Transition.TRANSITION_ACTIVATE)
            try:
                until(node,lambda:wheel.get_subscription_count()>0 and clock.get_subscription_count()>0 and static.get_subscription_count()>0 and global_in.get_subscription_count()>0)
            except RuntimeError as exc:
                raise RuntimeError(f'Discovery: wheel={wheel.get_subscription_count()} clock={clock.get_subscription_count()} static={static.get_subscription_count()} child={child.poll()}') from exc
            tick(10*NS)
            mount()
            # Let the independent TF listener consume the durable static transform.
            time.sleep(.3)
            count=0
            while r.has_next():
                topic,data,t=r.read_next();assert topic=="/wheel/bag"
                m=deserialize_message(data,Odometry);assert ns(m.header.stamp)==t
                tick(t+1_000_000)
                wheel.publish(m)
                until(node,lambda:out and ns(out[-1].header.stamp)==t)
                assert abs(out[-1].twist.twist.linear.x-.4)<.01
                assert abs(out[-1].twist.twist.linear.y)<.01
                count+=1
                if count in (2,4):
                    z=GlobalObservation();set_time(z.stamp,t);z.timeline_epoch=states[-1].timeline_epoch
                    z.evidence_stream="fixture_map";z.evidence_epoch=1;z.evidence_sequence=count;z.map_frame="map";z.sensor_frame="base_link"
                    z.position_only=count==2;z.pose.position.x=10+out[-1].pose.pose.position.x;z.pose.position.y=2.
                    z.pose.orientation.w=1.;z.covariance=[.01,0.,0.,.01] if z.position_only else [.01,0.,0.,0.,.01,0.,0.,0.,.01]
                    global_in.publish(z)
                    if count==2:
                        time.sleep(.3);rclpy.spin_once(node,timeout_sec=.1);assert not global_poses and not global_tf
                    else:
                        until(node,lambda:states[-1].global_valid and global_tf and global_poses)
                        assert abs(global_tf[-1].transform.translation.x-10.)<.001
                        assert abs(global_tf[-1].transform.translation.y-2.)<.001
                        assert global_tf[-1].child_frame_id=="odom"
                        until(node,lambda:events and events[-1].has_current and states[-1].has_global_revision)
                        revision=events[-1].revision;local_count=len(out);tf_count=len(global_tf);pose_count=len(global_poses)
                        assert call(node,global_reset,Trigger.Request()).success
                        until(node,lambda:events[-1].kind==GlobalCorrection.RESET and not states[-1].global_valid)
                        z.evidence_sequence=5;z.pose.position.x+=1.
                        global_in.publish(z)
                        until(node,lambda:events[-1].revision>revision+1 and states[-1].global_valid and len(global_poses)>pose_count)
                        assert ns(global_poses[-1].header.stamp)==t
                        assert abs(global_poses[-1].pose.pose.position.x-z.pose.position.x)<.001
                        assert not states[-1].global_tf_current
                        assert len(out)==local_count and len(global_tf)==tf_count
                if count==5:
                    until(node,lambda:global_tf and ns(global_tf[-1].header.stamp)==t and states[-1].global_tf_current)
                    assert abs(global_tf[-1].transform.translation.x-11.)<.001
            assert count==21
            assert abs(out[-1].pose.pose.position.x-.8)<.03
            assert all(ns(a.header.stamp)<ns(b.header.stamp) for a,b in zip(out,out[1:]))
            until(node,lambda:len(tf)>=count)
            assert all(t.header.frame_id=="odom" and t.child_frame_id=="base_link" for t in tf)
            assert [ns(x.header.stamp) for x in tf]==[ns(x.header.stamp) for x in out]
            # Pause simulation: wall time alone must not produce motion or a new stamp.
            before=len(out);time.sleep(.7)
            rclpy.spin_once(node,timeout_sec=.1);assert len(out)==before
            tick(13*NS);until(node,lambda:not states[-1].local_valid and not states[-1].global_valid)
            tick(5*NS);until(node,lambda:states[-1].clock_fault and not states[-1].local_valid)
            old_epoch=states[-1].timeline_epoch
            m.header.stamp.sec=5;m.header.stamp.nanosec=0;wheel.publish(m)
            time.sleep(.2);rclpy.spin_once(node,timeout_sec=.1);assert len(out)==before
            transition(Transition.TRANSITION_DEACTIVATE)
            assert call(node,reset,Trigger.Request()).success
            transition(Transition.TRANSITION_ACTIVATE)
            tick(6*NS);mount();time.sleep(.3)
            until(node,lambda:states[-1].timeline_epoch==old_epoch+1 and not states[-1].clock_fault and not states[-1].global_valid)
            set_time(m.header.stamp,6*NS);wheel.publish(m)
            until(node,lambda:len(out)>before)
            assert ns(out[-1].header.stamp)==6*NS and abs(out[-1].pose.pose.position.x)<.01
            print("ROSBAG_REPLAY_PASS samples=21 simulated_s=2 position_error_m=",abs(out[before-1].pose.pose.position.x-.8))
            transition(Transition.TRANSITION_DEACTIVATE)
            transition(Transition.TRANSITION_CLEANUP)
        finally:
            child.terminate()
            try:child.wait(timeout=8)
            except subprocess.TimeoutExpired:child.kill();child.wait()
            node.destroy_node();rclpy.shutdown()

if __name__=="__main__":
    main()
