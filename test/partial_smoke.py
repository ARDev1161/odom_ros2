"""Partial floor flow + independent gyro, plus strict calibrated heading admission."""
import subprocess
from pathlib import Path
from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.node import Node
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
from geometry_msgs.msg import TwistWithCovarianceStamped, PoseWithCovarianceStamped
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from diagnostic_msgs.msg import DiagnosticArray
from smoke import until, call

def main():
    rclpy.init()
    node=Node("partial_fixture")
    child=subprocess.Popen([str(Path(get_package_prefix("odom_ros2"))/"lib"/"odom_ros2"/"odom_node"),"--ros-args",
        "-p","sources:=[flow,gyro,heading,ahrs]",
        "-p","source.flow.adapter:=twist","-p","source.flow.model:=floor_flow_xy","-p","source.flow.topic:=/flow",
        "-p","source.gyro.adapter:=imu_gyro","-p","source.gyro.model:=gyro_z","-p","source.gyro.topic:=/gyro",
        "-p","source.heading.adapter:=pose_heading","-p","source.heading.model:=ahrs_yaw","-p","source.heading.topic:=/heading",
        "-p","source.heading.provenance.complete:=true","-p","source.heading.provenance.physical_sources:=[heading_camera]",
        "-p","source.ahrs.adapter:=imu_ahrs","-p","source.ahrs.model:=ahrs_yaw","-p","source.ahrs.topic:=/ahrs",
        "-p","source.ahrs.provenance.complete:=true","-p","source.ahrs.provenance.physical_sources:=[independent_ahrs]",
        "-p","source.ahrs.orientation_reference_frame:=odom"])
    try:
        life=node.create_client(ChangeState,"/odom/change_state")
        diags={};out=[]
        def diag(msg):
            for d in msg.status:diags[d.name]={kv.key:kv.value for kv in d.values}
        node.create_subscription(DiagnosticArray,"/diagnostics",diag,10)
        node.create_subscription(Odometry,"/odom",out.append,10)
        flow=node.create_publisher(TwistWithCovarianceStamped,"/flow",10)
        gyro=node.create_publisher(Imu,"/gyro",10)
        heading=node.create_publisher(PoseWithCovarianceStamped,"/heading",10)
        ahrs=node.create_publisher(Imu,"/ahrs",10)
        for transition in (Transition.TRANSITION_CONFIGURE,Transition.TRANSITION_ACTIVATE):
            req=ChangeState.Request();req.transition.id=transition
            assert call(node,life,req).success
        until(node,lambda:all(p.get_subscription_count()>0 for p in (flow,gyro,heading,ahrs)))
        def count(src,key):return int(diags.get("odom_ros2/source/"+src,{}).get(key,0))
        def send(pub,z):
            z.header.stamp=node.get_clock().now().to_msg();pub.publish(z)
        f=TwistWithCovarianceStamped();f.header.frame_id="base_link"
        f.twist.twist.linear.x=.4;f.twist.twist.linear.y=.2;f.twist.twist.angular.z=float("nan")
        c=[0.]*36;c[0]=.01;c[7]=.01;f.twist.covariance=c
        send(flow,f);until(node,lambda:count("flow","accepted")==1)
        assert not out
        h=PoseWithCovarianceStamped();h.header.frame_id="odom";h.pose.pose.orientation.w=1.
        c=[0.]*36;c[35]=.01;h.pose.covariance=c
        send(heading,h);until(node,lambda:count("heading","accepted")==1)
        a=Imu();a.header.frame_id="base_link";a.orientation.w=1.;a.orientation_covariance=[-1.,0.,0.,0.,0.,0.,0.,0.,.01]
        send(ahrs,a);until(node,lambda:count("ahrs","adapter_rejected")==1)
        a.orientation_covariance=[0.,0.,0.,0.,0.,0.,0.,0.,.01]
        send(ahrs,a);until(node,lambda:count("ahrs","accepted")==1)
        assert not out
        g=Imu();g.header.frame_id="base_link";g.angular_velocity.z=.1
        g.angular_velocity_covariance=[0.,0.,0.,0.,0.,0.,0.,0.,.01]
        # Renew flow after heading and AHRS observations, then add yaw rate.
        send(flow,f);until(node,lambda:count("flow","accepted")==2)
        send(gyro,g);until(node,lambda:count("gyro","accepted")==1 and bool(out))
        x=out[-1].twist.twist
        assert abs(x.linear.x-.4)<.05 and abs(x.linear.y-.2)<.05 and abs(x.angular.z-.1)<.05
        print("PARTIAL_MOTION_HEADING_PASS")
    finally:
        child.terminate()
        try:child.wait(timeout=8)
        except subprocess.TimeoutExpired:child.kill();child.wait()
        node.destroy_node();rclpy.shutdown()
if __name__=="__main__":main()
