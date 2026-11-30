"""Synthetic named JointState -> core encoder, with calibrated raw covariance."""
import subprocess
from pathlib import Path
from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.node import Node
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
from sensor_msgs.msg import JointState
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from std_srvs.srv import Trigger
from smoke import until, call

def main():
    rclpy.init()
    node=Node("encoder_fixture")
    child=subprocess.Popen([str(Path(get_package_prefix("odom_ros2"))/"lib"/"odom_ros2"/"odom_node"),"--ros-args",
        "-p","sources:=[enc]","-p","source.enc.adapter:=joint_velocity","-p","source.enc.model:=wheel_twist",
        "-p","source.enc.topic:=/joints","-p","source.enc.encoder.joints:=[left,right]",
        "-p","source.enc.encoder.radius_m:=[0.1,0.1]","-p","source.enc.encoder.track_m:=0.5",
        "-p","source.enc.encoder.max_wheel_rad_s:=30.0","-p","source.enc.encoder.covariance:=[0.01,0.0,0.0,0.01]"])
    try:
        life=node.create_client(ChangeState,"/odom/change_state")
        reset=node.create_client(Trigger,"/odom/sources/enc/reset")
        diags={};out=[]
        def diag(msg):
            for d in msg.status:diags[d.name]={kv.key:kv.value for kv in d.values}
        node.create_subscription(DiagnosticArray,"/diagnostics",diag,10)
        node.create_subscription(Odometry,"/odom",out.append,10)
        pub=node.create_publisher(JointState,"/joints",10)
        for transition in (Transition.TRANSITION_CONFIGURE,Transition.TRANSITION_ACTIVATE):
            req=ChangeState.Request();req.transition.id=transition
            assert call(node,life,req).success
        until(node,lambda:pub.get_subscription_count()>0)
        def count(key):return int(diags.get("odom_ros2/source/enc",{}).get(key,0))
        z=JointState();z.name=["right","unused","left"];z.velocity=[4.,0.,2.]
        def send():
            z.header.stamp=node.get_clock().now().to_msg();pub.publish(z)
        send();until(node,lambda:count("accepted")==1 and count("evidence_accepted")==2)
        assert not out # vx/wz alone, no invented vy
        z.name=["right","right","left"];send()
        until(node,lambda:count("adapter_rejected")==1)
        z.name=["right","unused","left"];z.velocity=[100.,0.,2.];send()
        until(node,lambda:count("evidence_accepted")==4)
        assert count("accepted")==1
        old=count("generation")
        assert call(node,reset,Trigger.Request()).success
        until(node,lambda:count("generation")!=old)
        before=count("accepted")
        z.velocity=[4.,0.,2.];send()
        until(node,lambda:count("accepted")==before+1)
        assert not out
        print("ENCODER_SMOKE_PASS")
    finally:
        child.terminate()
        try:child.wait(timeout=8)
        except subprocess.TimeoutExpired:child.kill();child.wait()
        node.destroy_node();rclpy.shutdown()
if __name__=="__main__":main()
