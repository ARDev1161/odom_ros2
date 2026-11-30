"""Synthetic NavSatFix -> installed core processor -> Fusion acceptance."""
import subprocess
from pathlib import Path
from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.node import Node
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
from sensor_msgs.msg import NavSatFix, NavSatStatus
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from smoke import until, call

def main():
    rclpy.init()
    node=Node("gnss_fixture")
    child=subprocess.Popen([str(Path(get_package_prefix("odom_ros2"))/"lib"/"odom_ros2"/"odom_node"),"--ros-args",
        "-p","sources:=[gps]","-p","source.gps.adapter:=gnss_fix","-p","source.gps.model:=absolute_position_xy",
        "-p","source.gps.topic:=/fix","-p","source.gps.sensor_frame:=base_link",
        "-p","source.gps.gnss.reference_is_datum_enu:=true","-p","source.gps.gnss.datum:=[45.0,20.0,100.0]"])
    try:
        life=node.create_client(ChangeState,"/odom/change_state")
        diags={};out=[]
        def diag(msg):
            for d in msg.status:diags[d.name]={kv.key:kv.value for kv in d.values}
        node.create_subscription(DiagnosticArray,"/diagnostics",diag,10)
        node.create_subscription(Odometry,"/odom",out.append,10)
        pub=node.create_publisher(NavSatFix,"/fix",10)
        for transition in (Transition.TRANSITION_CONFIGURE,Transition.TRANSITION_ACTIVATE):
            req=ChangeState.Request();req.transition.id=transition
            assert call(node,life,req).success
        until(node,lambda:pub.get_subscription_count()>0)
        def count(key):return int(diags.get("odom_ros2/source/gps",{}).get(key,0))
        z=NavSatFix();z.header.frame_id="base_link"
        z.latitude=45.;z.longitude=20.;z.altitude=100.
        def send():
            z.header.stamp=node.get_clock().now().to_msg();pub.publish(z)
        z.status.status=NavSatStatus.STATUS_NO_FIX;send()
        until(node,lambda:count("evidence_accepted")==1)
        assert count("accepted")==0
        z.status.status=NavSatStatus.STATUS_FIX;send()
        until(node,lambda:count("evidence_accepted")==2)
        assert count("accepted")==0
        z.position_covariance_type=NavSatFix.COVARIANCE_TYPE_KNOWN
        z.position_covariance=[1.,.1,0.,.1,1.,0.,0.,0.,4.]
        send()
        until(node,lambda:count("accepted")==1 and count("evidence_accepted")==3)
        assert not out
        z.header.frame_id="wrong";send()
        until(node,lambda:count("adapter_rejected")>0)
        assert count("accepted")==1
        print("GNSS_SMOKE_PASS")
    finally:
        child.terminate()
        try:child.wait(timeout=8)
        except subprocess.TimeoutExpired:child.kill();child.wait()
        node.destroy_node();rclpy.shutdown()
if __name__=="__main__":main()
