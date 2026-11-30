"""Real graph interval adapter and fail-closed EKF configuration."""
import sys
import subprocess
from pathlib import Path
from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.node import Node
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from odom_ros2.msg import RelativeObservation, EstimateStatus
from smoke import until, call

def main():
    reject="--reject-only" in sys.argv
    rclpy.init(args=[])
    node=Node("relative_fixture")
    child=subprocess.Popen([str(Path(get_package_prefix("odom_ros2"))/"lib"/"odom_ros2"/"odom_node"),"--ros-args",
        "-p","backend:="+("mherb.ekf" if reject else "gtsam.fixed_lag"),
        "-p","temporal.policy:=fixed_lag","-p","sources:=[scan]",
        "-p","source.scan.adapter:=relative_pose","-p","source.scan.model:=relative_pose_se2",
        "-p","source.scan.topic:=/delta","-p","source.scan.evidence_stream:=fixture",
        "-p","source.scan.provenance.complete:=true","-p","source.scan.provenance.physical_sources:=[fixture_lidar]"])
    try:
        life=node.create_client(ChangeState,"/odom/change_state")
        states=[];diags={};out=[]
        def diag(msg):
            for d in msg.status:diags[d.name]={kv.key:kv.value for kv in d.values}
        node.create_subscription(DiagnosticArray,"/diagnostics",diag,10)
        node.create_subscription(EstimateStatus,"/odom/estimate_status",states.append,10)
        node.create_subscription(Odometry,"/odom",out.append,10)
        pub=node.create_publisher(RelativeObservation,"/delta",10)
        req=ChangeState.Request();req.transition.id=Transition.TRANSITION_CONFIGURE
        configured=call(node,life,req).success
        if reject:
            assert not configured
            print("RELATIVE_EKF_REJECT_PASS");return
        assert configured
        req.transition.id=Transition.TRANSITION_ACTIVATE
        assert call(node,life,req).success
        until(node,lambda:pub.get_subscription_count()>0 and bool(states))
        z=RelativeObservation()
        state=states[-1];z.timeline_epoch=state.timeline_epoch
        z.source_generation=state.source_generations[state.source_ids.index("scan")]
        z.sensor_frame="base_link";z.reference_frame="odom";z.evidence_stream="fixture"
        z.evidence_epoch=1;z.evidence_sequence=1
        end=node.get_clock().now().nanoseconds;start=end-100000000
        def set_stamp(t,v):t.sec=v//1000000000;t.nanosec=v%1000000000
        set_stamp(z.start_stamp,start);set_stamp(z.end_stamp,end)
        z.delta=[.06,.002,.04];z.covariance=[.00001,0.,0.,0.,.00001,0.,0.,0.,.00001]
        def count(key):return int(diags.get("odom_ros2/source/scan",{}).get(key,0))
        pub.publish(z);until(node,lambda:count("accepted")==1)
        until(node,lambda:states[-1].estimate_stamp.sec*1000000000+states[-1].estimate_stamp.nanosec==end)
        assert not states[-1].local_valid and states[-1].physical_rank==0 and not out
        pub.publish(z);until(node,lambda:count("rejected")==1)
        z.evidence_sequence=2;z.source_generation+=1;pub.publish(z)
        until(node,lambda:count("adapter_rejected")>0)
        assert count("accepted")==1
        print("RELATIVE_GRAPH_PASS")
    finally:
        child.terminate()
        try:child.wait(timeout=8)
        except subprocess.TimeoutExpired:child.kill();child.wait()
        node.destroy_node();rclpy.shutdown()
if __name__=="__main__":main()
