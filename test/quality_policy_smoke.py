"""ROS policy parameters exercise core adaptive noise and independent cross validation."""
import subprocess
from pathlib import Path
from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.node import Node
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
from nav_msgs.msg import Odometry
from diagnostic_msgs.msg import DiagnosticArray
from odom_ros2.msg import QualityEvidence, EstimateStatus
from smoke import until, call

def main():
    rclpy.init()
    node=Node("quality_policy_fixture")
    args=[str(Path(get_package_prefix("odom_ros2"))/"lib"/"odom_ros2"/"odom_node"),"--ros-args",
        "-p","sources:=[suspect,peer_a,peer_b]"]
    for s in ("suspect","peer_a","peer_b"):
        for key,val in {"adapter":"odometry_twist","model":"wheel_planar_twist","topic":"/"+s,
                        "provenance.complete":"true","provenance.physical_sources":"["+s+"]"}.items():
            args+=["-p","source."+s+"."+key+":="+val]
    args+=["-p","source.suspect.quality.metrics:=[wheel.slip_fraction]",
        "-p","source.suspect.quality.wheel.slip_fraction.producer:=fixture",
        "-p","source.suspect.quality.wheel.slip_fraction.max_age_ns:=10000000000",
        "-p","source.suspect.adaptive_noise.enabled:=true",
        "-p","source.suspect.adaptive_noise.intrinsic.metric:=wheel.slip_fraction",
        "-p","source.suspect.adaptive_noise.intrinsic.thresholds:=[0.1,0.5]",
        "-p","source.suspect.adaptive_noise.intrinsic.not_accounted_in_covariance:=true",
        "-p","source.suspect.adaptive_noise.bad_after:=1",
        "-p","source.suspect.cross_validation.enabled:=true",
        "-p","source.suspect.cross_validation.peers:=[peer_a,peer_b]",
        "-p","source.suspect.cross_validation.components:=[velocity_x]",
        "-p","source.suspect.cross_validation.nis_thresholds:=[3.0,9.0]",
        "-p","source.suspect.cross_validation.bad_after:=1"]
    child=subprocess.Popen(args)
    try:
        life=node.create_client(ChangeState,"/odom/change_state")
        diags={};states=[]
        def diag(msg):
            for d in msg.status:diags[d.name]={kv.key:kv.value for kv in d.values}
        node.create_subscription(DiagnosticArray,"/diagnostics",diag,10)
        node.create_subscription(EstimateStatus,"/odom/estimate_status",states.append,10)
        pubs={s:node.create_publisher(Odometry,"/"+s,10) for s in ("suspect","peer_a","peer_b")}
        quality=node.create_publisher(QualityEvidence,"/odom/quality",10)
        for transition in (Transition.TRANSITION_CONFIGURE,Transition.TRANSITION_ACTIVATE):
            req=ChangeState.Request();req.transition.id=transition
            assert call(node,life,req).success
        until(node,lambda:all(p.get_subscription_count()>0 for p in pubs.values()) and quality.get_subscription_count()>0 and bool(states))
        def get(s,k,default="0"):return diags.get("odom_ros2/source/"+s,{}).get(k,default)
        def count(s,k):return int(get(s,k))
        q=QualityEvidence();q.source_id="suspect";q.generation=states[-1].source_generations[states[-1].source_ids.index("suspect")]
        q.timeline_epoch=states[-1].timeline_epoch;q.stamp=node.get_clock().now().to_msg()
        q.producer="fixture";q.metric="wheel.slip_fraction";q.unit="1";q.schema_version=1;q.scalar_value=.8
        quality.publish(q);until(node,lambda:count("suspect","evidence_accepted")==1)
        assert abs(float(get("suspect","evidence.wheel.slip_fraction.value"))-.8)<1e-6
        for step in range(1,5):
            t=node.get_clock().now().to_msg()
            for s in ("peer_a","peer_b","suspect"):
                z=Odometry();z.header.frame_id="odom";z.header.stamp=t;z.child_frame_id="base_link"
                z.twist.twist.linear.x=1.4 if s=="suspect" else .4
                c=[0.]*36
                for i in (0,1,5):c[i*7]=.01
                z.twist.covariance=c;pubs[s].publish(z)
                until(node,lambda:count(s,"accepted")==step)
            # One distinct intrinsic metric must not be counted on every observation.
            assert abs(float(get("suspect","adaptive_noise"))-2.)<1e-6
        assert float(get("suspect","trust"))<1.
        assert get("suspect","cross_peers")=="peer_a,peer_b"
        print("QUALITY_POLICY_PASS")
    finally:
        child.terminate()
        try:child.wait(timeout=8)
        except subprocess.TimeoutExpired:child.kill();child.wait()
        node.destroy_node();rclpy.shutdown()
if __name__=="__main__":main()
