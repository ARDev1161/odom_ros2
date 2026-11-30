"""Global distributions are separate from local state; explicit particle promotion only."""
import subprocess
from pathlib import Path
import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped
from diagnostic_msgs.msg import DiagnosticArray
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
from odom_ros2.msg import EstimateStatus,GlobalHypothesis,GlobalPosterior
from odom_ros2.srv import PromoteGlobalPosterior
from smoke import until,call

def main():
    rclpy.init()
    node=Node("posterior_fixture")
    config={"sources":"[wheel]","source.wheel.adapter":"odometry_twist","source.wheel.model":"wheel_planar_twist",
        "source.wheel.topic":"/wheel","global.enabled":"true","global.stream":"absolute",
        "global.posterior.enabled":"true","global.posterior.stream":"particles","global.posterior.max_hypotheses":"8",
        "global.posterior.promotion_enabled":"true","global.posterior.max_age_ns":"3000000000","publish.timeout_s":"3.0",
        "global.posterior.selection.minimum_mass":"0.9","global.posterior.selection.position_radius_m":"0.2",
        "global.posterior.selection.yaw_radius_rad":"0.2","global.posterior.selection.max_position_std_m":"0.2",
        "global.posterior.selection.max_yaw_std_rad":"0.2","global.posterior.selection.minimum_distinct_particles":"2",
        "global.posterior.selection.covariance_floor":"[0.001,0.0,0.0,0.0,0.001,0.0,0.0,0.0,0.001]",
        "global.posterior.selection.max_correction_translation_m":"1.0","global.posterior.selection.max_correction_yaw_rad":"0.5"}
    args=[str(Path(get_package_prefix("odom_ros2"))/"lib/odom_ros2/odom_node"),"--ros-args"]
    for k,v in config.items():args+=["-p",k+":="+v]
    child=subprocess.Popen(args)
    try:
        states=[];post=[];local=[];global_pose=[];diag={}
        node.create_subscription(EstimateStatus,"/odom/estimate_status",states.append,10)
        node.create_subscription(GlobalPosterior,"/odom/global_posterior",post.append,10)
        node.create_subscription(Odometry,"/odom",local.append,10)
        node.create_subscription(PoseWithCovarianceStamped,"/global_pose",global_pose.append,10)
        def diagnostics(m):
            for s in m.status:diag[s.name]={x.key:x.value for x in s.values}
        node.create_subscription(DiagnosticArray,"/diagnostics",diagnostics,10)
        inp=node.create_publisher(GlobalPosterior,"/odom/posterior_input",10)
        wheel=node.create_publisher(Odometry,"/wheel",10)
        life=node.create_client(ChangeState,"/odom/change_state")
        promote=node.create_client(PromoteGlobalPosterior,"/odom/promote_global_posterior")
        for t in (Transition.TRANSITION_CONFIGURE,Transition.TRANSITION_ACTIVATE):
            q=ChangeState.Request();q.transition.id=t;assert call(node,life,q).success
        until(node,lambda:wheel.get_subscription_count()>0 and inp.get_subscription_count()>0 and states)
        m=Odometry();m.header.stamp=node.get_clock().now().to_msg();m.header.frame_id="odom";m.child_frame_id="base_link"
        m.twist.twist.linear.x=.1;c=[0.]*36
        for i in (0,1,5):c[i*7]=.01
        m.twist.covariance=c;wheel.publish(m);until(node,lambda:local and states[-1].local_valid)
        p=GlobalPosterior();p.stamp=local[-1].header.stamp;p.timeline_epoch=states[-1].timeline_epoch
        p.map_frame="map";p.base_frame="base_link";p.evidence_stream="particles";p.evidence_epoch=1;p.evidence_sequence=1
        p.kind=GlobalPosterior.WEIGHTED_PARTICLES;p.observed_axes=[True]*3
        def h(x,y):
            z=GlobalHypothesis();z.weight=.5;z.map_pose=[x,y,0.];return z
        p.hypotheses=[h(3.,2.),h(13.,2.)];inp.publish(p);until(node,lambda:len(post)==1)
        assert not global_pose and not states[-1].global_valid
        q=PromoteGlobalPosterior.Request();q.timeline_epoch=p.timeline_epoch;q.evidence_epoch=1;q.evidence_sequence=1
        assert not call(node,promote,q).success
        p.evidence_sequence=2;p.hypotheses=[h(3.,2.),h(3.02,2.)]
        inp.publish(p);until(node,lambda:len(post)==2)
        assert not global_pose
        q.evidence_sequence=2;assert call(node,promote,q).success
        until(node,lambda:global_pose and states[-1].global_valid)
        assert abs(global_pose[-1].pose.pose.position.x-3.01)<.001 and len(local)==1
        assert not call(node,promote,q).success
        p.evidence_sequence=3;p.hypotheses[0].weight=.2;inp.publish(p)
        until(node,lambda:int(diag.get("odom_ros2/estimate",{}).get("posterior_rejected",0))>0)
        assert len(post)==2
        p.evidence_sequence=4;p.kind=GlobalPosterior.GAUSSIAN_MIXTURE
        p.hypotheses=[h(3.,2.),h(13.,2.)]
        for z in p.hypotheses:z.covariance=[.001,0.,0.,0.,.001,0.,0.,0.,.001]
        inp.publish(p);until(node,lambda:len(post)==3)
        q.evidence_sequence=4;assert not call(node,promote,q).success
        assert len(local)==1
        print("GLOBAL_POSTERIOR_PASS")
    finally:
        child.terminate()
        try:child.wait(timeout=8)
        except subprocess.TimeoutExpired:child.kill();child.wait()
        node.destroy_node();rclpy.shutdown()
if __name__=="__main__":main()
