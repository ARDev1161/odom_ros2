# External RF2O profile (M9.05b)
Pinned producer: ARDev1161/rf2o_laser_odometry 997c5ea54d1db0e815a84177fba25f05e8502319.
GPLv3 process stays separate. No RF2O library is linked into odom_ros2 or libodom.
Build against the same installed ROS 2 message definitions:
1. Install graph-enabled libodom, build odom_ros2 normally (RF2O OFF).
2. Source that installation and build the pinned RF2O checkout with
   RF2O_WITH_ODOM_ROS2=1 colcon build --cmake-args -DRF2O_WITH_ODOM_ROS2=ON.
3. Source RF2O installation. Reconfigure odom_ros2 in a separate build/install
   with -DODOM_ROS2_WITH_RF2O=ON -DODOM_ROS2_RF2O_PREFIX=<RF2O package prefix>.
   Selected graph backend required. CMake checks executable presence, not
   authenticity of an arbitrary local installation; pin checkout and rebuild
   both against identical interfaces yourself, as CI does.
4. Source both and launch:
   ros2 launch odom_ros2 rf2o.launch.py odom_params:=/path/odom.yaml rf2o_params:=/path/rf2o.yaml
   Explicit lifecycle configure then activate /odom.
Configure source adapter relative_pose, model relative_pose_se2, matching
source_id/topic/sensor_frame/reference_frame/evidence_stream, complete physical
lineage, calibrated geometry and covariance; no covariance_override.
TF exclusively owned by selected estimator or external owner; producer does
not publish TF. Use exact static mounting TF; no ground truth input.
RF2O-only relative observations do not guarantee full local validity: other
independent motion constraints can be necessary. No real calibration supplied;
test fixtures are not deployment parameters. Producer epoch must be updated
and wrapper source reset on producer restart. Sequences remain monotonic under the same producer epoch, even across generation and timeline resets.

Native graph requires libodom with exact future interval start-key support (core fix 991e3fbadbd857eef76be53b9b1ef59a40b19656 or an accepted descendant). Missing past start keys still reject; future disjoint pairs are connected by motion factors, not artificial scan overlap.
 The M10 compatibility CI uses core 25f647ce3e8affaebfaca376d335a5a5a85eb409, an exact descendant retaining the graph interval fix.
