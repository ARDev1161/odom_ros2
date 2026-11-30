# Initial planar adapter — development draft

Build against installed libodom with imported targets odom::odom, odom::mherb, optionally odom::mherb_ukf. Set libodom_ROOT or libodom_DIR when the package is not on the CMake prefix path. Build with colcon, source install/setup.bash, launch odom_ros2 odom.launch.py. Explicitly configure and activate /odom using ROS lifecycle services. No automatic robot startup or OS deployment.

## Input mapping

| Adapter | ROS type | Model | Covariance indices |
|---|---|---|---|
| odometry_twist | nav_msgs/Odometry | wheel_twist | 0,5 |
| twist / odometry_twist | TwistWithCovarianceStamped / Odometry | wheel_planar_twist, metric_twist_se2, camera_twist_se2, vio_twist_se2, lidar_twist_se2 | 0,1,5 |
| imu_gyro | sensor_msgs/Imu | gyro_z / gyro_xyz | 2 / 0,1,2 |
| pose_position | PoseWithCovarianceStamped | absolute_position_xy | 0,1 |

One configured source per unique topic in this draft. The twist frame for Odometry is child_frame_id, other messages use header.frame_id. Position input reference frame must match configured odom; sensor origin is declared separately. Covariance submatrix preserves cross terms. Reject invalid/unavailable covariance unless explicit calibrated override in model residual order. No fabricated lateral velocity; wheel_twist does not measure vy. Physical observability determines local validity. Standard messages do not establish upstream independence; do not fuse correlated sources as independent. Explicit evidence interfaces still pending.

## Parameters

backend: mherb.ekf or installed mherb.ukf; frames.base, frames.odom; publish.local_tf (default false), publish.timeout_s, publish.unobserved_variance; sources: string array; source.<id>.adapter, model, topic, sensor_frame, reference_frame, enabled, noise_scale, freshness_ns, depth, reliable, covariance_override. No runtime parameter changes while configured; cleanup before changing parameters. A single serialized executor owns Fusion. TF2 resolves exact acquisition stamp; no latest fallback; missing transform rejects. Backward clock jump stops admission until deactivate and explicit ~/reset_timeline or cleanup. Reset drops local origin; preserve-local-pose option pending.

## Outputs

odom (nav_msgs/Odometry) in odom/base, only fresh valid estimates, original acquisition stamp; optional odom-to-base TF, one owner only. Unobserved z/roll/pitch receive explicit large variance. diagnostics (DiagnosticArray) continues when estimate invalid, with source counters and estimator status. No timer extrapolation: wait for new physical measurement. No typed status, global alignment, interval inputs, runtime switching, quality envelopes or RF2O yet.

## Verification

PR #1 initial native x86/AArch64 ROS 2 Jazzy builds and graph smoke pending. No physical robot tests or actual bag replay yet. Refer to canonical execution plan for current status.
