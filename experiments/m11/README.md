# M11 benchmark staging
This directory is portable to the proposed public ARDev1161/odom_benchmark repository. Do not merge the experiment branch into odom_ros2 dev. Owner approved benchmark development, but repository creation is not available to the connector.

- manifest.json: four robots, four worlds, prospective physical source mappings; no spawn or sensor producer availability certified. Planned producers are excluded from masks until implemented.
- matrix.py: deterministic recording/evaluation IDs, all/leave-one-out/single/cumulative/empty masks or exhaustive physical-source powerset; removing a shared physical parent removes its derived sources. Source/backend compatibility checks still needed at execution.
- evaluator.py: first evaluator for fixed-frame pose error and ground-truth-grid validity/missing coverage, SE(2)/SE(3), bounded truth interpolation. No ground truth fed into estimator. RPE, timing, NIS/NEES, trust and paired statistics still to implement.
- probe.sdf, headless_probe.sh, probe.py: actual Gazebo/ROS sensor feasibility; not yet passed. First run failed apt HTTP mirror connection before Gazebo. Retry HTTPS with strict apt errors.
- tests: python3 -m unittest discover -s experiments/m11 -p 'test_*.py' -v
- plan: python3 experiments/m11/matrix.py --seeds 5 --mode exhaustive --output plan.json

This is a staging implementation, not full M11 simulation acceptance. Model assets, world definitions, recorder and actual estimator integration still required. No scheduled task or deployment.
