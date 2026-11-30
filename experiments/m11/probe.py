import json, math, pathlib, time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, Imu, LaserScan

rclpy.init()
node = rclpy.create_node("m11_probe")
stamps = {k: [] for k in ("clock", "scan", "image", "imu")}
checks = {}
def ns(s): return s.sec * 10**9 + s.nanosec
def stamp(k, s): stamps[k].append(ns(s))
def scan(m):
    stamp("scan", m.header.stamp)
    finite = [x for x in m.ranges if math.isfinite(x)]
    checks["scan"] = len(m.ranges) == 180 and any(2 < x < 4 for x in finite)
def image(m):
    stamp("image", m.header.stamp)
    checks["image"] = m.width == 160 and m.height == 120 and len(m.data) >= 160*120*3 and max(m.data) > min(m.data)
def imu(m):
    stamp("imu", m.header.stamp)
    checks["imu"] = all(math.isfinite(x) for x in (m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z,m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z))
subs = [
    node.create_subscription(Clock, "/clock", lambda m: stamp("clock",m.clock), qos_profile_sensor_data),
    node.create_subscription(LaserScan, "/probe/scan", scan, qos_profile_sensor_data),
    node.create_subscription(Image, "/probe/image", image, qos_profile_sensor_data),
    node.create_subscription(Imu, "/probe/imu", imu, qos_profile_sensor_data),
]
start = time.monotonic()
def valid():
    return all(len(v)>=5 and max(v)>min(v) for v in stamps.values()) and all(checks.get(k,False) for k in ("scan","image","imu"))
try:
    while time.monotonic()-start < 120 and not valid():
        rclpy.spin_once(node, timeout_sec=0.1)
    result = {"pass":valid(),"wall_s":time.monotonic()-start,"counts":{k:len(v) for k,v in stamps.items()},"stamp_span_s":{k:(max(v)-min(v))/1e9 if v else 0 for k,v in stamps.items()},"checks":checks}
    pathlib.Path("probe-output/result.json").write_text(json.dumps(result,indent=2))
    print(json.dumps(result), flush=True)
    if not valid(): raise RuntimeError("Real advancing sensor streams were not observed")
    print("GAZEBO_HEADLESS_ROS_SENSOR_PASS", flush=True)
finally:
    node.destroy_node()
    rclpy.shutdown()
