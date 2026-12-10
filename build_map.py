# import ros2bag as rbg
import rosbag2_py
import sys
from irobot_create_msgs.msg import IrIntensityVector
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import matplotlib.pyplot as plt
import math

bag_fname = sys.argv[1]
reader = rosbag2_py.SequentialReader()
storage_opts = rosbag2_py.StorageOptions(uri=bag_fname)
conv_opts = rosbag2_py.ConverterOptions("", "")
reader.open(storage_opts, conv_opts)

topic_types = reader.get_all_topics_and_types()
type_map = {topic.name: get_message(topic.type) for topic in topic_types}

all_msgs = {}

while reader.has_next():
    topic, data, time = reader.read_next()
    msg_type = type_map[topic]
    msg = deserialize_message(data, msg_type)
    all_msgs.setdefault(msg_type, []).append((time, msg))

robot_xs = [msg.pose.pose.position.x for _time, msg in all_msgs[Odometry]]
robot_ys = [msg.pose.pose.position.y for _time, msg in all_msgs[Odometry]]

env_xs, env_ys = [], []
INTENSITY_THRESHOLD = 10
IR_SENSOR_POSES = {
    "ir_intensity_side_left":         (0.0399,  0.1488,  1.309),
    "ir_intensity_left":              (0.0990,  0.1180,  0.873),
    "ir_intensity_front_left":        (0.1396,  0.0651,  0.436),
    "ir_intensity_front_center_left": (0.1540,  0.0000,  0.000),
    "ir_intensity_front_center_right":(0.1396, -0.0651, -0.436),
    "ir_intensity_front_right":       (0.0990, -0.1180, -0.873),
    "ir_intensity_right":             (0.0399, -0.1488, -1.309),
}
def intensity_to_distance(val):
    # Inverse square-root approximation, max range 20
    return min(20, 1.5 / math.sqrt(val))

env_xs, env_ys = [], []
for t_od, msg_od in all_msgs[Odometry]:
    _t_ir, msg_ir = min(all_msgs[IrIntensityVector], key=lambda tpl: abs(t_od - tpl[0]))
    rbx, rby = msg_od.pose.pose.position.x, msg_od.pose.pose.position.y
    quat = msg_od.pose.pose.orientation
    rbth = math.atan2(2 * (quat.x * quat.y + quat.w * quat.z), quat.w**2 + quat.x**2 - quat.y**2 - quat.z**2)

    # todo: extract distance and angle from msg_ir, vector add with rbx and rby by rbth, plot them all
    for reading in msg_ir.readings:
        if reading.value < INTENSITY_THRESHOLD:
            continue
            
        frame = reading.header.frame_id.lstrip('/')
        if frame not in IR_SENSOR_POSES:
            continue
            
        sx, sy, syaw = IR_SENSOR_POSES[frame]
        dist = intensity_to_distance(reading.value)
        
        # Obstacle position in robot's local base_link frame
        local_x = sx + dist * math.cos(syaw)
        local_y = sy + dist * math.sin(syaw)
        
        # Rotate and translate into global odom frame
        global_x = rbx + (local_x * math.cos(rbth) - local_y * math.sin(rbth))
        global_y = rby + (local_x * math.sin(rbth) + local_y * math.cos(rbth))
        
        env_xs.append(global_x)
        env_ys.append(global_y)

plt.figure(figsize=(8, 8))
plt.scatter(robot_xs, robot_ys, label="Robot Path", s=10, c="blue")
plt.scatter(env_xs, env_ys, label="Detected Obstacles", s=10, c="red")
plt.axis("equal")
plt.xlabel("X (m)")
plt.ylabel("Y (m)")
plt.legend()
plt.show()
