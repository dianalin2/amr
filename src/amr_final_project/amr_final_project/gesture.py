import os
import cv2
import mediapipe as mp
from mediapipe.tasks import python
from mediapipe.tasks.python import vision
import rclpy
import numpy as np
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String


GESTURES = ("FIST", "ONE", "TWO", "THREE", "FOUR")
DEFAULT_WAYPOINTS = [
	0.0, 0.0,
	1.0, 0.0,
	1.0, 1.0,
	0.0, 1.0,
	-1.0, 0.0,
]

class GestureWaypointNode(Node):
	def __init__(self):
		super().__init__("gesture_waypoint_node")
		self.declare_parameter("image_topic", "/oak/rgb/image_raw")
		self.declare_parameter("goal_topic", "/goal_pose")
		self.declare_parameter("frame_id", "map")
		self.declare_parameter("stable_frames", 10)
		self.declare_parameter("waypoints", DEFAULT_WAYPOINTS)
		self.declare_parameter("model_path", "")

		self.frame_id = self.get_parameter("frame_id").value
		self.stable_frames = max(1, int(self.get_parameter("stable_frames").value))
		self.waypoints = list(self.get_parameter("waypoints").value)
		if len(self.waypoints) != len(GESTURES) * 2:
			raise ValueError("waypoints must contain five x, y pairs")
		
		# mediapipe hand landmarker setup
		model_path = self.get_parameter("model_path").value
		if not os.path.isfile(model_path):
			raise FileNotFoundError(
				f"MediaPipe model not found at {model_path}. Download hand_landmarker.task first."
			)
		base_options = python.BaseOptions(model_asset_path=model_path)
		options = vision.HandLandmarkerOptions(
			base_options=base_options,
			running_mode=vision.RunningMode.IMAGE,
			num_hands=1,
			min_hand_detection_confidence=0.65,
			min_hand_presence_confidence=0.6
		)
		self.landmarker = vision.HandLandmarker.create_from_options(options)
		self.last_timestamp_ms = -1
	
		self.goal_pub = self.create_publisher(
			PoseStamped, self.get_parameter("goal_topic").value, 10
		)
		self.gesture_pub = self.create_publisher(String, "~/gesture", 10)
		self.subscription = self.create_subscription(
			Image, self.get_parameter("image_topic").value, self.image_callback, 10
		)
		self.candidate = None
		self.candidate_count = 0
		self.last_published = None
		self.get_logger().info("Gesture waypoint node ready; gestures: " + ", ".join(GESTURES))

	def classify(self, hand_landmarks):
		points = hand_landmarks
		finger_pairs = ((8, 6), (12, 10), (16, 14), (20, 18))
		raised = sum(points[tip].y < points[pip].y for tip, pip in finger_pairs)
		return GESTURES[raised]

	def image_callback(self, msg):
		try:
			frame = np.frombuffer(msg.data, dtype=np.uint8).reshape(
                msg.height, msg.width, -1
            )
			if msg.encoding == "rgb8":
				rgb_image = frame
			elif msg.encoding == "bgr8":
				rgb_image = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
			else:
				self.get_logger().warning(f"Unsupported encoding: {msg.encoding}")
				return
		except Exception as exc:
			self.get_logger().warning(f"Could not convert camera image: {exc}")
			return
		mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb_image)
		result = self.landmarker.detect(mp_image)

		if not result.hand_landmarks:
			self.candidate = None
			self.candidate_count = 0
			self.last_published = None
			return

		gesture = self.classify(result.hand_landmarks[0])
		if gesture == self.candidate:
			self.candidate_count += 1
		else:
			self.candidate = gesture
			self.candidate_count = 1

		if self.candidate_count >= self.stable_frames and gesture != self.last_published:
			self.publish_waypoint(gesture)
			self.last_published = gesture

	def publish_waypoint(self, gesture):
		index = GESTURES.index(gesture)
		x, y = self.waypoints[index * 2:index * 2 + 2]
		goal = PoseStamped()
		goal.header.frame_id = self.frame_id
		goal.header.stamp = self.get_clock().now().to_msg()
		goal.pose.position.x = float(x)
		goal.pose.position.y = float(y)
		goal.pose.orientation.w = 1.0
		self.goal_pub.publish(goal)

		label = String()
		label.data = gesture
		self.gesture_pub.publish(label)
		self.get_logger().info(f"{gesture}: sent waypoint ({x}, {y})")

	def destroy_node(self):
		self.landmarker.close()
		super().destroy_node()


def main(args=None):
	rclpy.init(args=args)
	node = GestureWaypointNode()
	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		pass
	finally:
		node.destroy_node()
		rclpy.shutdown()


if __name__ == "__main__":
	main()
