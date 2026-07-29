import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

from sensor_msgs.msg import Joy
from std_msgs.msg import String 
from irobot_create_msgs.msg import IrIntensityVector
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry 
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
import tf2_ros

import random
import math

IDLE = 0
TELEOP = 1
TRAVEL_WAYPOINT = 2 
SET_WAYPOINT = 3

STATE_NAMES = {IDLE: 'IDLE', TELEOP: 'TELEOP', TRAVEL_WAYPOINT: 'TRAVEL_WAYPOINT', SET_WAYPOINT: 'SET_WAYPOINT'}
WAYPOINTS = {
    'ONE':   (1.0, 0.0, 0.0),
    'TWO':   (1.0, 1.0, 0.0),
    'THREE': (0.0, 1.0, 0.0),
    'FOUR':  (-1.0, 0.0, 0.0),
}

def yaw_to_quaternion(yaw: float):
    half_yaw = yaw * 0.5
    return 0.0, 0.0, math.sin(half_yaw), math.cos(half_yaw)

def quaternion_to_yaw(x, y, z, w):
    siny_cosp = 2 * (w * z + x * y)
    cosy_cosp = 1 - 2 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)

class TTBController(Node):

    def __init__(self):
        super().__init__('joy_op')
        # TODO: Update 'TTBXX/' topics with your team's robot number (e.g. TTB02 for robot 2)

        # setup publisher for Twist msg to /TTBXX/cmd_vel with buffer size = 10
        self.publisher_ = self.create_publisher(
            Twist,
            '/TTB09/cmd_vel',
            10
        )


        # setup subscriber to Imu msg from /TTBXX/imu with buffer size = 10
        qos_profile = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.BEST_EFFORT)

        self.nav2_subscriber_ = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.navigation_cmd_vel_callback,
            qos_profile
        )

        self.joy_subscriber = self.create_subscription(
            Joy,
            '/TTB09/joy',
            self.joystick_callback,
            qos_profile
        )
        self.ir_subscriber = self.create_subscription(
            IrIntensityVector,
            '/TTB09/ir_intensity',
            self.ir_callback,
            qos_profile
        )
        self.odom_subsriber = self.create_subscription(
            Odometry,
            '/TTB09/odom',
            self.odom_callback,
            qos_profile
        )
        #subscribe to gesture 
        self.gesture_subscriber = self.create_subscription(
            String,
            '/gesture_node/gesture',
            self.gesture_callback,
            10
        )

        self.target_frame = "map"
        self.source_frame = "base_link"

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self.ir_intensities = {}
        self.odom = None 
        self.joy = None
        self.pending_gesture = None 
        self.goal = None 
        self.prev_l1 = False    
        self.prev_r1 = False 

        self.reset()

        self.behavior = IDLE 
        self.navigation_cmd_vel = None
        # setup controller to run at 10hz (period=.1s) and call method controller_callback
        self.timer_period = 0.1
        self.timer   = self.create_timer(self.timer_period, self.behavior_callback)
        self.get_logger().info(f'Controller ready {self.behavior}')
        self.joy = None

        self._nav2_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        # when count >=30, stop moving vehicle
        # self.count = 0
        # self.direction = 0
        # self.prev_behavior = TRAVEL_WAYPOINT
        # self.behavior = TRAVEL_WAYPOINT
        # self.cruise_speed = 0.0

    def reset(self):
        self.output = 0
        self.turn_count = 0
        self.previous_error = 0
        self.integral = 0

    def joystick_callback(self, joy: Joy):
        self.joy = joy
        if len(joy.buttons) <= 5:
            return 
        l1 = bool(joy.buttons[4])
        r1 = bool(joy.buttons[5])

        if r1 and not self.prev_r1:
            self.set_behavior(TELEOP)
        elif l1 and not self.prev_l1:
            if self.behavior != IDLE:
                self.set_behavior(IDLE)
        self.prev_l1,self.prev_r1 = l1,r1

    def set_behavior(self,new):
        if new == self.behavior:
            return 
        self.get_logger().info(f'{STATE_NAMES[self.behavior]} --> {STATE_NAMES[new]}')
        self.stop()
        self.reset()
        self.behavior = new 
        
    def behavior_callback(self):
        # self.get_logger().info(f'{self.behavior}')
        # if self.behavior == TELEOP:
        #     self.controller_op()
        # elif self.behavior == TRAVEL_WAYPOINT:
        #     self.travel_waypoint()
        # else:
        #     self.get_logger().info('Invalid behavior selected!')
        # Take the gesture event every tick so stale gestures never pile up
        gesture, self.pending_gesture = self.pending_gesture, None

        if self.behavior == IDLE:
            if gesture == 'FIST':
                self.set_behavior(SET_WAYPOINT)
                self.get_logger().info('Set waypoint mode activated')
            elif gesture in WAYPOINTS:
                self.goal = WAYPOINTS[gesture]
                self.get_logger().info(f'{gesture} -> waypoint {self.goal}')
                x, y, yaw = self.goal
                self.send_goal(x, y, yaw)
                self.set_behavior(TRAVEL_WAYPOINT)
        elif self.behavior == TELEOP:
            # gestures are ignored while the operator is driving
            self.controller_op()
        elif self.behavior == TRAVEL_WAYPOINT:
            if gesture == 'FIST':            # cancel
                self.set_behavior(IDLE)
            else:
                self.travel_waypoint()
        elif self.behavior == SET_WAYPOINT:
            if gesture is not None and gesture != 'FIST':
                pose = self.get_current_pose(0.5)
                if pose is None:
                    return
                WAYPOINTS[gesture] = pose
                self.get_logger().info(f'Waypoint {gesture} set to {WAYPOINTS[gesture]}')
                self.set_behavior(IDLE)

    def get_current_pose(self, timeout_sec):
        try:
            trans = self._tf_buffer.lookup_transform(
                self.target_frame,
                self.source_frame,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=timeout_sec)
            )
        except Exception as ex:
            self.get_logger().warn(
                f"Could not trasnform {self.source_frame} to {self.target_frame}: {ex}"
            )
            return None

        t = trans.transform.translation
        r = trans.transform.rotation

        yaw = quaternion_to_yaw(r.x, r.y, r.z, r.w)
        return t.x, t.y, yaw

    def send_goal(self, x, y, yaw):
        if not self._nav2_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("NavigateToPose action server not available")
            return False

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(x)
        goal_msg.pose.pose.position.y = float(y)
        goal_msg.pose.pose.position.z = 0.0

        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        goal_msg.pose.pose.orientation.x = qx
        goal_msg.pose.pose.orientation.y = qy
        goal_msg.pose.pose.orientation.z = qz
        goal_msg.pose.pose.orientation.w = qw

        self.get_logger().info(f"Sending goal ({x:.2f}, {y:.2f}, yaw={yaw:.2f})")

        send_future = self._nav2_client.send_goal_async(
            goal_msg,
            feedback_callback=self._nav2_feedback_callback
        )

        send_future.add_done_callback(self._nav2_goal_response_callback)

        return True

    def _nav2_feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        self.get_logger().debug(f"Distance Remaining: {feedback.distance_remaining:.2f} m")

    def _nav2_goal_response_callback(self, future):
        result = future.result()
        if result.status == 2:
            self.get_logger().info(f"Excecuting navigation")
        else:
            self.get_logger().info(f"Navigation finished with status: {result.status}")
            self.set_behavior(IDLE)

    def travel_waypoint(self):
        # self.get_logger().info(f'Autonomously commanding: {self.navigation_cmd_vel}')

        if self.navigation_cmd_vel is None:
            return

        self.publisher_.publish(self.navigation_cmd_vel)

    def controller_op(self):
        # create msg which makes TTB speed 0.1 m/s and angular velocity 0.4rad/s
        # if count >=30 (~3 seconds), stop moving
        
        if not self.joy:
            return

        max_speed = 2  # m/s
        max_turn_rate = 2  # rad/s

        msg = Twist()
        msg.linear.x  = self.joy.axes[1] * max_speed
        msg.angular.z = self.joy.axes[0] * max_turn_rate

        self.publisher_.publish(msg)
        # self.get_logger().info(f'Sent msg: {msg}')

    def gesture_callback(self,msg:String):
        self.pending_gesture = msg.data.strip().upper() 
        self.get_logger().info(f"New pending gesture: {self.pending_gesture}")
    def ir_callback(self, msg: IrIntensityVector):
        for reading in msg.readings:
            self.ir_intensities[reading.header.frame_id] = reading.value

    def odom_callback(self, msg:Odometry):
        self.odom = msg 

    def navigation_cmd_vel_callback(self, msg: Twist):
        self.navigation_cmd_vel = msg

    def stop(self):
        msg = Twist()
        self.publisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)

    ttb_controller = TTBController()

    rclpy.spin(ttb_controller)

    ttb_controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()