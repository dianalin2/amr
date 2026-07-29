import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

from sensor_msgs.msg import Joy
from std_msgs.msg import String 
from irobot_create_msgs.msg import IrIntensityVector
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry 

import random
import math

IDLE = 0
TELEOP = 1
TRAVEL_WAYPOINT = 2 

STATE_NAMES = {IDLE: 'IDLE', TELEOP: 'TELEOP', TRAVEL_WAYPOINT: 'TRAVEL_WAYPOINT'}
WAYPOINTS = {
    'ONE':   (1.0, 0.0),
    'TWO':   (1.0, 1.0),
    'THREE': (0.0, 1.0),
    'FOUR':  (-1.0, 0.0),
}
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

        self.ir_intensities = {}
        self.odom = None 
        self.joy = None
        self.pending_gesture = None 
        self.goal = None 
        self.prev_l1 = False    
        self.prev_r1 = False 

        self.reset()

        # self.behavior = IDLE 
        self.behavior = TRAVEL_WAYPOINT 
        self.navigation_cmd_vel = None
        # setup controller to run at 10hz (period=.1s) and call method controller_callback
        self.timer_period = 0.1
        self.timer   = self.create_timer(self.timer_period, self.behavior_callback)
        self.get_logger().info(f'Controller ready {self.behavior}')
        self.joy = None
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
            if gesture in WAYPOINTS:
                self.goal = WAYPOINTS[gesture]
                self.get_logger().info(f'{gesture} -> waypoint {self.goal}')
                self.set_behavior(TRAVEL_WAYPOINT)
        elif self.behavior == TELEOP:
            # gestures are ignored while the operator is driving
            self.controller_op()
        elif self.behavior == TRAVEL_WAYPOINT:
            if gesture == 'FIST':            # cancel
                self.set_behavior(IDLE)
            else:
                self.travel_waypoint()


    def travel_waypoint(self):
        self.get_logger().info(f'Autonomously commanding: {self.navigation_cmd_vel}')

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