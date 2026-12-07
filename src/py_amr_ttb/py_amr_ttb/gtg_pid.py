import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

from sensor_msgs.msg import Joy
from irobot_create_msgs.msg import IrIntensityVector
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from irobot_create_msgs.srv import ResetPose

import random
import math

TELEOP = 1
AUTONOMOUS_WANDERING = 2
CRUISE_CONTROL = 3

class TTBController(Node):

    def __init__(self):
        super().__init__('gtg')
        # TODO: Update 'TTBXX/' topics with your team's robot number (e.g. TTB02 for robot 2)

        # setup publisher for Twist msg to /TTBXX/cmd_vel with buffer size = 10
        self.publisher_ = self.create_publisher(
            Twist,
            '/TTB09/cmd_vel',
            10
        )

        # setup subscriber to Imu msg from /TTBXX/imu with buffer size = 10
        qos_profile = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.BEST_EFFORT)

        self.client = self.create_client(ResetPose, '/TTB09/reset_pose')
        self.get_logger().info('Resetting pose')
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Service not available')
        future = self.client.call_async(ResetPose.Request())
        self.get_logger().info('Reset pose')
        rclpy.spin_until_future_complete(self, future)
        
        self.odom_subsriber = self.create_subscription(
            Odometry,
            '/TTB09/odom',
            self.odom_callback,
            qos_profile
        )

        self.ir_intensities = {}
        self.odom = None 

        self.reset()

        # setup controller to run at 10hz (period=.1s) and call method controller_callback
        self.timer_period = 0.1
        self.count = 0
        self.timer   = self.create_timer(self.timer_period, self.behavior_callback)

        self.joy = None
        # when count >=30, stop moving vehicle
        # self.count = 0
        self.direction = 0
        self.prev_behavior = AUTONOMOUS_WANDERING
        self.behavior = AUTONOMOUS_WANDERING
        self.cruise_speed = 0.0

    def reset(self):
        self.output = 0
        self.turn_count = 0
        self.previous_error = 0
        self.integral = 0
        self.output = 0

    def joystick_callback(self, joy: Joy):
        self.joy = joy

        if self.behavior != AUTONOMOUS_WANDERING and self.joy.buttons[4] == 1: # L1
            self.reset()
            self.behavior = AUTONOMOUS_WANDERING
            self.prev_behavior = self.behavior
        elif self.behavior != CRUISE_CONTROL and self.joy.buttons[6] == 1: # L2
            self.reset()
            self.behavior = CRUISE_CONTROL
            self.prev_behavior = self.behavior
        elif self.behavior == TELEOP and self.joy.buttons[5] == 0:
            self.reset()
            self.behavior = self.prev_behavior
        elif self.joy.buttons[5] == 1: # R1
            self.behavior = TELEOP

        if self.joy.buttons[3] == 1: #square
            self.reset()
            self.cruise_speed = 0.1
        elif self.joy.buttons[2] == 1: #triangle
            self.reset()
            self.cruise_speed = 0.2
        elif self.joy.buttons[1] == 1: #circle
            self.reset()
            self.cruise_speed = 0.4
        elif self.joy.buttons[0] == 1: #x (stop)
            self.reset()
            self.cruise_speed = 0.0

    def wrap_rad(self, theta):
        while theta > math.pi:
            theta -= math.pi * 2
        while theta < -math.pi:
            theta += math.pi * 2
        return theta
        # return (theta + math.pi) % (2 * math.pi) - math.pi

    def go_to_goal(self):
        if self.odom is None:
            return
        Kp = 0.8
        xg = 0.5
        yg = 0.5

        x, y = self.odom.pose.pose.position.x, self.odom.pose.pose.position.y
        self.get_logger().info(f'{x}, {y}')

        # if self.count > 3:
        #     self.publisher_.publish(twist)
        #     return

        dist = ((xg - x)**2 + (yg- y)**2) ** 0.5

        if dist < 0.1:
            return
        
        kp, ki, kd = 0.1, 0.001, 0.03
        msg = Twist()
        measured_speed = self.odom.twist.twist.linear.x 
        error = 1.0 - measured_speed 
        self.integral += error * self.timer_period 
        derivative = (error - self.previous_error)/self.timer_period 
        self.output = self.output + kp * error + ki * self.integral + kd*derivative
        self.previous_error = error
        msg.linear.x = self.output

        td = math.atan2(yg - y, xg - x)
        orientation = self.odom.pose.pose.orientation
        tz = math.atan2(2 * (orientation.y * orientation.z + orientation.w * orientation.z), orientation.w**2 + orientation.x**2 - orientation.y**2 - orientation.z**2)
        gamma = Kp * self.wrap_rad(td - tz)
        self.get_logger().info(f'td = {td}, t = {tz}, gamma = {gamma}')
        msg.angular.z = gamma

        self.publisher_.publish(msg)

    def behavior_callback(self):
        # if b
        self.go_to_goal()

        return

        self.get_logger().info(f'{self.behavior}')
        if self.behavior == TELEOP:
            self.controller_op()
        elif self.behavior == AUTONOMOUS_WANDERING:
            self.wander()
        elif self.behavior == CRUISE_CONTROL:    
            self.cruise(self.cruise_speed)
        else:
            self.get_logger().info('Invalid behavior selected!')


    def cruise(self, setpoint):
        if not self.odom:
            self.get_logger().info("No odom yet!")
            return

        kp, ki, kd = 0.1, 0.001, 0.03
        msg = Twist()

        #pid 
        measured_speed = self.odom.twist.twist.linear.x 
        error = setpoint - measured_speed 
        self.integral += error * self.timer_period 
        derivative = (error - self.previous_error)/self.timer_period 
        self.output = self.output + kp * error + ki * self.integral + kd*derivative
        self.previous_error = error

        self.get_logger().info(f"Speed: {measured_speed:.3f}; Error: {error:.3f}; Output: {self.output:.3f}")

        msg.linear.x = self.output
        self.publisher_.publish(msg)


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


    def wander(self):
        msg = Twist()

        turn_rate = 1.0  # rad/s
        cb_freq = 1/self.timer_period  # Hz
        speed = 0.3  # m/s
        intensity_cutoff = 250

        min_angle = 90  # deg
        max_angle = 180  # deg

        min_ticks = round(math.radians(min_angle) / turn_rate * cb_freq)
        max_ticks = round(math.radians(max_angle) / turn_rate * cb_freq)

        self.get_logger().info(f"Min Ticks: {min_ticks}; Max Ticks: {max_ticks}")

        # fl_intensity = self.ir_intensities.get("ir_intensity_front_center_left", 0)
        # fr_intensity = self.ir_intensities.get("ir_intensity_front_center_right", 0)

        max_intensity = max([self.ir_intensities.get(k, 0) for k in self.ir_intensities] + [0])

        if self.turn_count > 0:
            msg.angular.z = turn_rate * self.direction
            self.turn_count -= 1
        elif max_intensity > intensity_cutoff:
            self.turn_count = random.randint(min_ticks, max_ticks)
            # self.turn_count = random.choice((min_ticks, max_ticks))
            self.direction = random.choice([1, -1])
        else:
            msg.linear.x = speed

        self.publisher_.publish(msg)

    def ir_callback(self, msg: IrIntensityVector):
        for reading in msg.readings:
            self.ir_intensities[reading.header.frame_id] = reading.value

    def odom_callback(self, msg:Odometry):
        self.odom = msg 


def main(args=None):
    rclpy.init(args=args)

    ttb_controller = TTBController()

    rclpy.spin(ttb_controller)

    ttb_controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
