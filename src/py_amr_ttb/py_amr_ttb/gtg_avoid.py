# import rclpy
# from rclpy.node import Node
# from rclpy.qos import QoSProfile, QoSReliabilityPolicy

# from sensor_msgs.msg import Joy
# from irobot_create_msgs.msg import IrIntensityVector
# from geometry_msgs.msg import Twist
# from nav_msgs.msg import Odometry
# from irobot_create_msgs.srv import ResetPose
# from sensor_msgs.msg import LaserScan

# import random
# import math

# TELEOP = 1
# AUTONOMOUS_WANDERING = 2
# CRUISE_CONTROL = 3

# class TTBController(Node):

#     def __init__(self):
#         super().__init__('gtg')
#         # TODO: Update 'TTBXX/' topics with your team's robot number (e.g. TTB02 for robot 2)

#         # setup publisher for Twist msg to /TTBXX/cmd_vel with buffer size = 10
#         self.publisher_ = self.create_publisher(
#             Twist,
#             '/TTB09/cmd_vel',
#             10
#         )

#         # setup subscriber to Imu msg from /TTBXX/imu with buffer size = 10
#         qos_profile = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.BEST_EFFORT)

#         self.client = self.create_client(ResetPose, '/TTB09/reset_pose')
#         self.get_logger().info('Resetting pose')
#         while not self.client.wait_for_service(timeout_sec=1.0):
#             self.get_logger().info('Service not available')
#         future = self.client.call_async(ResetPose.Request())
#         self.get_logger().info('Reset pose')
#         rclpy.spin_until_future_complete(self, future)
        
#         self.odom_subsriber = self.create_subscription(
#             Odometry,
#             '/TTB09/odom',
#             self.odom_callback,
#             qos_profile
#         )

#         self.scan_subscriber = self.create_subscription(
#             LaserScan,
#             '/TTB09/scan',
#             self.scan_callback,
#             qos_profile
#         )

#         self.ir_intensities = {}
#         self.odom = None 
#         self.scan = None

#         self.reset()

#         # setup controller to run at 10hz (period=.1s) and call method controller_callback
#         self.timer_period = 0.1
#         self.timer   = self.create_timer(self.timer_period, self.behavior_callback)

#         self.joy = None
#         # when count >=30, stop moving vehicle
#         # self.count = 0
#         self.direction = 0
#         self.prev_behavior = AUTONOMOUS_WANDERING
#         self.behavior = AUTONOMOUS_WANDERING
#         self.cruise_speed = 0.0

#     def reset(self):
#         self.output = 0
#         self.turn_count = 0
#         self.previous_error = 0
#         self.integral = 0
#         self.output = 0

#     def joystick_callback(self, joy: Joy):
#         self.joy = joy

#         if self.behavior != AUTONOMOUS_WANDERING and self.joy.buttons[4] == 1: # L1
#             self.reset()
#             self.behavior = AUTONOMOUS_WANDERING
#             self.prev_behavior = self.behavior
#         elif self.behavior != CRUISE_CONTROL and self.joy.buttons[6] == 1: # L2
#             self.reset()
#             self.behavior = CRUISE_CONTROL
#             self.prev_behavior = self.behavior
#         elif self.behavior == TELEOP and self.joy.buttons[5] == 0:
#             self.reset()
#             self.behavior = self.prev_behavior
#         elif self.joy.buttons[5] == 1: # R1
#             self.behavior = TELEOP

#         if self.joy.buttons[3] == 1: #square
#             self.reset()
#             self.cruise_speed = 0.1
#         elif self.joy.buttons[2] == 1: #triangle
#             self.reset()
#             self.cruise_speed = 0.2
#         elif self.joy.buttons[1] == 1: #circle
#             self.reset()
#             self.cruise_speed = 0.4
#         elif self.joy.buttons[0] == 1: #x (stop)
#             self.reset()
#             self.cruise_speed = 0.0

#     def wrap_rad(self, theta):
#         while theta > math.pi:
#             theta -= math.pi * 2
#         while theta < -math.pi:
#             theta += math.pi * 2
#         return theta
#         # return (theta + math.pi) % (2 * math.pi) - math.pi

#     def go_to_goal(self):
#         if self.odom is None:
#             return

#         if self.scan is None:
#             return

#         # for angle, range in zip(range(self.scan.angle_min, self.scan.angle_max, self.scan.angle_increment), self.scan.ranges):
#         #     pass        

#         Kv = 0.4
#         Kp = 0.5
#         xg, yg = 1.0, 0.0
#         x, y = self.odom.pose.pose.position.x, self.odom.pose.pose.position.y
#         self.get_logger().info(f'{x}, {y}')

#         dist = ((xg - x)**2 + (yg - y)**2) ** 0.5

#         if dist < 0.01:
#             return

#         vd = Kv * dist
#         td = math.atan2(yg - y, xg - x)
#         orientation = self.odom.pose.pose.orientation
#         tz = math.atan2(2 * (orientation.y * orientation.z + orientation.w * orientation.z), orientation.w**2 + orientation.x**2 - orientation.y**2 - orientation.z**2)

#         angle_body_frame = self.wrap_rad(td - tz)
#         mid_idx = round((angle_body_frame - self.scan.angle_min) // self.scan.angle_increment)

#         DISTANCE_THRESHOLD = 25

#         opt_idx = mid_idx

#         for i in range(len(self.scan.ranges) // 2):
#             if self.scan.ranges[mid_idx - i] > DISTANCE_THRESHOLD:
#                 opt_idx = mid_idx - i
#                 break
#             elif self.scan.ranges[mid_idx + i] > DISTANCE_THRESHOLD:
#                 opt_idx = mid_idx + i
#                 break


#         opt_angle = opt_idx * self.scan.angle_increment - self.scan.angle_min
#         gamma = Kp * opt_angle
#         self.get_logger().info(f'td = {td}, t = {tz}, gamma = {gamma}')

#         twist = Twist()
#         twist.linear.x = vd
#         twist.angular.z = gamma

#         self.publisher_.publish(twist)

#     def behavior_callback(self):
#         # if b
#         self.go_to_goal()

#         return

#         self.get_logger().info(f'{self.behavior}')
#         if self.behavior == TELEOP:
#             self.controller_op()
#         elif self.behavior == AUTONOMOUS_WANDERING:
#             self.wander()
#         elif self.behavior == CRUISE_CONTROL:    
#             self.cruise(self.cruise_speed)
#         else:
#             self.get_logger().info('Invalid behavior selected!')


#     def cruise(self, setpoint):
#         if not self.odom:
#             self.get_logger().info("No odom yet!")
#             return

#         kp, ki, kd = 0.1, 0.001, 0.03
#         msg = Twist()

#         #pid 
#         measured_speed = self.odom.twist.twist.linear.x 
#         error = setpoint - measured_speed 
#         self.integral += error * self.timer_period 
#         derivative = (error - self.previous_error)/self.timer_period 
#         self.output = self.output + kp * error + ki * self.integral + kd*derivative
#         self.previous_error = error

#         self.get_logger().info(f"Speed: {measured_speed:.3f}; Error: {error:.3f}; Output: {self.output:.3f}")

#         msg.linear.x = self.output
#         self.publisher_.publish(msg)


#     def controller_op(self):
#         # create msg which makes TTB speed 0.1 m/s and angular velocity 0.4rad/s
#         # if count >=30 (~3 seconds), stop moving
        
#         if not self.joy:
#             return

#         max_speed = 2  # m/s
#         max_turn_rate = 2  # rad/s

#         msg = Twist()
#         msg.linear.x  = self.joy.axes[1] * max_speed
#         msg.angular.z = self.joy.axes[0] * max_turn_rate

#         self.publisher_.publish(msg)
#         # self.get_logger().info(f'Sent msg: {msg}')


#     def wander(self):
#         msg = Twist()

#         turn_rate = 1.0  # rad/s
#         cb_freq = 1/self.timer_period  # Hz
#         speed = 0.3  # m/s
#         intensity_cutoff = 250

#         min_angle = 90  # deg
#         max_angle = 180  # deg

#         min_ticks = round(math.radians(min_angle) / turn_rate * cb_freq)
#         max_ticks = round(math.radians(max_angle) / turn_rate * cb_freq)

#         self.get_logger().info(f"Min Ticks: {min_ticks}; Max Ticks: {max_ticks}")

#         # fl_intensity = self.ir_intensities.get("ir_intensity_front_center_left", 0)
#         # fr_intensity = self.ir_intensities.get("ir_intensity_front_center_right", 0)

#         max_intensity = max([self.ir_intensities.get(k, 0) for k in self.ir_intensities] + [0])

#         if self.turn_count > 0:
#             msg.angular.z = turn_rate * self.direction
#             self.turn_count -= 1
#         elif max_intensity > intensity_cutoff:
#             self.turn_count = random.randint(min_ticks, max_ticks)
#             # self.turn_count = random.choice((min_ticks, max_ticks))
#             self.direction = random.choice([1, -1])
#         else:
#             msg.linear.x = speed

#         self.publisher_.publish(msg)

#     def ir_callback(self, msg: IrIntensityVector):
#         for reading in msg.readings:
#             self.ir_intensities[reading.header.frame_id] = reading.value

#     def odom_callback(self, msg:Odometry):
#         self.odom = msg 

#     def scan_callback(self, msg: LaserScan):
#         self.scan = msg


# def main(args=None):
#     rclpy.init(args=args)

#     ttb_controller = TTBController()

#     rclpy.spin(ttb_controller)

#     ttb_controller.destroy_node()
#     rclpy.shutdown()

# if __name__ == '__main__':
#     main()

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

from sensor_msgs.msg import Joy
from irobot_create_msgs.msg import IrIntensityVector
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from irobot_create_msgs.srv import ResetPose
from sensor_msgs.msg import LaserScan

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

        self.scan_subscriber = self.create_subscription(
            LaserScan,
            '/TTB09/scan',
            self.scan_callback,
            qos_profile
        )

        self.ir_intensities = {}
        self.odom = None 
        self.scan = None

        self.reset()

        # setup controller to run at 10hz (period=.1s) and call method controller_callback
        self.timer_period = 0.1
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

        if self.scan is None:
            return

        # for angle, range in zip(range(self.scan.angle_min, self.scan.angle_max, self.scan.angle_increment), self.scan.ranges):
        #     pass        

        Kv = 0.075
        Kp = 2
        xg, yg = 2.5, 0.0
        x, y = self.odom.pose.pose.position.x, self.odom.pose.pose.position.y

        # scan = self.scan.ranges[len(self.scan.ranges)*3//4:] + self.scan.ranges[:len(self.scan.ranges)*3//4]
        scan = self.scan.ranges
        # scan = scan[::-1]
        # self.get_logger().info(f'{x}, {y}')

        dist = ((xg - x)**2 + (yg - y)**2) ** 0.5

        if dist < 0.1:
            return

        vd = Kv * dist
        goal_angle = math.atan2(yg - y, xg - x)
        orientation = self.odom.pose.pose.orientation
        robot_angle = math.atan2(2 * (orientation.y * orientation.z + orientation.w * orientation.z), orientation.w**2 + orientation.x**2 - orientation.y**2 - orientation.z**2)

        wish_angle = self.wrap_rad(goal_angle - robot_angle)
        wish_idx = round((self.wrap_rad(wish_angle + math.pi/2) % (2 * math.pi)) // self.scan.angle_increment)

        DISTANCE_THRESHOLD = 0.75

        # min_dist_ahead = min(scan[:len(scan)//2])

        # window_angle = robot_radius / min_dist_ahead
        # window_size = int(window_angle // self.scan.angle_increment)

        # window_size = 0
        window_size = 75

        opt_idx = wish_idx

        for i in range(len(scan) // 2 - 1):
            # break
            if all(scan[(wish_idx - i + j) % len(scan)] > DISTANCE_THRESHOLD for j in range(-window_size, window_size+1)):
                opt_idx = wish_idx - i
                break
            elif all(scan[(wish_idx + i + j) % len(scan)] > DISTANCE_THRESHOLD for j in range(-window_size, window_size+1)):
                opt_idx = wish_idx + i
                # self.get_logger().info(f'window = {self.scan.ranges[mid_idx + i - WINDOW_SIZE : mid_idx + i + WINDOW_SIZE]}')
                break

        opt_idx %= len(scan)


        # opt_angle = self.wrap_rad(opt_idx * self.scan.angle_increment + self.scan.angle_min - math.pi/2)

        opt_angle = self.wrap_rad(opt_idx * self.scan.angle_increment - math.pi / 2)

        robot_radius = 0.211* 2.5
        dist_to_corner = min(scan[opt_idx-2:opt_idx+2])
        extra_angle = math.asin(min(robot_radius / dist_to_corner, 1))

        opt_angle += extra_angle * (-1 if opt_angle < wish_angle else 1)

        # if abs(opt_idx - wish_idx) > WINDOW_SIZE / 2:
        #     twist = Twist()
        #     twist.linear.x = 0.25 # for going around box, can be fast. for real maze, go 0.15-ish
        #     twist.angular.z = opt_angle / abs(opt_angle) * math.pi / 2
        #     self.publisher_.publish(twist)
        #     return
        
        # self.get_logger().info(f'{opt_idx} {opt_angle} window = {scan[max(0, opt_idx - WINDOW_SIZE) : min(opt_idx + WINDOW_SIZE, len(scan)-1)]}')
        # self.get_logger().info(f'{opt_idx} {opt_angle} window = {scan[max(0, opt_idx - WINDOW_SIZE) : min(opt_idx + WINDOW_SIZE, len(scan)-1)]}')
        # self.get_logger().info(f'{scan[0]}, {scan[len(scan) // 4]}, {scan[len(scan) * 2 // 4]}, {scan[len(scan) * 3 // 4]}')
        # self.get_logger().info(f"{wish_angle = } {wish_idx = } dist: {scan[wish_idx]}")
        # self.get_logger().info(f'{scan[opt_idx] - DISTANCE_THRESHOLD}')

        self.get_logger().info(f"{wish_angle = :.3f}, {opt_angle = :.3f}, {opt_idx = }, distance forward = {scan[len(scan) // 4]:.3f}, distance at wish = {scan[wish_idx]:.3f}, distance at opt = {scan[opt_idx]:.3f}")

        # self.get_logger().info(f"{self.scan.angle_min = }, {self.scan.angle_max = }")

        # self.get_logger().info(f"{scan[opt_idx-WINDOW_SIZE:opt_idx+WINDOW_SIZE]}")
        # distance_ahead = self.scan.ranges[len(self.scan.ranges)//2]


        gamma = Kp * opt_angle
        # self.get_logger().info(f'robot_angle: {robot_angle}, x: {x}, y: {y}, goal_angle = {goal_angle}, wish_angle: {wish_angle}, wish_idx: {wish_idx}, opt_angle: {opt_angle}, opt_idx: {opt_idx}')
        # self._logger.info(f'distance_ahead:{distance_ahead}')
        twist = Twist()
        twist.linear.x = vd
        twist.angular.z = gamma

        self.publisher_.publish(twist)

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

    def scan_callback(self, msg: LaserScan):
        self.scan = msg
        # self._logger.info(f"angle_min: {msg.angle_min}, angle_max: {msg.angle_max}, angle_increment: {msg.angle_increment}, len(ranges): {len(msg.ranges)}, range_min: {msg.range_min}, range_max: {msg.range_max}")


def main(args=None):
    rclpy.init(args=args)

    ttb_controller = TTBController()

    rclpy.spin(ttb_controller)

    ttb_controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
