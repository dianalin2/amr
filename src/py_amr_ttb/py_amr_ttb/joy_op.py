import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist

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
        self.subscriber_ = self.create_subscription(
            Joy,
            '/TTB09/joy',
            self.joy_callback,
            qos_profile
        )

        # setup controller to run at 10hz (period=.1s) and call method controller_callback
        timer_period = 0.1
        self.timer   = self.create_timer(timer_period, self.controller_callback)

        self.joy = None
        # when count >=30, stop moving vehicle
        # self.count = 0

    def controller_callback(self):
        # create msg which makes TTB speed 0.1 m/s and angular velocity 0.4rad/s
        # if count >=30 (~3 seconds), stop moving
        

        if not self.joy:
            return

        max_speed = 0.5  # m/s
        max_turn_rate = 1  # rad/s

        msg = Twist()
        msg.linear.x  = self.joy.axes[1] * max_speed
        msg.angular.z = self.joy.axes[0] * max_turn_rate

        self.publisher_.publish(msg)
        self.get_logger().info(f'Sent msg: {msg}')


    def joy_callback(self, msg):
        # print angular velocity from imu message to console
        self.joy = msg
        self.get_logger().info(f'Recvd joy msg: {msg}')



def main(args=None):
    rclpy.init(args=args)

    ttb_controller = TTBController()

    rclpy.spin(ttb_controller)

    ttb_controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
