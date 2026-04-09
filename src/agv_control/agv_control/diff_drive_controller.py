import math

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster


def yaw_to_quaternion(yaw):
    half_yaw = yaw * 0.5
    return (0.0, 0.0, math.sin(half_yaw), math.cos(half_yaw))


class DiffDriveController(Node):
    def __init__(self):
        super().__init__('agv_controller')

        self.declare_parameter('wheel_radius', 0.08)
        self.declare_parameter('wheel_separation', 0.45)
        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('cmd_vel_timeout', 0.5)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('left_wheel_joint', 'left_wheel_joint')
        self.declare_parameter('right_wheel_joint', 'right_wheel_joint')

        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.wheel_separation = self.get_parameter('wheel_separation').value
        self.publish_rate = self.get_parameter('publish_rate').value
        self.cmd_vel_timeout = self.get_parameter('cmd_vel_timeout').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.left_wheel_joint = self.get_parameter('left_wheel_joint').value
        self.right_wheel_joint = self.get_parameter('right_wheel_joint').value

        self.cmd_linear = 0.0
        self.cmd_angular = 0.0
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.left_wheel_position = 0.0
        self.right_wheel_position = 0.0
        self.left_wheel_velocity = 0.0
        self.right_wheel_velocity = 0.0

        now = self.get_clock().now()
        self.last_cmd_time = now
        self.last_update_time = now

        self.joint_state_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        timer_period = 1.0 / self.publish_rate
        self.create_timer(timer_period, self.update)
        self.get_logger().info('agv_control differential-drive controller started.')

    def cmd_vel_callback(self, msg):
        self.cmd_linear = float(msg.linear.x)
        self.cmd_angular = float(msg.angular.z)
        self.last_cmd_time = self.get_clock().now()

    def update(self):
        now = self.get_clock().now()
        dt = (now - self.last_update_time).nanoseconds / 1e9
        if dt <= 0.0:
            return
        self.last_update_time = now

        cmd_age = (now - self.last_cmd_time).nanoseconds / 1e9
        linear = self.cmd_linear
        angular = self.cmd_angular
        if cmd_age > self.cmd_vel_timeout:
            linear = 0.0
            angular = 0.0

        left_linear = linear - (angular * self.wheel_separation * 0.5)
        right_linear = linear + (angular * self.wheel_separation * 0.5)
        self.left_wheel_velocity = left_linear / self.wheel_radius
        self.right_wheel_velocity = right_linear / self.wheel_radius

        self.left_wheel_position += self.left_wheel_velocity * dt
        self.right_wheel_position += self.right_wheel_velocity * dt

        delta_yaw = angular * dt
        heading = self.yaw + (delta_yaw * 0.5)
        distance = linear * dt
        self.x += distance * math.cos(heading)
        self.y += distance * math.sin(heading)
        self.yaw += delta_yaw

        self.publish_joint_states(now)
        self.publish_odometry(now, linear, angular)
        self.publish_transform(now)

    def publish_joint_states(self, stamp):
        msg = JointState()
        msg.header.stamp = stamp.to_msg()
        msg.name = [self.left_wheel_joint, self.right_wheel_joint]
        msg.position = [self.left_wheel_position, self.right_wheel_position]
        msg.velocity = [self.left_wheel_velocity, self.right_wheel_velocity]
        self.joint_state_pub.publish(msg)

    def publish_odometry(self, stamp, linear, angular):
        msg = Odometry()
        msg.header.stamp = stamp.to_msg()
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        qx, qy, qz, qw = yaw_to_quaternion(self.yaw)
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.twist.twist.linear.x = linear
        msg.twist.twist.angular.z = angular
        self.odom_pub.publish(msg)

    def publish_transform(self, stamp):
        msg = TransformStamped()
        msg.header.stamp = stamp.to_msg()
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.transform.translation.x = self.x
        msg.transform.translation.y = self.y
        msg.transform.translation.z = 0.0
        qx, qy, qz, qw = yaw_to_quaternion(self.yaw)
        msg.transform.rotation.x = qx
        msg.transform.rotation.y = qy
        msg.transform.rotation.z = qz
        msg.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(msg)


def main():
    rclpy.init()
    node = DiffDriveController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
