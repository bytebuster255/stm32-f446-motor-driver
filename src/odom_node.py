import math
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped, Quaternion
from tf2_ros import TransformBroadcaster

class SkidSteerOdom(Node):
    def __init__(self):
        super().__init__('skid_steer_odom_node')

        self.TICKS_PER_METER = 1500.0  
        self.WHEEL_BASE = 0.30  

        self.ticks = [0, 0, 0, 0]
        self.prev_left_ticks = 0.0
        self.prev_right_ticks = 0.0

        self.x = 0.0
        self.y = 0.0
        self.th = 0.0

        self.last_time = self.get_clock().now()

        self.create_subscription(Int32, 'encoder_ticks_1', self.enc1_cb, 10)
        self.create_subscription(Int32, 'encoder_ticks_2', self.enc2_cb, 10)
        self.create_subscription(Int32, 'encoder_ticks_3', self.enc3_cb, 10)
        self.create_subscription(Int32, 'encoder_ticks_4', self.enc4_cb, 10)

        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.timer = self.create_timer(0.1, self.calculate_and_publish_odom)
        self.get_logger().info("Odometri düğümü başlatıldı! Ticks bekleniyor...")

    def enc1_cb(self, msg): self.ticks[0] = msg.data
    def enc2_cb(self, msg): self.ticks[1] = msg.data
    def enc3_cb(self, msg): self.ticks[2] = msg.data
    def enc4_cb(self, msg): self.ticks[3] = msg.data

    def euler_to_quaternion(self, roll, pitch, yaw):
        qx = math.sin(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) - math.cos(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
        qy = math.cos(roll/2) * math.sin(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.cos(pitch/2) * math.sin(yaw/2)
        qz = math.cos(roll/2) * math.cos(pitch/2) * math.sin(yaw/2) - math.sin(roll/2) * math.sin(pitch/2) * math.cos(yaw/2)
        qw = math.cos(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
        return Quaternion(x=qx, y=qy, z=qz, w=qw)

    def calculate_and_publish_odom(self):
        current_time = self.get_clock().now()
        dt = (current_time.nanoseconds - self.last_time.nanoseconds) / 1e9
        
        if dt == 0:
            return

        current_left_ticks = (self.ticks[0] + self.ticks[2]) / 2.0
        current_right_ticks = (self.ticks[1] + self.ticks[3]) / 2.0

        delta_left_ticks = current_left_ticks - self.prev_left_ticks
        delta_right_ticks = current_right_ticks - self.prev_right_ticks

        dist_left = delta_left_ticks / self.TICKS_PER_METER
        dist_right = delta_right_ticks / self.TICKS_PER_METER

        dist_center = (dist_left + dist_right) / 2.0

        delta_th = (dist_right - dist_left) / self.WHEEL_BASE

        self.x += dist_center * math.cos(self.th + (delta_th / 2.0))
        self.y += dist_center * math.sin(self.th + (delta_th / 2.0))
        self.th += delta_th

        vx = dist_center / dt
        vth = delta_th / dt

        t = TransformStamped()
        t.header.stamp = current_time.to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation = self.euler_to_quaternion(0, 0, self.th)
        self.tf_broadcaster.sendTransform(t)

        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation = t.transform.rotation

        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = vth

        self.odom_pub.publish(odom)

        self.prev_left_ticks = current_left_ticks
        self.prev_right_ticks = current_right_ticks
        self.last_time = current_time

def main(args=None):
    rclpy.init(args=args)
    node = SkidSteerOdom()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()