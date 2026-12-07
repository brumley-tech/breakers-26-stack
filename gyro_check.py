import math, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry

class G(Node):
    def __init__(s):
        super().__init__('gyro_check')
        s.t = None
        s.total = 0.0
        s.unw = 0.0
        s.prev = None
        s.create_subscription(Imu, '/imu_broad/imu', s.imu, 50)
        s.create_subscription(Odometry, '/diff_cont/odom', s.odom, 10)
        s.create_timer(1.0, s.show)

    def imu(s, m):
        t = s.get_clock().now().nanoseconds * 1e-9
        if s.t is not None and 0 < t - s.t < 0.5:
            s.total += m.angular_velocity.z * (t - s.t)
        s.t = t

    def odom(s, m):
        q = m.pose.pose.orientation
        y = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        if s.prev is not None:
            d = (y - s.prev + math.pi) % (2*math.pi) - math.pi
            s.unw += d
        s.prev = y

    def show(s):
        print(f"IMU integrated: {math.degrees(s.total):7.1f} deg | wheel odom: {math.degrees(s.unw):7.1f} deg")

rclpy.init()
rclpy.spin(G())
