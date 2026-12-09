import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from tf2_msgs.msg import TFMessage


class Experiment(Node):
    def __init__(self):
        super().__init__('experiment_motion')
        self.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.publisher = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.create_subscription(TFMessage, '/tf', self.truth, 100)
        self.create_subscription(Odometry, '/odom', self.odometry, 10)
        self.create_subscription(OccupancyGrid, '/map', self.mapping, 10)
        self.have_odom = False
        self.have_map = False
        self.started = False
        self.last_angle = None
        self.travel = 0.0
        self.stop_time = None
        self.done = False
        self.create_timer(0.1, self.tick)

    def odometry(self, msg):
        self.have_odom = True

    def mapping(self, msg):
        self.have_map = bool(msg.data)

    def truth(self, msg):
        for tf in msg.transforms:
            if tf.child_frame_id != 'base_link_gt' or not self.started or self.stop_time is not None:
                continue
            p = tf.transform.translation
            angle = math.atan2(p.y, p.x)
            if self.last_angle is not None:
                self.travel += math.atan2(math.sin(angle-self.last_angle), math.cos(angle-self.last_angle))
            self.last_angle = angle
            if self.travel >= 8*math.pi:
                self.stop_time = self.get_clock().now().nanoseconds / 1e9
                self.get_logger().info('Four GT laps complete; stopping and recording final map')

    def tick(self):
        now = self.get_clock().now()
        seconds = now.nanoseconds / 1e9
        if not self.started:
            recorder_ready = self.count_subscribers('/odom') >= 2 and self.count_subscribers('/map') >= 2
            if not (seconds > 5 and self.have_odom and self.have_map and recorder_ready):
                return
            self.started = True
            self.get_logger().info('Recorder, SLAM and odometry ready; starting motion')
        msg = TwistStamped()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = 'base_link'
        if self.stop_time is None:
            msg.twist.linear.x = 0.2
            msg.twist.angular.z = 0.08
        self.publisher.publish(msg)
        if self.stop_time is not None and seconds-self.stop_time > 7:
            self.done = True


def main():
    rclpy.init()
    node = Experiment()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
