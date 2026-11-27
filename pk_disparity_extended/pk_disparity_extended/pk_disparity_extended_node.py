"""
DISPARITY EXTENDED
================================================================
"""
import math

from ackermann_msgs.msg import AckermannDriveStamped
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker


from gap_follow import viz


class ReactiveFollowGap(Node):

    # ============================================================
    #  SETUP
    # ============================================================
    def __init__(self):
        super().__init__('reactive_node')

        # ---- parameters (set from the command line or a launch file) ----
        self.declare_parameter('speed', 1.0)           # [m/s] top speed
        self.declare_parameter('max_range', 8.0)       # [m]   see PREPROCESS
        self.declare_parameter('clearance', 0.18)      # [m]   see EXTEND
        self.declare_parameter('disparity', 0.1)       # [m]   jump that counts as an edge
        self.declare_parameter('max_steer', 0.34)      # [rad] steering limit of the car

        self.speed = self.get_parameter('speed').value
        self.max_range = self.get_parameter('max_range').value
        self.clearance = self.get_parameter('clearance').value
        self.disparity = self.get_parameter('disparity').value             
        self.max_steer = self.get_parameter('max_steer').value    

        # ---- constants ----
        self.fov = math.radians(180.0)   # [rad] we only look at the front half
        

        # ---- input ----
        self.scan_sub = self.create_subscription(
            LaserScan, 'scan', self.lidar_callback, 10)

        # ---- output ----
        self.drive_pub = self.create_publisher(AckermannDriveStamped, 'drive', 10)

        # ---- RViz ----
        self.proc_pub = self.create_publisher(LaserScan, 'scan_proc', 10)
        self.extended_pub = self.create_publisher(LaserScan, 'scan_extended', 10)
        
        self.target_pub = self.create_publisher(Marker, 'target', 10)

    # ============================================================
    #  PIPELINE - runs once for every laser scan
    # ============================================================
    def lidar_callback(self, scan):
        ranges, angles = self.read_scan(scan)
        ranges, angles = self.preprocess_lidar(ranges, angles)
        extended = self.extend_disparities(ranges, scan.angle_increment)
        best = self.find_max_distance(extended, angles)
        steer, speed = self.drive(angles[best], extended[best])
        self.visualise(scan, ranges, extended, angles, best)

        self.get_logger().info(
            f'steer {round(math.degrees(steer))} deg -> '
            f'speed {speed:.2f} m/s '
            f'({100 * speed / self.speed:.0f} % of top speed)',
            throttle_duration_sec=1.0)

    # ============================================================
    #  READ THE SCAN
    # ============================================================
    def read_scan(self, scan):
        """Return the distance and the angle of every beam."""
        ranges = np.array(scan.ranges)
        # angle 0 is straight ahead, positive angles are to the left
        angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
        return ranges, angles

    # ============================================================
    #  PREPROCESS
    # ============================================================
    def preprocess_lidar(self, ranges, angles):
        """Keep the beams in front of the car and cap the far ones."""
        front = np.abs(angles) <= self.fov / 2
        ranges = ranges[front]
        angles = angles[front]
        # a beam that hits nothing reports `inf` (or `nan`) -> "very far"
        ranges = np.nan_to_num(ranges, nan=self.max_range, posinf=self.max_range)
        # everything further than `max_range` counts as equally far
        ranges = np.minimum(ranges, self.max_range)
        return ranges, angles

    # ============================================================
    #  EXTEND DISPARITIES
    # ============================================================
    def extend_disparities(self, ranges, angle_increment):
        """
        Widen every obstacle edge by half a car width.

        The lidar is a point, the car is not. Wherever the distance jumps
        between two neighbouring beams (a "disparity") there is an edge the
        car could clip, so the beams next to it on the far side are pulled
        in to the distance of the near side.
        """
        extended = ranges.copy()
        for i in range(len(ranges) - 1):
            jump = ranges[i + 1] - ranges[i]
            if abs(jump) <= self.disparity:
                continue

            close = max(min(ranges[i], ranges[i + 1]), 0.05)
            # how many beams does `clearance` metres cover at that distance?
            width = math.ceil(self.clearance / (close * angle_increment))

            if jump > 0:
                # far side is at the higher indices -> extend forward
                start, end = i + 1, min(i + 1 + width, len(ranges))
            else:
                # far side is at the lower indices -> extend backward
                start, end = max(i - width + 1, 0), i + 1
            extended[start:end] = np.minimum(extended[start:end], close)
        return extended



    # ============================================================
    #  FIND BEST DIR
    # ============================================================
    def find_max_distance(self, extended, angles):
        max_distance_i = 0
        for i in range(1, len(extended)):
            if extended[i]>extended[max_distance_i]:
                max_distance_i = i
            elif extended[i] == extended[max_distance_i]:
                if abs(angles[i]) < abs(angles[max_distance_i]):
                    max_distance_i = i

        return max_distance_i
        


    # ============================================================
    #  DRIVE
    # ============================================================
    def drive(self, target_angle, distance_to_obs):
        """Steer towards the best point and pick a speed for that steering."""
        steer = float(np.clip(target_angle, -self.max_steer, self.max_steer))

        speed = self.speed * distance_to_obs/self.max_range
        self.publish_drive(steer, speed)
        return steer, speed

    def publish_drive(self, steer, speed):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.drive.steering_angle = float(steer)
        msg.drive.speed = float(speed)
        self.drive_pub.publish(msg)

    # ============================================================
    #  VISUALISE (RViz only, does not change how the car drives)
    # ============================================================
    def visualise(self, scan, ranges, extended, angles, best):
        self.proc_pub.publish(viz.scan_msg(scan, ranges, angles))
        self.extended_pub.publish(viz.scan_msg(scan, extended, angles))
        self.target_pub.publish(
            viz.target_marker(scan, extended[best], angles[best]))


# ============================================================
#  MAIN
# ============================================================
def main(args=None):
    # handle Ctrl+C ourselves so the context is still alive      # <-- NEW
    # to send a stop command
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = ReactiveFollowGap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.publish_drive(0.0, 0.0)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
