"""Fuses the UWB-derived rover pose with the camera's point cloud into a map.

Subscribes to the RealSense point cloud (published by the
quality_vision package, see its README for the exact topic name), looks up
the map -> <cloud frame> transform via tf2 (populated by trilateration_node's
map -> base_link broadcast plus a static base_link -> camera transform you
need to add - see below), transforms each incoming cloud into the map frame,
and republishes the running accumulation on 'map_points'.

KNOWN GAP: UWB trilateration alone gives (x, y) position but not heading -
there's no orientation reference from 3 static anchors. trilateration_node
currently publishes identity orientation, which means the accumulated map
will be positionally correct but rotated incorrectly unless a heading
source (IMU, dual-tag UWB, wheel odometry) is added upstream. Treat the
map this produces as directionally unreliable until that's addressed.

Not yet run against real hardware - realsense-ros/tf2_sensor_msgs aren't
installed yet (see BOOTSTRAP.md). Written to standard ROS2 APIs but unverified.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformListener
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException
from tf2_sensor_msgs.tf2_sensor_msgs import do_transform_cloud

MAX_ACCUMULATED_POINTS = 2_000_000


class MapFusionNode(Node):

    def __init__(self):
        super().__init__('map_fusion_node')

        self.declare_parameter('input_cloud_topic', '/camera/camera/depth/color/points')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('publish_rate_hz', 1.0)

        self._map_frame = self.get_parameter('map_frame').value
        self._points = []  # accumulated (x, y, z) tuples in map frame

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        input_topic = self.get_parameter('input_cloud_topic').value
        self.create_subscription(PointCloud2, input_topic, self._on_cloud, 10)

        self._map_pub = self.create_publisher(PointCloud2, 'map_points', 1)
        period = 1.0 / self.get_parameter('publish_rate_hz').value
        self.create_timer(period, self._publish_map)

        self.get_logger().info(
            f'Accumulating {input_topic} into the "{self._map_frame}" frame. '
            'Requires a static transform publisher for base_link -> camera '
            'frame (physical mounting offset) - not set up yet, see README.'
        )

    def _on_cloud(self, msg: PointCloud2):
        try:
            transform = self._tf_buffer.lookup_transform(
                self._map_frame, msg.header.frame_id, msg.header.stamp,
            )
        except (LookupException, ConnectivityException, ExtrapolationException) as exc:
            self.get_logger().debug(f'No transform yet for map fusion: {exc}')
            return

        transformed = do_transform_cloud(msg, transform)
        new_points = list(point_cloud2.read_points(
            transformed, field_names=('x', 'y', 'z'), skip_nans=True,
        ))

        self._points.extend((p[0], p[1], p[2]) for p in new_points)
        if len(self._points) > MAX_ACCUMULATED_POINTS:
            self._points = self._points[-MAX_ACCUMULATED_POINTS:]

    def _publish_map(self):
        if not self._points:
            return

        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = self._map_frame
        cloud = point_cloud2.create_cloud_xyz32(header=header, points=self._points)
        self._map_pub.publish(cloud)


def main(args=None):
    rclpy.init(args=args)
    node = MapFusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
