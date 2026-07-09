"""Fuses the UWB anchor range(s) into a rover (x, y) position.

Subscribes to 'uwb/range/<anchor_node_id>' (published by uwb_ranging_node),
publishes geometry_msgs/PoseStamped on 'rover_pose' (frame_id 'map') and
broadcasts the map -> base_link tf, so the camera's point cloud can be
transformed into the map frame downstream (see map_fusion_node.py).

Your field has 2 fixed anchors, not 3 - see trilateration.py for why that's
mathematically ambiguous (mirrored position across the anchor baseline) and
how prefer_positive_side resolves it. Get that wrong and everything will be
reflected. Add a 3rd anchor and this switches to unambiguous trilateration
automatically.

anchor_node_ids / anchor_x / anchor_y in config/uwb_anchors.yaml are
placeholders - fill in the real anchor node IDs and their measured
positions in the field before this produces a meaningful position.
"""
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped
from std_msgs.msg import Float32
from tf2_ros import TransformBroadcaster

from .trilateration import bilaterate, trilaterate

MAX_RANGE_AGE_SEC = 1.0


class TrilaterationNode(Node):

    def __init__(self):
        super().__init__('trilateration_node')

        self.declare_parameter('anchor_node_ids', [0, 0])
        self.declare_parameter('anchor_x', [0.0, 0.0])
        self.declare_parameter('anchor_y', [0.0, 0.0])
        self.declare_parameter('prefer_positive_side', True)
        self.declare_parameter('update_rate_hz', 5.0)
        # Off by default: rtabmap_slam.launch.py (quality_vision) now owns
        # map -> base_link via its own visual odometry. Only enable this if
        # you're running UWB-only, without SLAM - two nodes both publishing
        # the same transform is invalid and one will silently "win" per-tick.
        self.declare_parameter('publish_tf', False)

        anchor_ids = self.get_parameter('anchor_node_ids').value
        anchor_x = self.get_parameter('anchor_x').value
        anchor_y = self.get_parameter('anchor_y').value
        self._prefer_positive_side = self.get_parameter('prefer_positive_side').value
        self._publish_tf = self.get_parameter('publish_tf').value

        if len(anchor_ids) not in (2, 3) or 0 in anchor_ids:
            self.get_logger().warn(
                'anchor_node_ids not fully configured (need 2 or 3 real node '
                'IDs in config/uwb_anchors.yaml) - this node will idle.'
            )
            self._anchors = []
        else:
            self._anchors = list(zip(anchor_ids, zip(anchor_x, anchor_y)))
            if len(self._anchors) == 2:
                self.get_logger().warn(
                    'Only 2 anchors configured: position is resolved with the '
                    'prefer_positive_side assumption, not unambiguous. Add a '
                    '3rd anchor for a mathematically unique fix.'
                )

        self._latest_range = {}  # anchor_id -> (range_m, monotonic_timestamp)

        for anchor_id, _ in self._anchors:
            self.create_subscription(
                Float32, f'uwb/range/{anchor_id}',
                self._make_range_callback(anchor_id), 10,
            )

        self._pose_pub = self.create_publisher(PoseStamped, 'rover_pose', 10)
        self._tf_broadcaster = TransformBroadcaster(self)

        period = 1.0 / self.get_parameter('update_rate_hz').value
        self.create_timer(period, self._update_pose)

    def _make_range_callback(self, anchor_id):
        def callback(msg: Float32):
            self._latest_range[anchor_id] = (msg.data, time.monotonic())
        return callback

    def _update_pose(self):
        if not self._anchors:
            return

        now = time.monotonic()
        ranges = []
        positions = []
        for anchor_id, position in self._anchors:
            entry = self._latest_range.get(anchor_id)
            if entry is None or (now - entry[1]) > MAX_RANGE_AGE_SEC:
                return  # missing or stale reading from this anchor, skip this cycle
            ranges.append(entry[0])
            positions.append(position)

        if len(self._anchors) == 2:
            result = bilaterate(positions, ranges, self._prefer_positive_side)
        else:
            result = trilaterate(positions, ranges)

        if result is None:
            self.get_logger().warn('Position solve failed (bad geometry or inconsistent ranges)')
            return
        x, y = result

        stamp = self.get_clock().now().to_msg()

        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = 'map'
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.w = 1.0  # heading not observable from UWB alone
        self._pose_pub.publish(pose)

        if self._publish_tf:
            transform = TransformStamped()
            transform.header.stamp = stamp
            transform.header.frame_id = 'map'
            transform.child_frame_id = 'base_link'
            transform.transform.translation.x = x
            transform.transform.translation.y = y
            transform.transform.rotation.w = 1.0
            self._tf_broadcaster.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = TrilaterationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
