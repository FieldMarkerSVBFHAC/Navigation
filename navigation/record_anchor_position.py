"""One-shot utility: record an anchor's map-frame position by standing the
rover exactly at that anchor and reading back wherever SLAM currently
thinks it is.

This is how you fill in anchor_x / anchor_y in config/uwb_anchors.yaml
without needing a tape measure and a shared coordinate system worked out
by hand - whatever frame RTAB-Map's map happens to be in, the anchor
position gets recorded in that same frame automatically.

Usage (with rtabmap_slam running, and the rover physically at anchor X):
    ros2 run navigation record_anchor_position --anchor-id 42

Appends/updates the anchor's entry in recorded_anchors.yaml (in the
current working directory) - copy the printed values into
config/uwb_anchors.yaml's anchor_node_ids/anchor_x/anchor_y by hand.
"""
import argparse
import sys

import rclpy
import yaml
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--anchor-id', type=int, required=True)
    parser.add_argument('--map-frame', default='map')
    parser.add_argument('--base-frame', default='base_link')
    parser.add_argument('--output', default='recorded_anchors.yaml')
    parsed, remaining = parser.parse_known_args(args if args is not None else sys.argv[1:])

    rclpy.init(args=remaining)
    node = Node('record_anchor_position')
    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)

    node.get_logger().info(
        f'Waiting for {parsed.map_frame} -> {parsed.base_frame} transform '
        '(make sure rtabmap_slam is running and has localized)...'
    )

    transform = None
    deadline = node.get_clock().now().nanoseconds + int(10e9)
    while rclpy.ok() and node.get_clock().now().nanoseconds < deadline:
        rclpy.spin_once(node, timeout_sec=0.5)
        try:
            transform = tf_buffer.lookup_transform(parsed.map_frame, parsed.base_frame, rclpy.time.Time())
            break
        except Exception:
            continue

    if transform is None:
        node.get_logger().error('Timed out waiting for the transform - is SLAM running and localized?')
        node.destroy_node()
        rclpy.shutdown()
        return 1

    x = transform.transform.translation.x
    y = transform.transform.translation.y
    node.get_logger().info(f'Anchor {parsed.anchor_id}: x={x:.3f} y={y:.3f} (frame: {parsed.map_frame})')

    try:
        with open(parsed.output) as f:
            data = yaml.safe_load(f) or {}
    except FileNotFoundError:
        data = {}

    data[parsed.anchor_id] = {'x': round(x, 3), 'y': round(y, 3)}
    with open(parsed.output, 'w') as f:
        yaml.safe_dump(data, f)

    node.get_logger().info(
        f'Recorded to {parsed.output}. Copy anchor {parsed.anchor_id}\'s x/y into '
        'config/uwb_anchors.yaml\'s anchor_node_ids/anchor_x/anchor_y (in matching order).'
    )

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
