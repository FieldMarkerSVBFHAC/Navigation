"""Cycles range requests to each configured UWB anchor, publishes distances.

Reads this rover's own PulsON P440 module over serial (uwb_rcm.RcmClient -
GET_CONFIG verified live on hardware, RANGE_REQUEST not yet tested against
a real second anchor - see uwb_rcm.py). Publishes std_msgs/Float32 (meters)
on 'uwb/range/<anchor_node_id>' for each anchor in anchor_node_ids, one
request per timer tick, round-robin (the module handles one range exchange
at a time).
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32

import serial

from .uwb_rcm import RcmClient


class UwbRangingNode(Node):

    def __init__(self):
        super().__init__('uwb_ranging_node')

        self.declare_parameter('serial_port', '/dev/ttyACM1')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('anchor_node_ids', [0])
        self.declare_parameter('poll_rate_hz', 5.0)

        anchor_ids = self.get_parameter('anchor_node_ids').value
        self._anchor_ids = [a for a in anchor_ids if a != 0]
        if not self._anchor_ids:
            self.get_logger().warn(
                'anchor_node_ids is empty/placeholder - fill in the other 2 '
                'anchors\' node IDs in config/uwb_anchors.yaml. This node '
                'will idle until then.'
            )

        port = self.get_parameter('serial_port').value
        baud = self.get_parameter('baud_rate').value
        self._client = RcmClient(serial.Serial(port, baud, timeout=0.3))

        my_config = self._client.get_config()
        if my_config:
            self.get_logger().info(f'Local UWB module node_id={my_config["node_id"]}')
        else:
            self.get_logger().error(f'No response from local UWB module on {port}')

        self._publishers = {
            anchor_id: self.create_publisher(Float32, f'uwb/range/{anchor_id}', 10)
            for anchor_id in self._anchor_ids
        }

        self._next_anchor_index = 0
        period = 1.0 / self.get_parameter('poll_rate_hz').value
        self.create_timer(period, self._poll_next_anchor)

    def _poll_next_anchor(self):
        if not self._anchor_ids:
            return

        anchor_id = self._anchor_ids[self._next_anchor_index]
        self._next_anchor_index = (self._next_anchor_index + 1) % len(self._anchor_ids)

        range_m = self._client.range_to(anchor_id)
        if range_m is None:
            self.get_logger().debug(f'No range response from anchor {anchor_id}')
            return

        msg = Float32()
        msg.data = range_m
        self._publishers[anchor_id].publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = UwbRangingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
