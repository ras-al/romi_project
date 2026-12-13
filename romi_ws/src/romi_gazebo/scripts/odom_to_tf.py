#!/usr/bin/env python3
"""
odom_to_tf.py
─────────────
Broadcasts the odom -> base_link transform from /model/romi/odometry.

* Frame ids always come from parameters (robust to empty bridge fields).
* The transform is stamped with the odometry message's own timestamp
  (Gazebo sim time at the physics step). Camera and lidar messages are
  stamped with the same sim clock, so TF lookups at a sensor stamp
  interpolate cleanly. Stamping with get_clock().now() (the bridged /clock,
  which lags the physics) made TF lag the sensors and caused thousands of
  "extrapolation into the future" failures in data_recorder.py.
  Set use_message_stamp:=false to restore the old behaviour.
"""

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


class OdomToTfBroadcaster(Node):
    def __init__(self):
        super().__init__('odom_to_tf_broadcaster')

        self.declare_parameter('odom_topic',         '/model/romi/odometry')
        self.declare_parameter('parent_frame_id',    'odom')
        self.declare_parameter('child_frame_id',     'base_link')
        self.declare_parameter('use_message_stamp',  True)
        # Only used when use_message_stamp is false
        self.declare_parameter('stamp_lookahead_ms', 1)

        odom_topic           = self.get_parameter('odom_topic').value
        self.parent_frame_id = self.get_parameter('parent_frame_id').value
        self.child_frame_id  = self.get_parameter('child_frame_id').value
        self.use_msg_stamp   = self.get_parameter('use_message_stamp').value
        lookahead_ms         = self.get_parameter('stamp_lookahead_ms').value
        self._lookahead      = Duration(nanoseconds=lookahead_ms * 1_000_000)
        self._last_stamp     = None

        self.subscription = self.create_subscription(
            Odometry, odom_topic, self.odom_callback, 10)
        self.broadcaster  = TransformBroadcaster(self)

        mode = 'message stamp' if self.use_msg_stamp else f'now + {lookahead_ms} ms'
        self.get_logger().info(
            f'odom→TF: {self.parent_frame_id} → {self.child_frame_id}  ({mode})')

    def odom_callback(self, msg: Odometry) -> None:
        stamp = msg.header.stamp
        if not self.use_msg_stamp or (stamp.sec == 0 and stamp.nanosec == 0):
            stamp = (self.get_clock().now() + self._lookahead).to_msg()

        # Skip exact duplicate stamps (tf2 warns about TF_REPEATED_DATA)
        key = (stamp.sec, stamp.nanosec)
        if key == self._last_stamp:
            return
        self._last_stamp = key

        t = TransformStamped()
        t.header.stamp    = stamp
        t.header.frame_id = self.parent_frame_id
        t.child_frame_id  = self.child_frame_id

        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = 0.0   # differential drive → z always 0
        t.transform.rotation = msg.pose.pose.orientation

        self.broadcaster.sendTransform(t)


def main() -> None:
    rclpy.init()
    node = OdomToTfBroadcaster()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
