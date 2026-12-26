#!/usr/bin/env python3
"""Isolated transport test of TargetMap. No real topic, service, action or motion."""
import os
import time
import sys


def main():
    if (os.environ.get('ROS_DOMAIN_ID') != '91'
            or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'
            or any(os.environ.get(k) for k in ('ROS_DISCOVERY_SERVER', 'ROS_STATIC_PEERS',
                                               'FASTDDS_DEFAULT_PROFILES_FILE',
                                               'FASTRTPS_DEFAULT_PROFILES_FILE'))):
        raise RuntimeError('Use isolated Domain 91 / LOCALHOST with no DDS server/static/custom profile.')
    import rclpy
    from rc_interfaces.msg import TargetMap
    rclpy.init()
    node = rclpy.create_node('v3_targetmap_transport_test')
    received = []
    try:
        topic = '/rc_car/test/targetmap_transport'
        pub = node.create_publisher(TargetMap, topic, 5)
        sub = node.create_subscription(TargetMap, topic, received.append, 10)
        msg = TargetMap()
        msg.header.frame_id = 'map'
        msg.detected = False
        msg.position_valid = False
        end = time.monotonic() + 8
        while not received and time.monotonic() < end:
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.2)
        assert received and received[-1].header.frame_id == 'map'
        assert not received[-1].detected and not received[-1].position_valid
        print('PASS: isolated V3 TargetMap ROS transport (no real topic or motion)')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
