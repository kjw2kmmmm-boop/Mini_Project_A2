"""Read-only DDS publisher discovery; no motion and no publication."""
import argparse
import time

TOPIC = '/rc_vision/rc_car_point'
TYPE = 'geometry_msgs/msg/PointStamped'
START_TOPIC = '/rc_event/started'
START_TYPE = 'std_msgs/msg/String'


def validate_publishers(infos, source):
    if source == 'local':
        if infos:
            raise RuntimeError(f'{TOPIC}: existing publisher(s); stop them or select external')
        return
    if source != 'external':
        raise ValueError('unknown webcam source')
    if len(infos) != 1:
        raise RuntimeError(f'{TOPIC}: expected exactly one external publisher, found {len(infos)}')
    info = infos[0]
    if (info.topic_type != TYPE or info.qos_profile.reliability.name != "RELIABLE"
            or info.qos_profile.durability.name != "VOLATILE"):
        raise RuntimeError(f'{TOPIC}: external type or QoS mismatch')


def validate_start_publishers(infos):
    if len(infos) != 1:
        raise RuntimeError(f'{START_TOPIC}: expected exactly one ROI publisher, found {len(infos)}')
    info = infos[0]
    if (info.topic_type != START_TYPE or info.qos_profile.reliability.name != "RELIABLE"
            or info.qos_profile.durability.name != "TRANSIENT_LOCAL"):
        raise RuntimeError(f'{START_TOPIC}: expected String RELIABLE/TRANSIENT_LOCAL')


def main():
    import rclpy
    parser = argparse.ArgumentParser()
    parser.add_argument('source', choices=['local', 'external'])
    args = parser.parse_args()
    # Allow Fast DDS discovery to settle; this remains a graph snapshot only.
    rclpy.init()
    node = rclpy.create_node('webcam_graph_preflight')
    try:
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        infos = node.get_publishers_info_by_topic(TOPIC)
        print(f'AUTO PREFLIGHT: {TOPIC} publishers={len(infos)}', flush=True)
        for info in infos:
            print(f'  {info.node_namespace}/{info.node_name}: {info.topic_type} '
                  f'{info.qos_profile.reliability.name}/{info.qos_profile.durability.name}', flush=True)
        validate_publishers(infos, args.source)
        events = node.get_publishers_info_by_topic(START_TOPIC)
        print(f'AUTO PREFLIGHT: {START_TOPIC} publishers={len(events)}', flush=True)
        for info in events:
            print(f'  {info.node_namespace}/{info.node_name}: {info.topic_type} '
                  f'{info.qos_profile.reliability.name}/{info.qos_profile.durability.name}', flush=True)
        validate_start_publishers(events)
        print(f'PASS: {args.source} webcam publisher graph; not a freshness or safety test')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
