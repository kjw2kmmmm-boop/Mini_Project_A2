"""Read-only DDS publisher discovery; no motion and no publication."""
import argparse
import time

TOPIC = '/rc_car/global_goal'
TYPE = 'rc_interfaces/msg/TargetMap'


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
        print(f'PASS: {args.source} webcam publisher graph; not a freshness or safety test')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
