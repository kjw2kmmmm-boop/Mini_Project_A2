"""Read-only DDS publisher discovery; no motion and no publication."""
import time

TOPIC = '/rc_vision/rc_car_point'
TYPE = 'geometry_msgs/msg/PointStamped'
START_TOPIC = '/rc_event/started'
START_TYPE = 'std_msgs/msg/String'
DUMMY_TOPIC = '/rc_vision/dummy_point'


def validate_endpoint(infos, topic, msg_type, durability):
    # 동일 토픽의 중복 발행을 거부하고 ROS 메시지 종류·QoS 계약을 검증한다.
    if len(infos) != 1:
        raise RuntimeError(f'{topic}: expected exactly one remote publisher, found {len(infos)}')
    info = infos[0]
    if (info.topic_type != msg_type or info.qos_profile.reliability.name != "RELIABLE"
            or info.qos_profile.durability.name != durability):
        raise RuntimeError(f'{topic}: expected {msg_type} RELIABLE/{durability}')


def validate_publishers(infos):
    validate_endpoint(infos, TOPIC, TYPE, 'VOLATILE')


def validate_start_publishers(infos):
    # ROI 출발 신호는 늦게 구독하는 Follower도 받을 수 있도록 TRANSIENT_LOCAL.
    validate_endpoint(infos, START_TOPIC, START_TYPE, 'TRANSIENT_LOCAL')


def validate_dummy_publishers(infos):
    validate_endpoint(infos, DUMMY_TOPIC, TYPE, 'VOLATILE')


def main():
    import rclpy
    # Allow Fast DDS discovery to settle; this remains a graph snapshot only.
    rclpy.init()
    node = rclpy.create_node('webcam_graph_preflight')
    try:
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        for topic, validate in ((TOPIC, validate_publishers),
                                (START_TOPIC, validate_start_publishers),
                                (DUMMY_TOPIC, validate_dummy_publishers)):
            infos = node.get_publishers_info_by_topic(topic)
            print(f'REMOTE PREFLIGHT: {topic} publishers={len(infos)}', flush=True)
            for info in infos:
                print(f'  {info.node_namespace}/{info.node_name}: {info.topic_type} '
                      f'{info.qos_profile.reliability.name}/{info.qos_profile.durability.name}', flush=True)
            validate(infos)
        print('PASS: remote webcam graph; not a host identity, freshness or safety test')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
