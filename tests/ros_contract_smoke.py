"""Run only on sourced ROS Jazzy. Tests mock and fail-closed adapters; never drives."""
import os
import time

# Require explicit isolation before import/init. No hardware topics or goals.
if os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
    raise SystemExit('Set ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST for isolated smoke')

import rclpy
from rclpy.action import ActionClient, ActionServer
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from nav2_msgs.action import NavigateToPose
from rc_interfaces.msg import TargetMap, TargetRelative, MissionStatus, MotionPermit
from rc_interfaces.srv import ComputeApproach
from rc_interfaces.action import FollowTarget
from rc_vision.webcam_node import WebcamNode
from rc_vision.oakd_node import OakdNode
from rc_navigation.navigation_node import NavigationTemplate
from rc_navigation.follower_node import FollowerTemplate

def wait(executor, predicate, label, seconds=8.0):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if predicate():
            return
        executor.spin_once(timeout_sec=.05)
    raise AssertionError(f'Timeout: {label}')

def get_future(executor, future, label):
    wait(executor, future.done, label)
    return future.result()

def main():
    rclpy.init(args=['--ros-args', '-p', 'image_topic:=/rc_car/fake/test/image'])
    executor = SingleThreadedExecutor()
    nodes = []
    mock_servers = []
    try:
        for cls in (WebcamNode, OakdNode, NavigationTemplate, FollowerTemplate):
            node = cls()
            nodes.append(node)
            executor.add_node(node)
        tester = Node('isolated_contract_tester')
        nodes.append(tester)
        executor.add_node(tester)
        messages = {}
        qos = QoSProfile(depth=5)
        subs = [
            tester.create_subscription(TargetMap, '/rc_car/fake/global_goal',
                                       lambda m: messages.update(global_goal=m), qos),
            tester.create_subscription(TargetRelative, '/rc_car/fake/local_target',
                                       lambda m: messages.update(local_target=m), qos),
        ]
        image_pub = tester.create_publisher(Image, '/rc_car/fake/test/image', qos_profile_sensor_data)
        wait(executor, lambda: image_pub.get_subscription_count() >= 2, 'image subscribers')
        image = Image()
        image.header.stamp = tester.get_clock().now().to_msg()
        image.header.frame_id = 'fake_camera'
        # Template intentionally does not consume image pixels or use real sensors.
        deadline = time.monotonic() + 8
        while len(messages) < 2 and time.monotonic() < deadline:
            image_pub.publish(image)
            executor.spin_once(timeout_sec=.1)
        assert len(messages) == 2, 'fake image observation did not reach both templates'
        assert not messages['global_goal'].detected and not messages['global_goal'].position_valid
        assert not messages['local_target'].detected and not messages['local_target'].distance_valid
        assert messages['global_goal'].header.frame_id == 'map'
        assert messages['local_target'].header.frame_id == 'base_link'
        assert messages['global_goal'].header.stamp == image.header.stamp
        assert messages['local_target'].header.stamp == image.header.stamp

        # Actual new ROS message types roundtrip (mock only).
        for typ, name in ((MissionStatus, 'status'), (MotionPermit, 'permit')):
            out = {}
            topic = '/rc_car/fake/test/' + name
            sub = tester.create_subscription(typ, topic, lambda m: out.update(msg=m), qos)
            pub = tester.create_publisher(typ, topic, qos)
            wait(executor, lambda: pub.get_subscription_count() >= 1, name+' subscription')
            msg = typ()
            msg.header.stamp = tester.get_clock().now().to_msg()
            msg.mission_id = 'mock-A'
            pub.publish(msg)
            wait(executor, lambda: 'msg' in out, name+' roundtrip')
            assert out['msg'].mission_id == 'mock-A'
            tester.destroy_subscription(sub)
            tester.destroy_publisher(pub)

        client = tester.create_client(ComputeApproach, '/rc_car/fake/navigation/compute_approach')
        wait(executor, client.service_is_ready, 'approach service ready')
        response = get_future(executor, client.call_async(ComputeApproach.Request()), 'approach result')
        assert not response.success and response.error_code == 'UNIMPLEMENTED'

        action = ActionClient(tester, FollowTarget, '/rc_car/fake/follow_target')
        wait(executor, action.server_is_ready, 'follower action ready')
        goal = FollowTarget.Goal()
        goal.mission_id = 'mock-A'
        goal.target_distance_m = .5
        handle = get_future(executor, action.send_goal_async(goal), 'follower template rejection')
        assert not handle.accepted
        action.destroy()

        # Positive Action transport with a synthetic provider in test namespace only.
        def follow_mock(handle):
            feedback = FollowTarget.Feedback()
            feedback.target_detected = True
            feedback.distance_valid = True
            feedback.current_distance_m = .5
            feedback.tracking_state = 'FINISHING'
            handle.publish_feedback(feedback)
            result = FollowTarget.Result()
            result.success = True
            result.final_distance_valid = True
            result.final_distance_m = .5
            result.message = 'MOCK ONLY; no real stop evidence'
            handle.succeed()
            return result

        def nav_mock(handle):
            handle.succeed()
            return NavigateToPose.Result()

        for typ, path, callback, request in (
            (FollowTarget, '/rc_car/fake/test/follow', follow_mock, goal),
            (NavigateToPose, '/rc_car/fake/test/nav', nav_mock, NavigateToPose.Goal()),
        ):
            server = ActionServer(tester, typ, path, execute_callback=callback)
            mock_servers.append(server)
            client = ActionClient(tester, typ, path)
            wait(executor, client.server_is_ready, 'mock action ready '+path)
            handle = get_future(executor, client.send_goal_async(request), 'mock goal '+path)
            assert handle.accepted
            result = get_future(executor, handle.get_result_async(), 'mock result '+path)
            from action_msgs.msg import GoalStatus
            assert result.status == GoalStatus.STATUS_SUCCEEDED
            if typ is FollowTarget:
                assert result.result.success and result.result.final_distance_valid
            client.destroy()
        print('PASS: isolated ROS Topic, Service, Action transport, fail-closed templates and mock result')
        print('No Nav2 hardware server, real sensor, velocity output or physical stop tested')
    finally:
        for server in mock_servers:
            server.destroy()
        for node in reversed(nodes):
            executor.remove_node(node)
            node.destroy_node()
        executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
