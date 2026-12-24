"""Run only on sourced ROS Jazzy. Tests mock and fail-closed adapters; never drives."""
import os
import time
from pathlib import Path

# Require explicit isolation before import/init. No hardware topics or goals.
if os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
    raise SystemExit('Set ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST for isolated smoke')

import rclpy
from rclpy.action import ActionClient, ActionServer
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from nav2_msgs.action import NavigateToPose
from rc_interfaces.msg import TargetMap, TargetRelative, MissionStatus, MotionPermit
from rc_interfaces.srv import ComputeApproach, ObserveLocal
from rc_vision.webcam_node import WebcamNode
from rc_vision.oakd_node import OakdNode
from rc_navigation.navigation_node import NavigationTemplate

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
    share = Path(get_package_share_directory('rc_vision'))
    webcam_config = share / 'config' / 'webcam_params.yaml'
    oakd_config = share / 'config' / 'oakd_params.yaml'
    assert webcam_config.is_file() and oakd_config.is_file()
    # The map USB/YOLO node is intentionally not started by contract smoke.
    assert not (share / 'config' / 'webcam_local_params.yaml').exists(), 'Use a clean overlay'
    assert not (share / 'config' / 'homography.npy').exists(), 'Use a clean overlay'
    assert not (share / 'config' / 'vision_params.yaml').exists(), 'Use a clean overlay'
    rclpy.init(args=['--ros-args', '--params-file', str(webcam_config),
                     '--params-file', str(oakd_config),
                     '-p', 'image_topic:=/rc_car/fake/test/image'])
    executor = SingleThreadedExecutor()
    nodes = []
    mock_servers = []
    try:
        for cls in (WebcamNode, OakdNode, NavigationTemplate):
            node = cls()
            nodes.append(node)
            executor.add_node(node)
        webcam_weights = nodes[0].get_parameter('model_weights').value
        assert webcam_weights == 'weights/webcam/yolo8n_best.pt'
        assert (share / webcam_weights).is_file(), 'External webcam weights not installed'
        assert nodes[0].get_parameter('device').value == 'cpu'
        assert nodes[0].get_parameter('conf_threshold').value == 0.8
        assert nodes[1].get_parameter('model_weights').value == ''
        assert nodes[1].get_parameter('conf_threshold').value == -1.0
        assert nodes[1].get_parameter('aligned_depth_topic').value == ''
        tester = Node('isolated_contract_tester')
        nodes.append(tester)
        executor.add_node(tester)
        messages = {}
        qos = QoSProfile(depth=5)
        subs = [
            tester.create_subscription(TargetMap, '/rc_car/fake/global_goal',
                                       lambda m: messages.update(global_goal=m), qos),
        ]
        image_pub = tester.create_publisher(Image, '/rc_car/fake/test/image', qos_profile_sensor_data)
        wait(executor, lambda: image_pub.get_subscription_count() >= 2, 'image subscribers')
        image = Image()
        image.header.stamp = tester.get_clock().now().to_msg()
        image.header.frame_id = 'fake_camera'
        # Template intentionally does not consume image pixels or use real sensors.
        deadline = time.monotonic() + 8
        while (not messages or nodes[1].latest_rgb_stamp is None) and time.monotonic() < deadline:
            image_pub.publish(image)
            executor.spin_once(timeout_sec=.1)
        assert 'global_goal' in messages and nodes[1].latest_rgb_stamp is not None
        assert not messages['global_goal'].detected and not messages['global_goal'].position_valid
        assert messages['global_goal'].header.frame_id == 'map'
        assert messages['global_goal'].header.stamp == image.header.stamp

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
            msg.motion_id = 'mock-global'
            pub.publish(msg)
            wait(executor, lambda: 'msg' in out, name+' roundtrip')
            assert out['msg'].mission_id == 'mock-A'
            assert out['msg'].motion_id == 'mock-global'
            tester.destroy_subscription(sub)
            tester.destroy_publisher(pub)

        client = tester.create_client(ComputeApproach, '/rc_car/fake/navigation/compute_approach')
        wait(executor, client.service_is_ready, 'approach service ready')
        response = get_future(executor, client.call_async(ComputeApproach.Request()), 'approach result')
        assert not response.success and response.error_code == 'UNIMPLEMENTED'

        local = tester.create_client(ObserveLocal, '/rc_car/fake/vision/observe_local')
        wait(executor, local.service_is_ready, 'observe service ready')
        for phase in ('ACQUIRE', 'VERIFY'):
            request = ObserveLocal.Request()
            request.mission_id = 'mock-A'
            request.phase = phase
            request.not_before = image.header.stamp
            response = get_future(executor, local.call_async(request), 'observe '+phase)
            assert not response.success and response.error_code == 'UNIMPLEMENTED'
            assert response.mission_id == request.mission_id and response.phase == phase
            assert not response.target.detected and not response.target.distance_valid
            assert response.target.header.frame_id == 'base_link'
            assert response.target.header.stamp == image.header.stamp

        bad = ObserveLocal.Request()
        rejected = get_future(executor, local.call_async(bad), 'invalid observe request')
        assert not rejected.success and rejected.error_code == 'INVALID_INPUT'
        stale = ObserveLocal.Request()
        stale.mission_id = 'mock-A'
        stale.phase = 'ACQUIRE'
        stale.not_before.sec = image.header.stamp.sec + 1
        stale_response = get_future(executor, local.call_async(stale), 'stale observe request')
        assert not stale_response.success and stale_response.error_code == 'STALE_DATA'

        # Positive service roundtrips on separate mock endpoints (no sensor/geometry evidence).
        def local_mock(request, response):
            response.mission_id = request.mission_id
            response.phase = request.phase
            response.success = True
            response.target.header.frame_id = 'base_link'
            response.target.header.stamp = request.not_before
            response.target.detected = response.target.distance_valid = True
            response.target.confidence = .9
            response.target.distance_m = .5
            return response

        def approach_mock(request, response):
            response.success = True
            response.approach_pose.header = request.robot_pose.header
            response.approach_pose.pose.orientation.w = 1.
            response.message = request.phase
            return response

        tester.create_service(ObserveLocal, '/rc_car/fake/test/observe', local_mock)
        tester.create_service(ComputeApproach, '/rc_car/fake/test/approach', approach_mock)
        mock_local = tester.create_client(ObserveLocal, '/rc_car/fake/test/observe')
        mock_plan = tester.create_client(ComputeApproach, '/rc_car/fake/test/approach')
        wait(executor, mock_local.service_is_ready, 'mock observe ready')
        wait(executor, mock_plan.service_is_ready, 'mock approach ready')
        for phase in ('ACQUIRE', 'VERIFY'):
            request = ObserveLocal.Request()
            request.mission_id = 'mock-A'
            request.phase = phase
            request.not_before = image.header.stamp
            response = get_future(executor, mock_local.call_async(request), 'mock '+phase)
            assert response.success and response.phase == phase and response.target.distance_valid
        for phase in ('GLOBAL', 'PRECISE'):
            request = ComputeApproach.Request()
            request.mission_id = 'mock-A'
            request.phase = phase
            request.robot_pose.header.frame_id = 'map'
            response = get_future(executor, mock_plan.call_async(request), 'mock '+phase)
            assert response.success and response.message == phase
            assert response.approach_pose.header.frame_id == 'map'

        # Positive transport only: sequential standard Nav2 mock goals, not hardware.
        def nav_mock(handle):
            handle.succeed()
            return NavigateToPose.Result()

        path = '/rc_car/fake/test/nav'
        server = ActionServer(tester, NavigateToPose, path, execute_callback=nav_mock)
        mock_servers.append(server)
        nav = ActionClient(tester, NavigateToPose, path)
        wait(executor, nav.server_is_ready, 'mock action ready')
        from action_msgs.msg import GoalStatus
        for stage in ('GLOBAL', 'PRECISE'):
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.pose.orientation.w = 1.0
            handle = get_future(executor, nav.send_goal_async(goal), stage+' mock goal')
            assert handle.accepted
            result = get_future(executor, handle.get_result_async(), stage+' mock result')
            assert result.status == GoalStatus.STATUS_SUCCEEDED
        nav.destroy()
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
