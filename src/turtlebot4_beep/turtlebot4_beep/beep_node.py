import rclpy
from rclpy.node import Node
from irobot_create_msgs.msg import AudioNoteVector, AudioNote
from builtin_interfaces.msg import Duration


class BeepNode(Node):
    def __init__(self):
        super().__init__('beep_node')

        # 기존 기본값 유지; 실물 로봇의 네임스페이스에 맞게 파라미터 지정.
        self.declare_parameter('audio_topic', '/robot2/cmd_audio')
        topic_name = self.get_parameter('audio_topic').value
        self.publisher_ = self.create_publisher(AudioNoteVector, topic_name, 10)

        # 1.2초 길이의 소리가 끊기지 않도록 2.0초(0.5Hz) 주기로 타이머 설정
        self.timer_period = 2.0
        self.timer = self.create_timer(self.timer_period, self.timer_callback)
        self.get_logger().info(f'BeepNode started! Publishing to {topic_name} every {self.timer_period}s')

    def create_note(self, freq: int, sec: int, nanosec: int) -> AudioNote:
        note = AudioNote()
        note.frequency = freq
        note.max_runtime = Duration(sec=sec, nanosec=nanosec)
        return note

    def timer_callback(self):
        msg = AudioNoteVector()
        msg.header.frame_id = ''
        msg.append = False

        # 880Hz(높은음)와 440Hz(낮은음)를 0.3초씩 번갈아 재생 (삐-뽀-삐-뽀)
        msg.notes = [
            self.create_note(880, 0, 300000000),
            self.create_note(440, 0, 300000000),
            self.create_note(880, 0, 300000000),
            self.create_note(440, 0, 300000000),
        ]

        self.publisher_.publish(msg)
        self.get_logger().info('Published beep sequence (880Hz - 440Hz - 880Hz - 440Hz)')


def main(args=None):
    rclpy.init(args=args)
    node = BeepNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down BeepNode...')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()