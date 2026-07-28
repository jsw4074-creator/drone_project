import sys

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


MODE_COMMAND_TOPIC = '/mode_command'
VALID_COMMANDS = {'m1', 'm2', 'stop'}


class ModeCommander(Node):
    """터미널 입력 또는 실행 인자로 m1/m2/stop 명령을 발행한다."""

    def __init__(self):
        super().__init__('mode_commander')
        self.publisher = self.create_publisher(String, MODE_COMMAND_TOPIC, 10)

    def send(self, command):
        command = command.strip().lower()
        if command not in VALID_COMMANDS:
            raise ValueError('명령은 m1, m2, stop 중 하나여야 합니다.')

        msg = String()
        msg.data = command
        self.publisher.publish(msg)
        self.get_logger().warning(f'모드 명령 발행: {command}')


def main(args=None):
    rclpy.init(args=args)
    node = ModeCommander()

    try:
        cli_args = [arg.lower() for arg in sys.argv[1:] if not arg.startswith('--')]

        if cli_args and cli_args[0] in VALID_COMMANDS:
            node.send(cli_args[0])
            rclpy.spin_once(node, timeout_sec=0.2)
            return

        print('명령 입력: m1=TAKEOFF+MODE1, m2=MODE2+MODE4, stop=중지')
        while rclpy.ok():
            try:
                command = input('mode> ').strip().lower()
            except EOFError:
                break

            if not command:
                continue

            try:
                node.send(command)
                rclpy.spin_once(node, timeout_sec=0.1)
            except ValueError as exc:
                print(exc)

    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
