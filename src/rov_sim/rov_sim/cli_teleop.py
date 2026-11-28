"""Interactive CLI keyboard teleop for Catfish v1.2 ROV."""
import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String

HELP_TEXT = """
Catfish v1.2 CLI Teleop
-----------------------
Movement (latches until 'x' / Space or another key):
  w / s       : surge forward / backward
  a / d       : sway left / right
  r / f       : heave up / down
  q / e       : yaw left / right
  x or Space  : stop (neutral all axes)

Vehicle & gain:
  1 / 0 : arm / disarm thrusters
  m     : MANUAL mode
  h     : ALT_HOLD (depth hold) mode
  b     : STABILIZE mode
  + / - : increase / decrease thrust scale (10%..100%)
  Ctrl-C or Esc : quit
"""


class CliTeleopNode(Node):
    """Publishes Twist, arm, and mode commands from terminal keypresses."""

    def __init__(self):
        super().__init__('cli_teleop_node')
        self.declare_parameter('cmd_vel_topic', '/catfish/cmd_vel')
        self.declare_parameter('arm_topic', '/catfish/arm')
        self.declare_parameter('mode_topic', '/catfish/mode')

        self._cmd_pub = self.create_publisher(
            Twist, self.get_parameter('cmd_vel_topic').value, 10)
        self._arm_pub = self.create_publisher(
            Bool, self.get_parameter('arm_topic').value, 10)
        self._mode_pub = self.create_publisher(
            String, self.get_parameter('mode_topic').value, 10)

        self.scale = 0.8
        self.vx = 0.0
        self.vy = 0.0
        self.vz = 0.0
        self.wz = 0.0

    def publish_cmd(self):
        msg = Twist()
        msg.linear.x = self.vx * self.scale
        msg.linear.y = self.vy * self.scale
        msg.linear.z = self.vz * self.scale
        msg.angular.z = self.wz * self.scale
        self._cmd_pub.publish(msg)

    def publish_arm(self, armed: bool):
        self._arm_pub.publish(Bool(data=armed))

    def publish_mode(self, mode: str):
        self._mode_pub.publish(String(data=mode))


def _read_key(timeout_sec: float = 0.05) -> str:
    rlist, _, _ = select.select([sys.stdin], [], [], timeout_sec)
    if rlist:
        return sys.stdin.read(1)
    return ''


def main(args=None):
    rclpy.init(args=args)
    node = CliTeleopNode()

    if not sys.stdin.isatty():
        node.get_logger().error('cli_teleop requires an interactive TTY terminal.')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        return

    old_settings = termios.tcgetattr(sys.stdin)
    print(HELP_TEXT, flush=True)
    print(f'Thrust scale: {int(node.scale * 100)}%', flush=True)

    motion_keys = {
        'w': (1.0, 0.0, 0.0, 0.0),
        's': (-1.0, 0.0, 0.0, 0.0),
        'a': (0.0, -1.0, 0.0, 0.0),
        'd': (0.0, 1.0, 0.0, 0.0),
        'r': (0.0, 0.0, 1.0, 0.0),
        'f': (0.0, 0.0, -1.0, 0.0),
        'q': (0.0, 0.0, 0.0, -1.0),
        'e': (0.0, 0.0, 0.0, 1.0),
        'x': (0.0, 0.0, 0.0, 0.0),
        ' ': (0.0, 0.0, 0.0, 0.0),
    }

    last_pub = 0.0
    try:
        tty.setraw(sys.stdin.fileno())
        while rclpy.ok():
            now = time.monotonic()
            # Republish active motion command at 10 Hz so teleop_relay_node's
            # 0.5s safety watchdog keeps driving until 'x' / Space is pressed.
            if (node.vx or node.vy or node.vz or node.wz) and (now - last_pub >= 0.1):
                node.publish_cmd()
                last_pub = now

            key = _read_key(0.05)
            if not key:
                continue
            if key in ('\x03', '\x1b'):  # Ctrl-C or Esc
                break
            ch = key.lower()
            if ch in motion_keys:
                node.vx, node.vy, node.vz, node.wz = motion_keys[ch]
                node.publish_cmd()
                last_pub = time.monotonic()
                sys.stdout.write(
                    f'\r[cmd] surge={node.vx*node.scale:+.2f} '
                    f'sway={node.vy*node.scale:+.2f} '
                    f'heave={node.vz*node.scale:+.2f} '
                    f'yaw={node.wz*node.scale:+.2f}   \n\r')
            elif ch == '1':
                node.publish_arm(True)
                sys.stdout.write('\r[arm] ARM requested\n\r')
            elif ch == '0':
                node.publish_arm(False)
                sys.stdout.write('\r[arm] DISARM requested\n\r')
            elif ch == 'm':
                node.publish_mode('MANUAL')
                sys.stdout.write('\r[mode] MANUAL\n\r')
            elif ch == 'h':
                node.publish_mode('ALT_HOLD')
                sys.stdout.write('\r[mode] ALT_HOLD\n\r')
            elif ch == 'b':
                node.publish_mode('STABILIZE')
                sys.stdout.write('\r[mode] STABILIZE\n\r')
            elif key in ('+', '='):
                node.scale = min(1.0, round(node.scale + 0.1, 2))
                sys.stdout.write(f'\r[scale] {int(node.scale * 100)}%\n\r')
            elif key in ('-', '_'):
                node.scale = max(0.1, round(node.scale - 0.1, 2))
                sys.stdout.write(f'\r[scale] {int(node.scale * 100)}%\n\r')
            sys.stdout.flush()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.vx = node.vy = node.vz = node.wz = 0.0
        node.publish_cmd()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        print('\nExiting cli_teleop.')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
