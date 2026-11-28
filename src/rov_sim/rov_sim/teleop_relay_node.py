"""High-level ROS 2 teleop relay: Twist/arm/mode -> ArduSub MAVLink.

This is intentionally "dumb": it forwards normalized stick-style commands,
arm/disarm requests, and flight-mode changes to ArduSub over MAVLink and
does nothing else. ArduSub's own flight code (Sub.cpp pilot input handling,
AP_Motors6DOF mixer, EKF/AHRS) converts these into actual thruster PWM.
No control law, no mixing, and no EKF logic belongs in this node.

Mapping (matches ArduSub's MANUAL_CONTROL handling for Sub frames):
  Twist.linear.x  -> MANUAL_CONTROL.x  (forward/back,    -1000..1000)
  Twist.linear.y  -> MANUAL_CONTROL.y  (lateral,         -1000..1000)
  Twist.linear.z  -> MANUAL_CONTROL.z  (throttle/vertical, 0..1000, 500=neutral)
  Twist.angular.z -> MANUAL_CONTROL.r  (yaw rate,        -1000..1000)

Input Twist fields are expected normalized to [-1, 1] (linear.z also
[-1, 1], remapped internally to the 0..1000 range MANUAL_CONTROL uses).
"""
import socket

from pymavlink import mavutil

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String

# ArduSub custom mode numbers (from ArduPilot ArduSub/mode.h)
ARDUSUB_MODES = {
    'STABILIZE': 0,
    'ACRO': 1,
    'ALT_HOLD': 2,
    'DEPTH_HOLD': 2,
    'AUTO': 3,
    'GUIDED': 4,
    'CIRCLE': 7,
    'SURFACE': 9,
    'POSHOLD': 16,
    'MANUAL': 19,
}


def _clamp(value, lo, hi):
    return max(lo, min(hi, value))


class TeleopRelayNode(Node):
    """Relays /catfish/cmd_vel, /catfish/arm, and /catfish/mode to ArduSub."""

    def __init__(self):
        super().__init__('teleop_relay_node')

        self.declare_parameter('cmd_vel_topic', '/catfish/cmd_vel')
        self.declare_parameter('arm_topic', '/catfish/arm')
        self.declare_parameter('mode_topic', '/catfish/mode')
        self.declare_parameter('mavlink_connection', 'tcp:127.0.0.1:5762')
        self.declare_parameter('target_system', 1)
        self.declare_parameter('target_component', 1)
        self.declare_parameter('command_timeout_sec', 0.5)

        self._target_system = int(self.get_parameter('target_system').value)
        self._target_component = int(self.get_parameter('target_component').value)
        self._conn_str = self.get_parameter('mavlink_connection').value
        self._mav = None
        self._last_connect_attempt_ns = 0

        self._last_cmd_time = self.get_clock().now()
        timeout = float(self.get_parameter('command_timeout_sec').value)
        self._timeout_ns = int(timeout * 1e9)

        self._sub = self.create_subscription(
            Twist, self.get_parameter('cmd_vel_topic').value, self._cmd_vel_cb, 10)
        self._arm_sub = self.create_subscription(
            Bool, self.get_parameter('arm_topic').value, self._arm_cb, 10)
        self._mode_sub = self.create_subscription(
            String, self.get_parameter('mode_topic').value, self._mode_cb, 10)

        # Send at a steady rate so ArduSub's RC-input-loss failsafe doesn't
        # trip between teleop updates, and so a stale command safely decays.
        self._timer = self.create_timer(0.05, self._send_manual_control)

        self._x = 0
        self._y = 0
        self._z = 500
        self._r = 0

        self._ensure_connected()
        self.get_logger().info(
            f"Teleop relay ready: cmd_vel={self.get_parameter('cmd_vel_topic').value}, "
            f"arm={self.get_parameter('arm_topic').value}, "
            f"mode={self.get_parameter('mode_topic').value}")

    def _ensure_connected(self) -> bool:
        if self._mav is not None:
            return True
        now_ns = self.get_clock().now().nanoseconds
        if now_ns - self._last_connect_attempt_ns < 2_000_000_000:
            return False
        self._last_connect_attempt_ns = now_ns
        try:
            if self._conn_str.startswith('tcp:'):
                # Probe TCP port non-blockingly so pymavlink doesn't sleep inside its constructor.
                host, port_str = self._conn_str[4:].split(':', 1)
                with socket.create_connection((host, int(port_str)), timeout=0.05):
                    pass
            self.get_logger().info(f'Connecting to ArduSub over MAVLink: {self._conn_str}')
            self._mav = mavutil.mavlink_connection(self._conn_str, source_system=255)
            self.get_logger().info(f'MAVLink connected: {self._conn_str}')
            return True
        except OSError as exc:
            self.get_logger().warn(
                f'Waiting for ArduSub MAVLink on {self._conn_str}: {exc}',
                throttle_duration_sec=5.0)
            self._mav = None
            return False

    def _reset_connection(self, exc: Exception):
        self.get_logger().warn(f'MAVLink error ({exc}); reconnecting...', throttle_duration_sec=2.0)
        if self._mav is not None:
            try:
                self._mav.close()
            except Exception:
                pass
        self._mav = None

    def _cmd_vel_cb(self, msg: Twist):
        self._x = int(_clamp(msg.linear.x, -1.0, 1.0) * 1000)
        self._y = int(_clamp(msg.linear.y, -1.0, 1.0) * 1000)
        self._z = int(500 + _clamp(msg.linear.z, -1.0, 1.0) * 500)
        self._r = int(_clamp(msg.angular.z, -1.0, 1.0) * 1000)
        self._last_cmd_time = self.get_clock().now()

    def _arm_cb(self, msg: Bool):
        if not self._ensure_connected():
            return
        arm_val = 1.0 if msg.data else 0.0
        try:
            self._mav.mav.command_long_send(
                self._target_system,
                self._target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0,
                arm_val, 0, 0, 0, 0, 0, 0)
            self.get_logger().info(f"Sent {'ARM' if msg.data else 'DISARM'} command to ArduSub")
        except OSError as exc:
            self._reset_connection(exc)

    def _mode_cb(self, msg: String):
        mode_name = msg.data.strip().upper()
        if mode_name not in ARDUSUB_MODES:
            self.get_logger().warn(
                f"Unknown ArduSub mode '{msg.data}'. Valid: {', '.join(ARDUSUB_MODES)}")
            return
        if not self._ensure_connected():
            return
        mode_id = ARDUSUB_MODES[mode_name]
        try:
            self._mav.mav.set_mode_send(
                self._target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                mode_id)
            self.get_logger().info(f'Sent mode change to {mode_name} (custom_mode={mode_id})')
        except OSError as exc:
            self._reset_connection(exc)

    def _drain_mavlink(self):
        """Drain incoming telemetry so TCP buffers don't back up, logging status."""
        if self._mav is None:
            return
        while True:
            msg = self._mav.recv_match(blocking=False)
            if msg is None:
                break
            mtype = msg.get_type()
            if mtype == 'STATUSTEXT':
                self.get_logger().info(f'[ArduSub] {msg.text}')
            elif mtype == 'COMMAND_ACK':
                self.get_logger().info(
                    f'[ArduSub ACK] cmd={msg.command} result={msg.result}')

    def _send_manual_control(self):
        if not self._ensure_connected():
            return
        age_ns = (self.get_clock().now() - self._last_cmd_time).nanoseconds
        if age_ns > self._timeout_ns:
            # Command is stale -- fail safe to neutral rather than keep
            # driving the last received stick position indefinitely.
            x, y, z, r = 0, 0, 500, 0
        else:
            x, y, z, r = self._x, self._y, self._z, self._r

        try:
            self._drain_mavlink()
            self._mav.mav.manual_control_send(
                self._target_system, x, y, z, r, 0)
        except OSError as exc:
            self._reset_connection(exc)


def main(args=None):
    rclpy.init(args=args)
    node = TeleopRelayNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
