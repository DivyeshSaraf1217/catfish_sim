"""ArduSub SITL (--model JSON) <-> Stonefish physics bridge.

This node is a pure protocol translator. It owns NO control logic, NO
filtering, and NO motor mixing -- ArduSub's own EKF and AP_Motors6DOF
mixer do all of that. This node only:

  1. Forwards Stonefish's ground-truth IMU + odometry to ArduSub over its
     JSON-SITL UDP protocol (the "physics backend" ArduSub expects when
     run with `--model JSON`).
  2. Decodes the raw PWM servo packet ArduSub sends back and republishes
     it as normalized thruster setpoints on the topic Stonefish's vehicle
     definition subscribes to.

Wire protocol reverse-engineered directly from ArduPilot source:
  - libraries/SITL/SIM_JSON.h / .cpp        (packet formats, keytable)
  - libraries/AP_HAL_SITL/SITL_cmdline.cpp  (default ports: ArduSub listens
    for sensor JSON on 9003 and sends servo output on 9002, add
    10*instance for multi-vehicle)
"""
import json
import socket
import struct

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray

# servo_packet_16 (ArduSub -> bridge): 2x uint16 + uint32 + 16x uint16, LE.
SERVO_PACKET_FORMAT = '<HHI16H'
SERVO_PACKET_SIZE = struct.calcsize(SERVO_PACKET_FORMAT)
SERVO_PACKET_MAGIC = 18458


def quat_rotate_vector(w, x, y, z, v):
    """Rotate vector v (3-tuple) from body frame to world frame by quaternion (w,x,y,z)."""
    vx, vy, vz = v
    # t = 2 * cross(q.xyz, v)
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    # v' = v + w*t + cross(q.xyz, t)
    rx = vx + w * tx + (y * tz - z * ty)
    ry = vy + w * ty + (z * tx - x * tz)
    rz = vz + w * tz + (x * ty - y * tx)
    return rx, ry, rz


class ArduSubBridgeNode(Node):
    """Relays Stonefish physics truth <-> ArduSub SITL JSON backend over UDP."""

    def __init__(self):
        super().__init__('ardusub_bridge_node')

        self.declare_parameter('ardusub_ip', '127.0.0.1')
        self.declare_parameter('ardusub_sensor_port', 9003)   # we SEND sensor JSON here
        self.declare_parameter('bridge_listen_port', 9002)    # we RECEIVE servo PWM here
        self.declare_parameter('sensor_send_rate_hz', 100.0)
        self.declare_parameter('imu_topic', '/catfish/imu')
        self.declare_parameter('odometry_topic', '/catfish/odometry')
        self.declare_parameter('thruster_setpoint_topic', '/catfish/thruster_setpoints')
        self.declare_parameter('num_thrusters', 7)
        # Index (0-based) into ArduSub's 16-channel servo output where
        # Motor1 lands. Default assumes the stock SERVO1_FUNCTION..
        # SERVO7_FUNCTION = Motor1..Motor7 assignment. If your ArduSub
        # params remap motor outputs to different SERVOx channels, change
        # this (or make it non-contiguous by editing _motor_channel_index).
        self.declare_parameter('thruster_channel_base', 0)
        self.declare_parameter('pwm_min', 1100)
        self.declare_parameter('pwm_trim', 1500)
        self.declare_parameter('pwm_max', 1900)

        self._ardusub_ip = self.get_parameter('ardusub_ip').value
        self._sensor_port = int(self.get_parameter('ardusub_sensor_port').value)
        self._listen_port = int(self.get_parameter('bridge_listen_port').value)
        self._num_thrusters = int(self.get_parameter('num_thrusters').value)
        self._channel_base = int(self.get_parameter('thruster_channel_base').value)
        self._pwm_min = float(self.get_parameter('pwm_min').value)
        self._pwm_trim = float(self.get_parameter('pwm_trim').value)
        self._pwm_max = float(self.get_parameter('pwm_max').value)

        # Latest cached truth state from Stonefish.
        self._gyro = (0.0, 0.0, 0.0)
        self._accel_body = (0.0, 0.0, 0.0)
        self._position_ned = (0.0, 0.0, 0.0)
        self._quat_wxyz = (1.0, 0.0, 0.0, 0.0)
        self._velocity_body = (0.0, 0.0, 0.0)
        self._have_imu = False
        self._have_odom = False
        self._start_time = self.get_clock().now()
        self._frame_count = 0
        # SIM_JSON binds an ephemeral UDP port and sends servo packets to
        # bridge_listen_port (9002), then blocks on recv() on that same
        # ephemeral socket. Reply directly to the sender (ip, port).
        self._ardusub_addr = None

        # Single UDP socket bound to bridge_listen_port (9002) for both
        # receiving ArduSub's servo packets and replying with sensor JSON.
        self._recv_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._recv_sock.setblocking(False)
        self._recv_sock.bind(('0.0.0.0', self._listen_port))

        self._imu_sub = self.create_subscription(
            Imu, self.get_parameter('imu_topic').value, self._imu_cb, 10)
        self._odom_sub = self.create_subscription(
            Odometry, self.get_parameter('odometry_topic').value, self._odom_cb, 10)
        self._thruster_pub = self.create_publisher(
            Float64MultiArray, self.get_parameter('thruster_setpoint_topic').value, 10)

        rate_hz = float(self.get_parameter('sensor_send_rate_hz').value)
        self._send_timer = self.create_timer(1.0 / rate_hz, self._send_sensor_frame)
        self._recv_timer = self.create_timer(0.005, self._poll_servo_packets)

        self.get_logger().info(
            f'ArduSub JSON bridge: listening for servo output on '
            f'0.0.0.0:{self._listen_port}, will reply to ArduSub source port')

    def _imu_cb(self, msg: Imu):
        self._gyro = (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z)
        self._accel_body = (
            msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z)
        self._have_imu = True

    def _odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        self._position_ned = (p.x, p.y, p.z)
        o = msg.pose.pose.orientation
        self._quat_wxyz = (o.w, o.x, o.y, o.z)
        v = msg.twist.twist.linear
        self._velocity_body = (v.x, v.y, v.z)
        self._have_odom = True

    def _send_sensor_frame(self):
        if not (self._have_imu and self._have_odom) or self._ardusub_addr is None:
            # Wait until Stonefish has produced a sample and ArduSub has sent
            # its first servo packet so we know its ephemeral UDP port.
            return

        w, x, y, z = self._quat_wxyz
        velocity_ned = quat_rotate_vector(w, x, y, z, self._velocity_body)

        now_s = (self.get_clock().now() - self._start_time).nanoseconds * 1e-9
        packet = {
            'timestamp': now_s,
            'imu': {
                'gyro': list(self._gyro),
                'accel_body': list(self._accel_body),
            },
            'position': list(self._position_ned),
            'quaternion': [w, x, y, z],
            'velocity': list(velocity_ned),
            'no_lockstep': True,
        }
        line = (json.dumps(packet) + '\n').encode('ascii')
        try:
            self._recv_sock.sendto(line, self._ardusub_addr)
        except OSError as e:
            self.get_logger().warn(f'Failed to send sensor frame to ArduSub: {e}', throttle_duration_sec=5.0)

    def _poll_servo_packets(self):
        try:
            while True:
                data, addr = self._recv_sock.recvfrom(4096)
                if addr != self._ardusub_addr:
                    self._ardusub_addr = addr
                    self.get_logger().info(
                        f'Detected ArduSub JSON-SITL peer at {addr[0]}:{addr[1]}')
                self._handle_servo_packet(data)
        except BlockingIOError:
            pass
        except OSError as e:
            self.get_logger().warn(f'Servo socket read error: {e}', throttle_duration_sec=5.0)

    def _handle_servo_packet(self, data: bytes):
        if len(data) != SERVO_PACKET_SIZE:
            self.get_logger().warn(
                f'Dropping servo packet of unexpected size {len(data)} '
                f'(expected {SERVO_PACKET_SIZE})', throttle_duration_sec=5.0)
            return

        fields = struct.unpack(SERVO_PACKET_FORMAT, data)
        magic, frame_rate, frame_count, *pwm = fields
        if magic != SERVO_PACKET_MAGIC:
            self.get_logger().warn(
                f'Dropping servo packet with bad magic {magic} '
                f'(expected {SERVO_PACKET_MAGIC})', throttle_duration_sec=5.0)
            return

        setpoints = []
        for i in range(self._num_thrusters):
            ch = self._channel_base + i
            pwm_us = float(pwm[ch]) if ch < len(pwm) else 0.0
            setpoints.append(self._pwm_to_setpoint(pwm_us))

        msg = Float64MultiArray()
        msg.data = setpoints
        self._thruster_pub.publish(msg)

    def _pwm_to_setpoint(self, pwm_us: float) -> float:
        if pwm_us <= 0.0:
            return 0.0
        half_range = (self._pwm_max - self._pwm_min) / 2.0
        if half_range <= 0.0:
            return 0.0
        setpoint = (pwm_us - self._pwm_trim) / half_range
        return max(-1.0, min(1.0, setpoint))


def main(args=None):
    rclpy.init(args=args)
    node = ArduSubBridgeNode()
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
