#!/usr/bin/env python3
"""Bridge JAKA TCP pose data to ROS 2 TF.

Read-only commands used:
- get_curr_user_id
- get_curr_tool_id
- get_actual_tcp_pos

Expected controller state for the supplied configuration:
- current user frame ID = 0  -> robot base frame
- current tool frame ID = 0  -> flange-center TCP

JAKA pose format:
    [X_mm, Y_mm, Z_mm, Rx_deg, Ry_deg, Rz_deg]

JAKA defines rotations about the fixed x, y, z axes in that order.
For column-vector rotation matrices:
    R = Rz(Rz) @ Ry(Ry) @ Rx(Rx)
"""

from __future__ import annotations

import json
import math
import socket
import time
from typing import Any, Optional

import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Float64
from tf2_ros import TransformBroadcaster


def jaka_fixed_xyz_to_quaternion(
    rx_deg: float,
    ry_deg: float,
    rz_deg: float,
) -> tuple[float, float, float, float]:
    """Convert JAKA fixed-axis x-y-z angles to quaternion x,y,z,w."""
    rx = math.radians(rx_deg)
    ry = math.radians(ry_deg)
    rz = math.radians(rz_deg)

    cx = math.cos(rx * 0.5)
    sx = math.sin(rx * 0.5)
    cy = math.cos(ry * 0.5)
    sy = math.sin(ry * 0.5)
    cz = math.cos(rz * 0.5)
    sz = math.sin(rz * 0.5)

    qw = cx * cy * cz + sx * sy * sz
    qx = sx * cy * cz - cx * sy * sz
    qy = cx * sy * cz + sx * cy * sz
    qz = cx * cy * sz - sx * sy * cz

    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError("Invalid quaternion computed from JAKA pose")

    return qx / norm, qy / norm, qz / norm, qw / norm


def midpoint_stamp(first: Time, second: Time) -> TimeMsg:
    """Return the midpoint of two ROS clock samples."""
    midpoint_ns = (first.nanoseconds + second.nanoseconds) // 2
    return Time(
        nanoseconds=midpoint_ns,
        clock_type=first.clock_type,
    ).to_msg()


class JakaTcpClient:
    """Persistent JSON-over-TCP client for JAKA port 10001."""

    def __init__(
        self,
        host: str,
        port: int,
        timeout_sec: float,
    ) -> None:
        self.host = host
        self.port = port
        self.timeout_sec = timeout_sec
        self.socket: Optional[socket.socket] = None
        self.rx_buffer = ""
        self.decoder = json.JSONDecoder()

    @property
    def connected(self) -> bool:
        return self.socket is not None

    def connect(self) -> None:
        self.close()
        sock = socket.create_connection(
            (self.host, self.port),
            timeout=self.timeout_sec,
        )
        sock.settimeout(self.timeout_sec)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.socket = sock
        self.rx_buffer = ""

    def close(self) -> None:
        if self.socket is not None:
            try:
                self.socket.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                self.socket.close()
            except OSError:
                pass
        self.socket = None
        self.rx_buffer = ""

    def query(self, command_name: str) -> dict[str, Any]:
        if self.socket is None:
            raise ConnectionError("JAKA TCP socket is not connected")

        payload = json.dumps(
            {"cmdName": command_name},
            separators=(",", ":"),
        ).encode("utf-8")
        self.socket.sendall(payload)

        response = self._receive_one_json()
        response_command = response.get("cmdName")
        if response_command != command_name:
            raise ValueError(
                f"Unexpected JAKA response: requested {command_name!r}, "
                f"received {response_command!r}"
            )

        error_code = response.get("errorCode")
        if str(error_code) != "0":
            raise RuntimeError(
                f"JAKA command {command_name!r} failed: "
                f"errorCode={error_code!r}, "
                f"errorMsg={response.get('errorMsg', '')!r}"
            )

        return response

    def _receive_one_json(self) -> dict[str, Any]:
        if self.socket is None:
            raise ConnectionError("JAKA TCP socket is not connected")

        while True:
            stripped = self.rx_buffer.lstrip()
            try:
                value, end_index = self.decoder.raw_decode(stripped)
                self.rx_buffer = stripped[end_index:]
                if not isinstance(value, dict):
                    raise ValueError("JAKA response is not a JSON object")
                return value
            except json.JSONDecodeError:
                chunk = self.socket.recv(4096)
                if not chunk:
                    raise ConnectionError(
                        "JAKA controller closed the TCP connection"
                    )
                self.rx_buffer += chunk.decode("utf-8", errors="strict")


class JakaTfBridge(Node):
    def __init__(self) -> None:
        super().__init__("jaka_tf_bridge")

        self.declare_parameter("robot_ip", "192.168.1.100")
        self.declare_parameter("robot_port", 10001)
        self.declare_parameter("base_frame", "jaka_base")
        self.declare_parameter("flange_frame", "jaka_flange")
        self.declare_parameter("pose_topic", "/jaka/flange_pose")
        self.declare_parameter("latency_topic", "/jaka/query_latency_ms")
        self.declare_parameter("publish_rate_hz", 10.0)
        self.declare_parameter("socket_timeout_sec", 0.30)
        self.declare_parameter("reconnect_interval_sec", 1.0)
        self.declare_parameter("frame_check_period_sec", 5.0)
        self.declare_parameter("required_user_id", 0)
        self.declare_parameter("required_tool_id", 0)

        self.robot_ip = str(self.get_parameter("robot_ip").value)
        self.robot_port = int(self.get_parameter("robot_port").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.flange_frame = str(self.get_parameter("flange_frame").value)
        self.pose_topic = str(self.get_parameter("pose_topic").value)
        self.latency_topic = str(self.get_parameter("latency_topic").value)
        self.publish_rate_hz = float(
            self.get_parameter("publish_rate_hz").value
        )
        self.socket_timeout_sec = float(
            self.get_parameter("socket_timeout_sec").value
        )
        self.reconnect_interval_sec = float(
            self.get_parameter("reconnect_interval_sec").value
        )
        self.frame_check_period_sec = float(
            self.get_parameter("frame_check_period_sec").value
        )
        self.required_user_id = int(
            self.get_parameter("required_user_id").value
        )
        self.required_tool_id = int(
            self.get_parameter("required_tool_id").value
        )

        if self.publish_rate_hz <= 0.0:
            raise ValueError("publish_rate_hz must be greater than zero")
        if self.socket_timeout_sec <= 0.0:
            raise ValueError("socket_timeout_sec must be greater than zero")

        self.client = JakaTcpClient(
            self.robot_ip,
            self.robot_port,
            self.socket_timeout_sec,
        )
        self.tf_broadcaster = TransformBroadcaster(self)
        self.pose_publisher = self.create_publisher(
            PoseStamped,
            self.pose_topic,
            10,
        )
        self.latency_publisher = self.create_publisher(
            Float64,
            self.latency_topic,
            10,
        )

        self.last_connect_attempt_monotonic = float("-inf")
        self.last_frame_check_monotonic = float("-inf")
        self.frames_valid = False
        self.success_count = 0

        self.timer = self.create_timer(
            1.0 / self.publish_rate_hz,
            self.timer_callback,
        )

        self.get_logger().info(
            "JAKA TF bridge configured: "
            f"{self.robot_ip}:{self.robot_port}, "
            f"{self.base_frame} -> {self.flange_frame}, "
            f"{self.publish_rate_hz:.1f} Hz"
        )
        self.get_logger().info(
            "Read-only commands only; no robot motion command is sent."
        )

    def connect_if_due(self) -> bool:
        if self.client.connected:
            return True

        now = time.monotonic()
        if (
            now - self.last_connect_attempt_monotonic
            < self.reconnect_interval_sec
        ):
            return False

        self.last_connect_attempt_monotonic = now
        try:
            self.client.connect()
            self.get_logger().info(
                f"Connected to JAKA controller "
                f"{self.robot_ip}:{self.robot_port}"
            )
            self.frames_valid = False
            self.last_frame_check_monotonic = float("-inf")
            return True
        except OSError as exc:
            self.get_logger().warning(
                f"Cannot connect to JAKA controller: {exc}"
            )
            self.client.close()
            return False

    @staticmethod
    def response_id(response: dict[str, Any]) -> int:
        value = response.get("id")
        if isinstance(value, bool):
            raise ValueError("JAKA frame ID is boolean, expected integer")
        return int(value)

    def verify_frame_ids(self) -> bool:
        user_response = self.client.query("get_curr_user_id")
        tool_response = self.client.query("get_curr_tool_id")

        user_id = self.response_id(user_response)
        tool_id = self.response_id(tool_response)

        if (
            user_id != self.required_user_id
            or tool_id != self.required_tool_id
        ):
            self.get_logger().error(
                "Frame configuration mismatch; TF publication is stopped. "
                f"Current user_id={user_id}, tool_id={tool_id}; "
                f"required user_id={self.required_user_id}, "
                f"tool_id={self.required_tool_id}."
            )
            self.frames_valid = False
            return False

        if not self.frames_valid:
            self.get_logger().info(
                "JAKA frame IDs verified: "
                f"user_id={user_id}, tool_id={tool_id}. "
                f"Publishing {self.base_frame} -> {self.flange_frame}."
            )

        self.frames_valid = True
        return True

    def timer_callback(self) -> None:
        if not self.connect_if_due():
            return

        try:
            now_monotonic = time.monotonic()
            if (
                now_monotonic - self.last_frame_check_monotonic
                >= self.frame_check_period_sec
            ):
                self.last_frame_check_monotonic = now_monotonic
                if not self.verify_frame_ids():
                    return

            send_time = self.get_clock().now()
            response = self.client.query("get_actual_tcp_pos")
            receive_time = self.get_clock().now()

            position = response.get("position")
            if not isinstance(position, list) or len(position) != 6:
                raise ValueError(
                    "get_actual_tcp_pos returned an invalid position field"
                )

            x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg = (
                float(value) for value in position
            )

            values = [x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg]
            if not all(math.isfinite(value) for value in values):
                raise ValueError("JAKA pose contains non-finite values")

            qx, qy, qz, qw = jaka_fixed_xyz_to_quaternion(
                rx_deg,
                ry_deg,
                rz_deg,
            )

            stamp = midpoint_stamp(send_time, receive_time)

            transform = TransformStamped()
            transform.header.stamp = stamp
            transform.header.frame_id = self.base_frame
            transform.child_frame_id = self.flange_frame
            transform.transform.translation.x = x_mm / 1000.0
            transform.transform.translation.y = y_mm / 1000.0
            transform.transform.translation.z = z_mm / 1000.0
            transform.transform.rotation.x = qx
            transform.transform.rotation.y = qy
            transform.transform.rotation.z = qz
            transform.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(transform)

            pose = PoseStamped()
            pose.header = transform.header
            pose.pose.position.x = transform.transform.translation.x
            pose.pose.position.y = transform.transform.translation.y
            pose.pose.position.z = transform.transform.translation.z
            pose.pose.orientation = transform.transform.rotation
            self.pose_publisher.publish(pose)

            latency_ms = (
                receive_time.nanoseconds - send_time.nanoseconds
            ) / 1_000_000.0
            self.latency_publisher.publish(Float64(data=float(latency_ms)))

            self.success_count += 1
            if self.success_count == 1:
                self.get_logger().info(
                    "First JAKA TF published successfully: "
                    f"t=({x_mm / 1000.0:+.4f}, "
                    f"{y_mm / 1000.0:+.4f}, "
                    f"{z_mm / 1000.0:+.4f}) m, "
                    f"query_latency={latency_ms:.2f} ms"
                )

        except (
            OSError,
            ConnectionError,
            TimeoutError,
            json.JSONDecodeError,
            UnicodeDecodeError,
            ValueError,
            RuntimeError,
        ) as exc:
            self.get_logger().warning(
                f"JAKA query failed; reconnecting: "
                f"{type(exc).__name__}: {exc}"
            )
            self.client.close()
            self.frames_valid = False

    def destroy_node(self):
        self.client.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = JakaTfBridge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
