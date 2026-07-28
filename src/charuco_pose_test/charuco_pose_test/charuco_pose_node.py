#!/usr/bin/env python3
"""Official OpenCV CharucoDetector ROS 2 pose test.

Required OpenCV:
    opencv-contrib-python-headless==4.13.0.92
or another recent build exposing:
    cv2.aruco.CharucoBoard
    cv2.aruco.CharucoDetector
    CharucoBoard.setLegacyPattern
    CharucoBoard.matchImagePoints

This node intentionally uses a newly generated OpenCV-native board:
    11 x 8 squares
    15 mm square length
    11 mm marker length
    DICT_4X4_50
    legacy_pattern=False

Detection:
    CharucoDetector.detectBoard()

Pose:
    CharucoBoard.matchImagePoints()
    cv2.solvePnP()
    cv2.solvePnPRefineLM()

No cv_bridge is used.
"""

from __future__ import annotations

import math
from typing import Optional, Tuple

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float64, Int32
from tf2_ros import TransformBroadcaster


def rotation_matrix_to_quaternion(
    matrix: np.ndarray,
) -> Tuple[float, float, float, float]:
    m = np.asarray(matrix, dtype=np.float64)
    trace = float(np.trace(m))

    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        qw = 0.25 * s
        qx = (m[2, 1] - m[1, 2]) / s
        qy = (m[0, 2] - m[2, 0]) / s
        qz = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(
            max(1.0 + m[0, 0] - m[1, 1] - m[2, 2], 0.0)
        ) * 2.0
        qw = (m[2, 1] - m[1, 2]) / s
        qx = 0.25 * s
        qy = (m[0, 1] + m[1, 0]) / s
        qz = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(
            max(1.0 + m[1, 1] - m[0, 0] - m[2, 2], 0.0)
        ) * 2.0
        qw = (m[0, 2] - m[2, 0]) / s
        qx = (m[0, 1] + m[1, 0]) / s
        qy = 0.25 * s
        qz = (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(
            max(1.0 + m[2, 2] - m[0, 0] - m[1, 1], 0.0)
        ) * 2.0
        qw = (m[1, 0] - m[0, 1]) / s
        qx = (m[0, 2] + m[2, 0]) / s
        qy = (m[1, 2] + m[2, 1]) / s
        qz = 0.25 * s

    quaternion = np.array([qx, qy, qz, qw], dtype=np.float64)
    norm = float(np.linalg.norm(quaternion))
    if not np.isfinite(norm) or norm < 1e-12:
        raise ValueError("Invalid rotation matrix")
    quaternion /= norm

    return tuple(float(value) for value in quaternion)


class OfficialCharucoPoseNode(Node):
    def __init__(self) -> None:
        super().__init__("charuco_pose_test")

        self.declare_parameter(
            "image_topic",
            "/arm_camera/color/image_raw",
        )
        self.declare_parameter(
            "camera_info_topic",
            "/arm_camera/color/camera_info",
        )
        self.declare_parameter(
            "annotated_topic",
            "/charuco/annotated",
        )
        self.declare_parameter(
            "pose_topic",
            "/charuco/pose",
        )
        self.declare_parameter(
            "reprojection_error_topic",
            "/charuco/reprojection_error_px",
        )
        self.declare_parameter(
            "max_point_error_topic",
            "/charuco/max_point_error_px",
        )
        self.declare_parameter(
            "charuco_corner_count_topic",
            "/charuco/corner_count",
        )
        self.declare_parameter(
            "marker_count_topic",
            "/charuco/marker_count",
        )

        self.declare_parameter("marker_frame", "handeye_marker")
        self.declare_parameter("publish_tf", True)

        # Optional local OpenCV window. This requires the non-headless
        # opencv-contrib-python wheel and an available desktop display.
        self.declare_parameter("show_window", False)
        self.declare_parameter(
            "window_name",
            "Official OpenCV ChArUco",
        )

        self.declare_parameter("squares_x", 11)
        self.declare_parameter("squares_y", 8)
        self.declare_parameter("square_length_m", 0.015)
        self.declare_parameter("marker_length_m", 0.011)
        self.declare_parameter("legacy_pattern", False)

        self.declare_parameter("min_charuco_corners", 8)
        self.declare_parameter("min_adjacent_markers", 2)
        self.declare_parameter("try_refine_markers", True)
        self.declare_parameter("refine_pose_lm", True)
        self.declare_parameter("axis_length_m", 0.05)

        self.declare_parameter("max_publish_rms_px", 2.0)
        self.declare_parameter("abnormal_error_threshold_px", 1.0)
        self.declare_parameter("max_annotated_abnormal_points", 15)

        self.image_topic = str(self.get_parameter("image_topic").value)
        self.camera_info_topic = str(
            self.get_parameter("camera_info_topic").value
        )
        self.annotated_topic = str(
            self.get_parameter("annotated_topic").value
        )
        self.pose_topic = str(self.get_parameter("pose_topic").value)
        self.reprojection_error_topic = str(
            self.get_parameter("reprojection_error_topic").value
        )
        self.max_point_error_topic = str(
            self.get_parameter("max_point_error_topic").value
        )
        self.charuco_corner_count_topic = str(
            self.get_parameter("charuco_corner_count_topic").value
        )
        self.marker_count_topic = str(
            self.get_parameter("marker_count_topic").value
        )

        self.marker_frame = str(self.get_parameter("marker_frame").value)
        self.publish_tf = bool(self.get_parameter("publish_tf").value)
        self.show_window = bool(
            self.get_parameter("show_window").value
        )
        self.window_name = str(
            self.get_parameter("window_name").value
        )
        self._window_error_logged = False

        self.squares_x = int(self.get_parameter("squares_x").value)
        self.squares_y = int(self.get_parameter("squares_y").value)
        self.square_length_m = float(
            self.get_parameter("square_length_m").value
        )
        self.marker_length_m = float(
            self.get_parameter("marker_length_m").value
        )
        self.legacy_pattern = bool(
            self.get_parameter("legacy_pattern").value
        )

        self.min_charuco_corners = max(
            4,
            int(self.get_parameter("min_charuco_corners").value),
        )
        self.min_adjacent_markers = max(
            1,
            int(self.get_parameter("min_adjacent_markers").value),
        )
        self.try_refine_markers = bool(
            self.get_parameter("try_refine_markers").value
        )
        self.refine_pose_lm = bool(
            self.get_parameter("refine_pose_lm").value
        )
        self.axis_length_m = max(
            0.001,
            float(self.get_parameter("axis_length_m").value),
        )
        self.max_publish_rms_px = max(
            0.1,
            float(self.get_parameter("max_publish_rms_px").value),
        )
        self.abnormal_error_threshold_px = max(
            0.1,
            float(
                self.get_parameter(
                    "abnormal_error_threshold_px"
                ).value
            ),
        )
        self.max_annotated_abnormal_points = max(
            0,
            int(
                self.get_parameter(
                    "max_annotated_abnormal_points"
                ).value
            ),
        )

        self._check_opencv_api()

        self.dictionary = cv2.aruco.getPredefinedDictionary(
            cv2.aruco.DICT_4X4_50
        )
        self.board = cv2.aruco.CharucoBoard(
            (self.squares_x, self.squares_y),
            self.square_length_m,
            self.marker_length_m,
            self.dictionary,
        )
        self.board.setLegacyPattern(self.legacy_pattern)

        # Marker-corner refinement remains NONE. CharucoDetector calculates
        # the chessboard intersections, which are the points used for pose.
        self.detector_parameters = cv2.aruco.DetectorParameters()
        self.detector_parameters.cornerRefinementMethod = (
            cv2.aruco.CORNER_REFINE_NONE
        )

        self.charuco_detector = None
        self.camera_matrix: Optional[np.ndarray] = None
        self.dist_coeffs: Optional[np.ndarray] = None
        self.camera_frame = ""
        self.first_image_logged = False

        self.tf_broadcaster = TransformBroadcaster(self)

        self.pose_pub = self.create_publisher(
            PoseStamped,
            self.pose_topic,
            10,
        )
        self.annotated_pub = self.create_publisher(
            Image,
            self.annotated_topic,
            10,
        )
        self.reprojection_pub = self.create_publisher(
            Float64,
            self.reprojection_error_topic,
            10,
        )
        self.max_point_error_pub = self.create_publisher(
            Float64,
            self.max_point_error_topic,
            10,
        )
        self.corner_count_pub = self.create_publisher(
            Int32,
            self.charuco_corner_count_topic,
            10,
        )
        self.marker_count_pub = self.create_publisher(
            Int32,
            self.marker_count_topic,
            10,
        )

        self.info_sub = self.create_subscription(
            CameraInfo,
            self.camera_info_topic,
            self.camera_info_callback,
            qos_profile_sensor_data,
        )
        self.image_sub = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            qos_profile_sensor_data,
        )

        self.get_logger().info(
            "Official CharucoDetector node started: "
            f"OpenCV={cv2.__version__}, "
            f"board={self.squares_x}x{self.squares_y}, "
            f"square={self.square_length_m:.6f}m, "
            f"marker={self.marker_length_m:.6f}m, "
            f"legacy={self.legacy_pattern}"
        )

    @staticmethod
    def _check_opencv_api() -> None:
        required = [
            hasattr(cv2, "aruco"),
            hasattr(cv2.aruco, "CharucoBoard"),
            hasattr(cv2.aruco, "CharucoDetector"),
            hasattr(cv2.aruco, "CharucoParameters"),
        ]
        if not all(required):
            raise RuntimeError(
                "A recent opencv-contrib-python build with "
                "CharucoDetector is required."
            )

    def camera_info_callback(self, msg: CameraInfo) -> None:
        camera_matrix = np.asarray(
            msg.k,
            dtype=np.float64,
        ).reshape(3, 3)
        dist_coeffs = np.asarray(
            msg.d,
            dtype=np.float64,
        ).reshape(-1, 1)

        if (
            camera_matrix[0, 0] <= 0.0
            or camera_matrix[1, 1] <= 0.0
            or not np.all(np.isfinite(camera_matrix))
        ):
            self.get_logger().error("Invalid CameraInfo")
            return

        changed = (
            self.camera_matrix is None
            or not np.array_equal(self.camera_matrix, camera_matrix)
            or self.dist_coeffs is None
            or not np.array_equal(self.dist_coeffs, dist_coeffs)
        )

        self.camera_matrix = np.ascontiguousarray(camera_matrix)
        self.dist_coeffs = np.ascontiguousarray(dist_coeffs)
        self.camera_frame = msg.header.frame_id

        if changed or self.charuco_detector is None:
            charuco_parameters = cv2.aruco.CharucoParameters()
            charuco_parameters.cameraMatrix = self.camera_matrix
            charuco_parameters.distCoeffs = self.dist_coeffs
            charuco_parameters.minMarkers = self.min_adjacent_markers
            charuco_parameters.tryRefineMarkers = self.try_refine_markers
            charuco_parameters.checkMarkers = True

            self.charuco_detector = cv2.aruco.CharucoDetector(
                self.board,
                charuco_parameters,
                self.detector_parameters,
            )

            self.get_logger().info(
                "CharucoDetector configured from CameraInfo: "
                f"frame={msg.header.frame_id}, "
                f"size={msg.width}x{msg.height}, "
                f"fx={camera_matrix[0,0]:.3f}, "
                f"fy={camera_matrix[1,1]:.3f}"
            )

    @staticmethod
    def image_message_to_bgr(msg: Image) -> np.ndarray:
        encoding = msg.encoding.lower()

        if encoding in ("bgr8", "rgb8"):
            channels = 3
        elif encoding in ("bgra8", "rgba8"):
            channels = 4
        elif encoding in ("mono8", "8uc1"):
            channels = 1
        else:
            raise ValueError(
                f"Unsupported image encoding: {msg.encoding}"
            )

        raw = np.frombuffer(msg.data, dtype=np.uint8)
        expected_bytes = int(msg.height) * int(msg.step)
        if raw.size < expected_bytes:
            raise ValueError("Image buffer too small")

        rows = raw[:expected_bytes].reshape(
            int(msg.height),
            int(msg.step),
        )
        pixel_bytes = int(msg.width) * channels
        packed = rows[:, :pixel_bytes].reshape(
            int(msg.height),
            int(msg.width),
            channels,
        )

        if channels == 1:
            return cv2.cvtColor(packed, cv2.COLOR_GRAY2BGR)
        if encoding == "rgb8":
            return cv2.cvtColor(packed, cv2.COLOR_RGB2BGR)
        if encoding == "rgba8":
            return cv2.cvtColor(packed, cv2.COLOR_RGBA2BGR)
        if encoding == "bgra8":
            return cv2.cvtColor(packed, cv2.COLOR_BGRA2BGR)

        return np.ascontiguousarray(packed)

    @staticmethod
    def bgr_to_image_message(
        image: np.ndarray,
        source_header,
    ) -> Image:
        image = np.ascontiguousarray(image)
        output = Image()
        output.header = source_header
        output.height = int(image.shape[0])
        output.width = int(image.shape[1])
        output.encoding = "bgr8"
        output.is_bigendian = 0
        output.step = int(image.shape[1] * 3)
        output.data = image.tobytes()
        return output

    @staticmethod
    def rms(errors: np.ndarray) -> float:
        values = np.asarray(errors, dtype=np.float64).reshape(-1)
        if values.size == 0:
            return float("nan")
        return float(np.sqrt(np.mean(np.square(values))))

    def estimate_pose(
        self,
        charuco_corners: np.ndarray,
        charuco_ids: np.ndarray,
    ):
        object_points, image_points = self.board.matchImagePoints(
            charuco_corners,
            charuco_ids,
        )

        object_points = np.ascontiguousarray(
            np.asarray(object_points, dtype=np.float32).reshape(-1, 3)
        )
        image_points = np.ascontiguousarray(
            np.asarray(image_points, dtype=np.float32).reshape(-1, 2)
        )

        if len(object_points) < self.min_charuco_corners:
            return None

        success, rvec, tvec = cv2.solvePnP(
            object_points,
            image_points,
            self.camera_matrix,
            self.dist_coeffs,
            flags=cv2.SOLVEPNP_ITERATIVE,
        )
        if not success:
            return None

        rvec = np.asarray(rvec, dtype=np.float64).reshape(3, 1)
        tvec = np.asarray(tvec, dtype=np.float64).reshape(3, 1)

        if self.refine_pose_lm and hasattr(cv2, "solvePnPRefineLM"):
            rvec, tvec = cv2.solvePnPRefineLM(
                object_points,
                image_points,
                self.camera_matrix,
                self.dist_coeffs,
                rvec,
                tvec,
            )
            rvec = np.asarray(rvec, dtype=np.float64).reshape(3, 1)
            tvec = np.asarray(tvec, dtype=np.float64).reshape(3, 1)

        if not np.all(np.isfinite(tvec)) or float(tvec[2, 0]) <= 0.0:
            return None

        projected, _ = cv2.projectPoints(
            object_points,
            rvec,
            tvec,
            self.camera_matrix,
            self.dist_coeffs,
        )
        projected = np.asarray(projected, dtype=np.float64).reshape(-1, 2)
        observed = np.asarray(image_points, dtype=np.float64).reshape(-1, 2)

        errors = np.linalg.norm(projected - observed, axis=1)

        return {
            "object_points": object_points,
            "image_points": image_points,
            "rvec": rvec,
            "tvec": tvec,
            "projected": projected,
            "errors": errors,
            "rms": self.rms(errors),
            "max_error": float(np.max(errors)),
        }

    def publish_pose_and_tf(
        self,
        msg: Image,
        rvec: np.ndarray,
        tvec: np.ndarray,
    ) -> Tuple[float, float, float, float, float, float, float]:
        rotation, _ = cv2.Rodrigues(rvec)
        qx, qy, qz, qw = rotation_matrix_to_quaternion(rotation)

        tx, ty, tz = [float(value) for value in tvec.reshape(3)]
        parent_frame = msg.header.frame_id or self.camera_frame

        pose = PoseStamped()
        pose.header = msg.header
        pose.header.frame_id = parent_frame
        pose.pose.position.x = tx
        pose.pose.position.y = ty
        pose.pose.position.z = tz
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        self.pose_pub.publish(pose)

        if self.publish_tf:
            transform = TransformStamped()
            transform.header = pose.header
            transform.child_frame_id = self.marker_frame
            transform.transform.translation.x = tx
            transform.transform.translation.y = ty
            transform.transform.translation.z = tz
            transform.transform.rotation.x = qx
            transform.transform.rotation.y = qy
            transform.transform.rotation.z = qz
            transform.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(transform)

        return tx, ty, tz, qx, qy, qz, qw

    def draw_residuals(
        self,
        image: np.ndarray,
        observed: np.ndarray,
        projected: np.ndarray,
        errors: np.ndarray,
    ) -> int:
        abnormal = np.flatnonzero(
            errors > self.abnormal_error_threshold_px
        )

        for index in abnormal:
            actual = tuple(np.rint(observed[index]).astype(int))
            predicted = tuple(np.rint(projected[index]).astype(int))
            cv2.circle(image, actual, 6, (0, 0, 255), 2, cv2.LINE_AA)
            cv2.line(
                image,
                actual,
                predicted,
                (0, 0, 255),
                1,
                cv2.LINE_AA,
            )
            cv2.drawMarker(
                image,
                predicted,
                (0, 255, 255),
                markerType=cv2.MARKER_TILTED_CROSS,
                markerSize=8,
                thickness=1,
                line_type=cv2.LINE_AA,
            )

        worst = sorted(
            abnormal.tolist(),
            key=lambda index: float(errors[index]),
            reverse=True,
        )[: self.max_annotated_abnormal_points]

        for index in worst:
            point = tuple(np.rint(observed[index]).astype(int))
            cv2.putText(
                image,
                f"C{index}:{errors[index]:.1f}px",
                (point[0] + 5, point[1] - 5),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.38,
                (0, 0, 255),
                1,
                cv2.LINE_AA,
            )

        return int(len(abnormal))

    def image_callback(self, msg: Image) -> None:
        if self.charuco_detector is None:
            self.get_logger().warning(
                "Waiting for CameraInfo",
                throttle_duration_sec=5.0,
            )
            return

        try:
            image = self.image_message_to_bgr(msg)
            gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            annotated = image.copy()

            (
                charuco_corners,
                charuco_ids,
                marker_corners,
                marker_ids,
            ) = self.charuco_detector.detectBoard(gray)

            marker_count = (
                0 if marker_ids is None else int(len(marker_ids))
            )
            corner_count = (
                0 if charuco_ids is None else int(len(charuco_ids))
            )
            self.marker_count_pub.publish(Int32(data=marker_count))
            self.corner_count_pub.publish(Int32(data=corner_count))

            if marker_ids is not None and marker_count > 0:
                cv2.aruco.drawDetectedMarkers(
                    annotated,
                    marker_corners,
                    marker_ids,
                )

            if charuco_ids is not None and corner_count > 0:
                cv2.aruco.drawDetectedCornersCharuco(
                    annotated,
                    charuco_corners,
                    charuco_ids,
                )

            lines = [
                f"markers={marker_count} charuco_corners={corner_count}"
            ]
            status_color = (0, 165, 255)

            if (
                charuco_ids is not None
                and corner_count >= self.min_charuco_corners
            ):
                result = self.estimate_pose(
                    charuco_corners,
                    charuco_ids,
                )

                if result is not None:
                    abnormal_count = self.draw_residuals(
                        annotated,
                        result["image_points"],
                        result["projected"],
                        result["errors"],
                    )

                    self.reprojection_pub.publish(
                        Float64(data=result["rms"])
                    )
                    self.max_point_error_pub.publish(
                        Float64(data=result["max_error"])
                    )

                    cv2.drawFrameAxes(
                        annotated,
                        self.camera_matrix,
                        self.dist_coeffs,
                        result["rvec"],
                        result["tvec"],
                        self.axis_length_m,
                        3,
                    )

                    if result["rms"] <= self.max_publish_rms_px:
                        tx, ty, tz, qx, qy, qz, qw = (
                            self.publish_pose_and_tf(
                                msg,
                                result["rvec"],
                                result["tvec"],
                            )
                        )
                        lines = [
                            (
                                f"POSE OK C={corner_count} "
                                f"RMS={result['rms']:.3f}px "
                                f"MAX={result['max_error']:.3f}px"
                            ),
                            (
                                f"ABNORMAL={abnormal_count} "
                                f"thr={self.abnormal_error_threshold_px:.1f}px"
                            ),
                            f"t[m]=({tx:+.4f}, {ty:+.4f}, {tz:+.4f})",
                            (
                                f"q=({qx:+.3f}, {qy:+.3f}, "
                                f"{qz:+.3f}, {qw:+.3f})"
                            ),
                        ]
                        status_color = (0, 220, 0)
                    else:
                        lines = [
                            (
                                f"POSE REJECTED C={corner_count} "
                                f"RMS={result['rms']:.3f}px "
                                f"> {self.max_publish_rms_px:.1f}px"
                            ),
                            f"MAX={result['max_error']:.3f}px",
                        ]
                        status_color = (0, 0, 255)

            y_positions = [28, 55, 82, 109]
            font_scales = [0.62, 0.54, 0.52, 0.49]

            for index, line in enumerate(lines[:4]):
                cv2.putText(
                    annotated,
                    line,
                    (15, y_positions[index]),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    font_scales[index],
                    status_color if index == 0 else (255, 255, 255),
                    2,
                    cv2.LINE_AA,
                )

            self.annotated_pub.publish(
                self.bgr_to_image_message(
                    annotated,
                    msg.header,
                )
            )

            if self.show_window:
                try:
                    cv2.imshow(self.window_name, annotated)
                    key = cv2.waitKey(1) & 0xFF
                    if key in (27, ord("q")):
                        self.show_window = False
                        cv2.destroyWindow(self.window_name)
                        self.get_logger().info(
                            "OpenCV display window closed"
                        )
                except cv2.error as exc:
                    # Headless OpenCV has no HighGUI backend. Keep the
                    # detector running and disable only the local window.
                    if not self._window_error_logged:
                        self.get_logger().error(
                            "show_window=true, but OpenCV GUI is unavailable. "
                            "Install opencv-contrib-python (non-headless), "
                            "or view /charuco/annotated with rqt_image_view "
                            f"from a clean ROS terminal. Details: {exc}"
                        )
                        self._window_error_logged = True
                    self.show_window = False

        except Exception as exc:
            self.get_logger().error(
                f"Processing failed: {type(exc).__name__}: {exc}",
                throttle_duration_sec=1.0,
            )


    def destroy_node(self):
        try:
            cv2.destroyAllWindows()
            cv2.waitKey(1)
        except cv2.error:
            pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OfficialCharucoPoseNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
