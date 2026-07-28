import csv
import math

import rclpy
from px4_msgs.msg import VehicleAttitude, VehicleLocalPosition, VehicleStatus
from std_msgs.msg import String
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)

import camera
import control
import vision
from config import (
    ARUCO_Z_ENABLE_HEIGHT_M,
    CONTROL_RATE,
    MODE1_ERROR_THRESHOLD,
    MODE1_TARGET_ALTITUDE,
    VIO_PUBLISH_RATE,
    VISION_RATE,
)
from coordinate import body_xy_to_ned, quaternion_to_euler
from vio_pub import VisionOdometryPublisher


VEHICLE_LOCAL_POSITION_TOPIC = '/fmu/out/vehicle_local_position'
VEHICLE_ATTITUDE_TOPIC = '/fmu/out/vehicle_attitude'
VEHICLE_STATUS_TOPIC = '/fmu/out/vehicle_status'
MODE_COMMAND_TOPIC = '/mode_command'

MISSION_IDLE = -1
MISSION_MODE1 = 0


class MainNode(Node):
    def __init__(self):
        super().__init__('flight_mission')

        self.table = {
            'aruco': self._load_aruco_table('line_table.csv'),
        }

        # PX4 local position
        self.x_hat = 0.0
        self.y_hat = 0.0
        self.z_hat = 0.0
        self.local_position_received = False
        self.ground_z = None

        # PX4 attitude
        self.current_roll = 0.0
        self.current_pitch = 0.0
        self.current_yaw = 0.0
        self.takeoff_yaw = None
        self.attitude_received = False

        # PX4 status
        self.vehicle_status = None

        # Vision result
        self.pattern = -1
        self.marker_id = -1
        self.vision_altitude = -1.0
        self.body_err_x = 0.0
        self.body_err_y = 0.0
        self.err_ned_x = 0.0
        self.err_ned_y = 0.0
        self.vision_valid = False

        # Mission state
        self.mission_state = MISSION_IDLE
        self.offboard_prestream_count = 0
        self.offboard_prestream_target = max(10, int(CONTROL_RATE))
        self.command_retry_counter = 0

        # MODE1 target
        self.mode1_target_x = 0.0
        self.mode1_target_y = 0.0
        self.mode1_target_z = 0.0
        self.mode1_target_initialized = False
        self.mode1_marker_id = -1
        self.mode1_error = float('inf')

        self.px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        volatile_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        control.init_cmd(self)
        self.vio = VisionOdometryPublisher(self)

        if not camera.init_cam(self):
            raise RuntimeError('카메라 초기화에 실패했습니다.')

        self.local_position_subscription = self.create_subscription(
            VehicleLocalPosition,
            VEHICLE_LOCAL_POSITION_TOPIC,
            self._local_position_callback,
            self.px4_qos,
        )

        self.attitude_subscription = self.create_subscription(
            VehicleAttitude,
            VEHICLE_ATTITUDE_TOPIC,
            self._attitude_callback,
            self.px4_qos,
        )

        self.status_subscription = self.create_subscription(
            VehicleStatus,
            VEHICLE_STATUS_TOPIC,
            self._status_callback,
            volatile_qos,
        )

        self.mode_command_subscription = self.create_subscription(
            String,
            MODE_COMMAND_TOPIC,
            self._mode_command_callback,
            10,
        )

        self.vision_timer = self.create_timer(
            1.0 / VISION_RATE,
            self._vision_callback,
        )

        self.vio_timer = self.create_timer(
            1.0 / VIO_PUBLISH_RATE,
            self.vio.publish,
        )

        self.control_timer = self.create_timer(
            1.0 / CONTROL_RATE,
            self._control_callback,
        )

    # ============================================================
    # COMMAND
    # ============================================================
    def _mode_command_callback(self, msg):
        command = msg.data.strip().lower()

        if command == 'm1':
            if not self.local_position_received:
                self.get_logger().warning(
                    'm1 시작 실패: PX4 local position을 아직 받지 못했습니다.'
                )
                return

            self._reset_m1_sequence()

            self.ground_z = self.z_hat
            self.takeoff_yaw = (
                self.current_yaw if self.attitude_received else 0.0
            )

            # MODE1 시작부터 위치제어를 사용한다.
            # ArUco가 없어도 현재 XY를 유지하며 목표 고도로 상승한다.
            self.mode1_target_x = self.x_hat
            self.mode1_target_y = self.y_hat
            self.mode1_target_z = self.ground_z - MODE1_TARGET_ALTITUDE
            self.mode1_target_initialized = True

            self.vio.set_takeoff_started(True)
            self.mission_state = MISSION_MODE1

            self.get_logger().warning(
                'm1 시작: Position control 고정, ArUco는 목표 보정에만 사용'
            )
            return

        if command in ('stop', 'idle'):
            self.mission_state = MISSION_IDLE
            self.get_logger().warning('명령 발행 중지: IDLE')
            return

        self.get_logger().warning(
            f'알 수 없는 명령: {command!r} (m1, stop 사용)'
        )

    def _reset_m1_sequence(self):
        self.offboard_prestream_count = 0
        self.command_retry_counter = 0

        self.ground_z = None
        self.takeoff_yaw = None

        self.mode1_target_initialized = False
        self.mode1_marker_id = -1
        self.mode1_error = float('inf')

    # ============================================================
    # PX4 state
    # ============================================================
    def _is_offboard(self):
        return (
            self.vehicle_status is not None
            and self.vehicle_status.nav_state
            == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        )

    def _is_armed(self):
        return (
            self.vehicle_status is not None
            and self.vehicle_status.arming_state
            == VehicleStatus.ARMING_STATE_ARMED
        )

    def _request_modes_until_ready(self):
        self.command_retry_counter += 1

        retry_period = max(1, int(CONTROL_RATE / 2.0))
        if self.command_retry_counter % retry_period != 0:
            return

        if not self._is_offboard():
            control.set_offboard()

        if not self._is_armed():
            control.arm()

    def _control_callback(self):
        if self.mission_state == MISSION_IDLE:
            return

        if self.mission_state == MISSION_MODE1:
            self._mode1_control()

    # ============================================================
    # MODE1
    # ============================================================
    def _mode1_control(self):
        if not self.mode1_target_initialized:
            return

        aruco_valid = (
            self.vision_valid
            and self.pattern == 0
            and 1 <= self.marker_id <= 50
            and self.vision_altitude > 0.0
            and self.local_position_received
        )

        if aruco_valid:
            if self.mode1_marker_id < 0:
                self.mode1_marker_id = self.marker_id

            if self.marker_id == self.mode1_marker_id:
                # vision.get_err_xy()가 반환한 이동 보정량을 그대로 사용한다.
                dx = self.err_ned_x
                dy = self.err_ned_y

                self.mode1_target_x = self.x_hat + dx
                self.mode1_target_y = self.y_hat + dy

                dz = 0.0
                current_height = self._current_height()

                # 충분히 상승한 뒤에만 ArUco 고도 보정을 시작한다.
                if (
                    current_height is not None
                    and current_height >= ARUCO_Z_ENABLE_HEIGHT_M
                ):
                    dz = (
                        self.vision_altitude
                        - MODE1_TARGET_ALTITUDE
                    )
                    self.mode1_target_z = self.z_hat + dz

                self.mode1_error = math.sqrt(
                    dx * dx
                    + dy * dy
                    + dz * dz
                )

                if self.mode1_error <= MODE1_ERROR_THRESHOLD:
                    self.get_logger().info(
                        f'MODE1 중심 정렬: error={self.mode1_error:.3f}m'
                    )

        # ArUco 인식 여부와 관계없이 항상 위치 목표를 발행한다.
        # Offboard 전환 전에도 위치 setpoint를 충분히 선전송한다.
        self._publish_position_target()

        if self.offboard_prestream_count < self.offboard_prestream_target:
            self.offboard_prestream_count += 1
            return

        self._request_modes_until_ready()

    def _publish_position_target(self):
        control.cmd_pos_offboard(
            self.x_hat,
            self.y_hat,
            self.z_hat,
            self.mode1_target_x - self.x_hat,
            self.mode1_target_y - self.y_hat,
            self.mode1_target_z - self.z_hat,
            (
                self.takeoff_yaw
                if self.takeoff_yaw is not None
                else self.current_yaw
            ),
        )

    # ============================================================
    # CALLBACKS
    # ============================================================
    def _local_position_callback(self, msg):
        self.x_hat = float(msg.x)
        self.y_hat = float(msg.y)
        self.z_hat = float(msg.z)
        self.local_position_received = True

    def _attitude_callback(self, msg):
        try:
            (
                self.current_roll,
                self.current_pitch,
                self.current_yaw,
            ) = quaternion_to_euler(
                float(msg.q[0]),
                float(msg.q[1]),
                float(msg.q[2]),
                float(msg.q[3]),
            )
        except (IndexError, TypeError, ValueError) as exc:
            self.get_logger().warning(
                f'기체 quaternion 변환 실패: {exc}'
            )
            return

        self.attitude_received = True

    def _status_callback(self, msg):
        self.vehicle_status = msg

    def _vision_callback(self):
        frame, mask = camera.get_frame()

        if frame is None or mask is None:
            self.vision_valid = False
            return

        pattern, marker_id = camera.get_pattern(frame, mask)

        altitude = vision.get_altitude(
            pattern,
            marker_id,
            mask,
            frame,
            self.table,
        )

        body_err_x, body_err_y = vision.get_err_xy(
            pattern,
            marker_id,
            mask,
            frame,
            self.table,
            align_pos=False,
        )

        if self.attitude_received:
            err_ned_x, err_ned_y = body_xy_to_ned(
                body_err_x,
                body_err_y,
                self.current_yaw,
            )
        else:
            err_ned_x = 0.0
            err_ned_y = 0.0

        self.pattern = int(pattern)
        self.marker_id = int(marker_id)
        self.vision_altitude = float(altitude)
        self.body_err_x = float(body_err_x)
        self.body_err_y = float(body_err_y)
        self.err_ned_x = float(err_ned_x)
        self.err_ned_y = float(err_ned_y)

        self.vision_valid = (
            self.pattern == 0
            and 1 <= self.marker_id <= 50
            and self.vision_altitude > 0.0
        )

        if self.vision_valid:
            self.vio.update(
                x=-self.err_ned_x,
                y=-self.err_ned_y,
                altitude=self.vision_altitude,
            )

    # ============================================================
    # UTILITIES
    # ============================================================
    def _current_height(self):
        # 이 시점의 코드 설명과 동일하게 ArUco 고도를 우선 사용한다.
        if self.vision_valid and self.vision_altitude > 0.0:
            return self.vision_altitude

        if self.ground_z is not None and self.local_position_received:
            return self.ground_z - self.z_hat

        return None

    @staticmethod
    def _load_aruco_table(csv_path):
        aruco_table = []
        in_aruco_section = False

        with open(
            csv_path,
            'r',
            encoding='utf-8-sig',
            newline='',
        ) as csv_file:
            for row in csv.reader(csv_file):
                if not row:
                    continue

                first = row[0].strip().lower()

                if first == 'aru':
                    in_aruco_section = True
                    continue

                if not in_aruco_section:
                    continue

                try:
                    aruco_table.append(
                        (float(row[0]), float(row[1]))
                    )
                except (IndexError, TypeError, ValueError):
                    break

        if not aruco_table:
            raise RuntimeError(
                f'ArUco 고도-면적 데이터를 읽지 못했습니다: {csv_path}'
            )

        aruco_table.sort(key=lambda item: item[0])
        return aruco_table

    def destroy_node(self):
        camera.close_cam()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None

    try:
        node = MainNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
