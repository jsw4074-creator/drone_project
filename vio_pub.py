"""ArUco 기반 위치를 PX4 External Vision Odometry로 일정 주기에 발행한다."""

from config import (
    VIO_ORIENTATION_VARIANCE,
    VIO_ORIENTATION_VARIANCE_NONE,
    VIO_POSITION_VARIANCE,
    VIO_POSITION_VARIANCE_NONE,
    VIO_QUALITY,
    VIO_STALE_TIMEOUT_SEC,
    VIO_TOPIC,
)
from px4_msgs.msg import VehicleOdometry
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)


class VisionOdometryPublisher:
    """
    main.py에서 전달받은 NED 위치 추정값을 PX4에 발행한다.

    update()에 새 값이 전달된 축만 갱신하고, 검출이 끊기면
    마지막 유효값을 유지하면서 영상 소실용 큰 분산을 함께 발행한다.
    """

    def __init__(self, node):
        self.node = node

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.publisher = node.create_publisher(
            VehicleOdometry,
            VIO_TOPIC,
            qos,
        )

        # PX4 NED 위치 [m]
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0

        self.last_valid_time_sec = None
        self.takeoff_started = False

        self.publish_count = 0   ####

    def set_takeoff_started(self, started=True):
        """
        이륙 전에는 XY를 원점으로 고정한다.
        이륙 시작 후부터 update()로 받은 XY를 발행한다.
        """
        self.takeoff_started = bool(started)

    def update(self, x=None, y=None, altitude=None):
        """
        새 비전 측정이 전달된 축만 갱신한다.

        Args:
            x, y:
                PX4 NED 기준 위치 [m]

            altitude:
                지면으로부터의 양의 고도 [m]
                PX4 NED에서는 위쪽이 음수이므로 z=-altitude로 변환한다.
        """
        valid = False

        if x is not None:
            self.x = float(x)
            valid = True

        if y is not None:
            self.y = float(y)
            valid = True

        if altitude is not None and float(altitude) > 0.0:
            self.z = -float(altitude)
            valid = True

        if valid:
            self.last_valid_time_sec = (
                self.node.get_clock().now().nanoseconds / 1e9
            )

    def publish(self):
        msg = VehicleOdometry()

        now = self.node.get_clock().now()
        now_us = int(now.nanoseconds / 1000)
        now_sec = now.nanoseconds / 1e9

        msg.timestamp = now_us
        msg.timestamp_sample = now_us

        # update()에 들어오는 x/y/z는 NED 기준이다.
        msg.pose_frame = VehicleOdometry.POSE_FRAME_NED

        msg.position = [
            self.x if self.takeoff_started else 0.0,
            self.y if self.takeoff_started else 0.0,
            self.z,
        ]

        # 이 모듈은 위치만 제공한다.
        # 자세 융합을 사용하지 않도록 identity quaternion과 큰 분산을 사용한다.
        msg.q = [
            1.0,
            0.0,
            0.0,
            0.0,
        ]

        msg.velocity_frame = VehicleOdometry.VELOCITY_FRAME_UNKNOWN
        msg.velocity = [float('nan')] * 3
        msg.angular_velocity = [float('nan')] * 3
        msg.velocity_variance = [float('nan')] * 3

        stale = (
            self.last_valid_time_sec is None
            or now_sec - self.last_valid_time_sec
            > VIO_STALE_TIMEOUT_SEC
        )

        # PX4 VehicleOdometry는 상태값과 함께 축별 분산을 전송할 수 있다.
        # 최근 영상 측정이 있으면 정상 분산을 사용하고, 영상이 없거나
        # 오래된 경우에는 큰 분산을 보내 EKF가 해당 측정을 신뢰하지 않게 한다.
        position_variance = (
            VIO_POSITION_VARIANCE_NONE
            if stale
            else VIO_POSITION_VARIANCE
        )
        orientation_variance = (
            VIO_ORIENTATION_VARIANCE_NONE
            if stale
            else VIO_ORIENTATION_VARIANCE
        )

        msg.position_variance = [
            float(value) for value in position_variance
        ]
        msg.orientation_variance = [
            float(value) for value in orientation_variance
        ]

        msg.reset_counter = 0

        # 검출 소실 시 quality를 0으로 내리지 않고,
        # *_VARIANCE_NONE을 보내 EKF 신뢰도를 낮춘다.
        msg.quality = int(VIO_QUALITY)

        self.publisher.publish(msg)   ####################################수정요망

        self.publish_count += 1

        if self.publish_count % 30 == 0:
            self.node.get_logger().info(
                f'VIO publish count={self.publish_count}, '
                f'position={list(msg.position)}'
            )
