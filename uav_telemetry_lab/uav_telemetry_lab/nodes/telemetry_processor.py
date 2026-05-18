"""Partially completed ROS 2 node for processing UAV telemetry."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Tuple

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


@dataclass
class PoseSample:
    """A single vehicle pose sample converted to scalar values."""

    stamp_sec: float
    x: float
    y: float
    z: float
    qx: float
    qy: float
    qz: float
    qw: float


class TelemetryProcessor(Node):
    """Receives vehicle pose and publishes processed telemetry."""

    def __init__(self) -> None:
        super().__init__('telemetry_processor')

        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('child_frame_id', 'base_link')
        self.declare_parameter('warning_altitude_min_m', 5.0)
        self.declare_parameter('warning_altitude_max_m', 20.0)
        self.declare_parameter('warning_speed_m_s', 8.0)
        self.declare_parameter('report_every_n_messages', 10)
        self.declare_parameter('status_publish_period', 5)

        self._frame_id = str(self.get_parameter('frame_id').value)
        self._child_frame_id = str(self.get_parameter('child_frame_id').value)
        self._warning_altitude_min_m = float(self.get_parameter('warning_altitude_min_m').value)
        self._warning_altitude_max_m = float(self.get_parameter('warning_altitude_max_m').value)
        self._warning_speed_m_s = float(self.get_parameter('warning_speed_m_s').value)
        self._report_every_n_messages = int(self.get_parameter('report_every_n_messages').value)
        self._status_publish_period = int(self.get_parameter('status_publish_period').value)

        self._previous_sample: Optional[PoseSample] = None
        self._message_counter = 0
        self._warning_counter = 0
        self._max_speed_m_s = 0.0
        self._mission_state = 'unknown'

        self._pose_subscription = self.create_subscription(
            PoseStamped,
            'input_pose',
            self._pose_callback,
            20,
        )
        self._mission_state_subscription = self.create_subscription(
            String,
            'mission_state',
            self._mission_state_callback,
            10,
        )
        self._processed_publisher = self.create_publisher(Odometry, 'processed_telemetry', 10)
        self._warning_publisher = self.create_publisher(String, 'telemetry_warning', 10)
        self._status_publisher = self.create_publisher(String, 'telemetry_status', 10)

        self.get_logger().info(
            'TelemetryProcessor started '
            f'frame_id={self._frame_id} '
            f'altitude_range=[{self._warning_altitude_min_m:.1f}, {self._warning_altitude_max_m:.1f}] '
            f'speed_limit={self._warning_speed_m_s:.1f} m/s '
            f'status_period={self._status_publish_period}'
        )

    def _pose_callback(self, message: PoseStamped) -> None:
        current_sample = self._extract_pose_sample(message)
        self._message_counter += 1

        velocity_xyz = (0.0, 0.0, 0.0)
        speed_m_s = 0.0

        if self._previous_sample is not None:
            dt = current_sample.stamp_sec - self._previous_sample.stamp_sec
            if dt > 0.0:
                velocity_xyz, speed_m_s = self._compute_velocity(
                    previous=self._previous_sample,
                    current=current_sample,
                    dt=dt,
                )
            else:
                self.get_logger().warning('Received non-increasing timestamp; velocity was reset to zero')

        if speed_m_s > self._max_speed_m_s:
            self._max_speed_m_s = speed_m_s

        odometry = self._build_odometry(message)
        self._fill_odometry(odometry, message, velocity_xyz)
        self._processed_publisher.publish(odometry)

        warning_text = self._build_warning_text(current_sample, speed_m_s)
        if warning_text is not None:
            warning_msg = String()
            warning_msg.data = warning_text
            self._warning_publisher.publish(warning_msg)
            self._warning_counter += 1

        if self._should_publish_status():
            status_msg = String()
            status_msg.data = self._build_status_text(current_sample, speed_m_s)
            self._status_publisher.publish(status_msg)

        if self._message_counter % max(1, self._report_every_n_messages) == 0:
            self.get_logger().info(
                f'sample={self._message_counter} '
                f'state={self._mission_state} '
                f'x={current_sample.x:.2f} '
                f'y={current_sample.y:.2f} '
                f'z={current_sample.z:.2f} '
                f'speed={speed_m_s:.2f}'
            )

        self._previous_sample = current_sample

    def _mission_state_callback(self, message: String) -> None:
        self._mission_state = message.data.strip() or 'unknown'

    def _extract_pose_sample(self, message: PoseStamped) -> PoseSample:
        """Convert PoseStamped to a scalar telemetry sample.

        TODO(student):
        1. Считайте временную метку сообщения в секундах.
        2. Извлеките координаты x, y, z.
        3. Извлеките кватернион ориентации qx, qy, qz, qw.
        4. Верните заполненный объект PoseSample.
        """

        return PoseSample(
            stamp_sec=0.0,
            x=0.0,
            y=0.0,
            z=0.0,
            qx=0.0,
            qy=0.0,
            qz=0.0,
            qw=1.0,
        )

    def _compute_velocity(
        self,
        *,
        previous: PoseSample,
        current: PoseSample,
        dt: float,
    ) -> Tuple[Tuple[float, float, float], float]:
        """Return velocity components and speed magnitude.

        TODO(student):
        1. Вычислите приращения dx, dy, dz между соседними измерениями.
        2. Получите компоненты скорости vx, vy, vz как отношение приращения к dt.
        3. Вычислите модуль скорости speed_m_s.
        4. Удалите временные заглушки ниже.
        """

        dx = current.x - previous.x
        dy = current.y - previous.y
        dz = current.z - previous.z

        # TODO(student): заменить нулевые значения на реальные вычисления.
        vx = 0.0
        vy = 0.0
        vz = 0.0
        speed_m_s = 0.0

        return (vx, vy, vz), speed_m_s

    @staticmethod
    def _build_odometry(source_message: PoseStamped) -> Odometry:
        """Allocate an Odometry message with the source timestamp."""

        odometry = Odometry()
        odometry.header.stamp = source_message.header.stamp
        return odometry

    def _fill_odometry(
        self,
        odometry: Odometry,
        source_message: PoseStamped,
        velocity_xyz: Tuple[float, float, float],
    ) -> None:
        """Fill the output Odometry message.

        TODO(student):
        1. Заполните frame_id и child_frame_id.
        2. Скопируйте позу из source_message.
        3. Запишите компоненты линейной скорости в twist.twist.linear.
        """

        odometry.header.frame_id = ''
        odometry.child_frame_id = ''
        odometry.twist.twist.linear.x = 0.0
        odometry.twist.twist.linear.y = 0.0
        odometry.twist.twist.linear.z = 0.0

    def _build_warning_text(self, sample: PoseSample, speed_m_s: float) -> Optional[str]:
        """Return a warning string when altitude or speed limits are violated.

        TODO(student):
        1. Проверьте, не меньше ли высота минимально допустимого значения.
        2. Проверьте, не превышает ли высота максимально допустимое значение.
        3. Проверьте, не превышает ли модуль скорости установленный предел.
        4. Если нарушений нет, верните None.
        5. Если нарушения есть, верните одну строку с перечислением предупреждений.
        """

        warnings = []

        # TODO(student): реализовать проверки ограничений.

        if not warnings:
            return None

        return '; '.join(warnings)

    def _should_publish_status(self) -> bool:
        """Return True when the node should publish a short status summary."""

        return self._message_counter % max(1, self._status_publish_period) == 0

    def _build_status_text(self, sample: PoseSample, speed_m_s: float) -> str:
        """Build a compact human-readable status line.

        TODO(student):
        1. Сформируйте строку, содержащую:
           - номер обработанного сообщения;
           - текущее состояние миссии;
           - координаты x, y, z;
           - текущую скорость;
           - максимальную наблюдавшуюся скорость;
           - количество предупреждений.
        2. Верните эту строку.
        """

        return 'status_not_implemented'

    @staticmethod
    def _stamp_to_sec(message: PoseStamped) -> float:
        stamp = message.header.stamp
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = TelemetryProcessor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
