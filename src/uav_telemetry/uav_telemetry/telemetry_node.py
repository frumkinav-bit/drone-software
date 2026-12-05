"""Узел telemetry_node: превращает сырое состояние (RawState) в телеметрию (Telemetry).

Подписан на /uav/raw_state, публикует в /uav/telemetry.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from std_msgs.msg import String
from uav_interfaces.msg import LidarStatus, RawState, Telemetry
from uav_telemetry.alerts_logic import add_data_alert, add_mission_alert, merge_alerts
from uav_telemetry.data_validation import find_problems


class TelemetryNode(Node):
    def __init__(self):
        super().__init__('telemetry_node')

        self.declare_parameter('uav_id', 'uav_01')  # идентификатор БПЛА
        self.uav_id = self.get_parameter('uav_id').get_parameter_value().string_value
        # Статус миссии приходит от mission_monitor; пока он не запущен, остаётся IDLE
        self.mission_status = 'IDLE'
        self.lidar_alerts = []        # коды тревоги из последнего статуса лидара
        self.last_problems = []       # проблемы с данными в прошлом сообщении (чтобы писать в журнал только изменения)
        self.lidar_time = None        # когда этот статус пришёл (секунды по часам узла)

        self.publisher = self.create_publisher(Telemetry, '/uav/telemetry', 10)
        # Подписка: тип сообщения, тема, функция, которая вызовется на каждое сообщение
        self.subscription = self.create_subscription(
            RawState, '/uav/raw_state', self.on_raw_state, 10)
        # Статус миссии от mission_monitor
        self.create_subscription(String, '/uav/mission_status', self.on_mission_status, 10)
        # Статус лидара от lidar_processor: его коды (OBSTACLE_NEAR и др.) добавляем в alerts
        self.create_subscription(LidarStatus, '/uav/lidar_status', self.on_lidar_status, 10)
        self.get_logger().info(f'telemetry_node запущен, uav_id={self.uav_id}')

    def now_s(self):
        # Текущее время узла в секундах (учитывает use_sim_time)
        return self.get_clock().now().nanoseconds * 1e-9

    def on_mission_status(self, status):
        self.mission_status = status.data

    def on_lidar_status(self, status):
        self.lidar_alerts = list(status.alerts)
        self.lidar_time = self.now_s()

    def check_data(self, raw):
        # Проверяем правдоподобие значений; в журнал событий пишем только когда набор проблем изменился
        problems = find_problems({
            'latitude': raw.latitude, 'longitude': raw.longitude, 'altitude_m': raw.altitude_m,
            'speed_mps': raw.speed_mps, 'roll_deg': raw.roll_deg, 'pitch_deg': raw.pitch_deg,
            'yaw_deg': raw.yaw_deg, 'battery_voltage_v': raw.battery_voltage_v,
            'battery_percent': raw.battery_percent, 'link_state': raw.link_state,
        })
        if problems != self.last_problems:
            if problems:
                self.get_logger().warning('BAD_DATA: некорректные данные от автопилота: ' + '; '.join(problems))
            else:
                self.get_logger().info('Данные от автопилота снова корректны')
            self.last_problems = problems
        return problems

    def on_raw_state(self, raw):
        msg = Telemetry()
        msg.header = raw.header                 # время берём из исходного сообщения
        msg.uav_id = self.uav_id
        msg.latitude = raw.latitude
        msg.longitude = raw.longitude
        msg.altitude_m = raw.altitude_m
        msg.speed_mps = raw.speed_mps
        msg.roll_deg = raw.roll_deg
        msg.pitch_deg = raw.pitch_deg
        msg.yaw_deg = raw.yaw_deg
        msg.battery_voltage_v = raw.battery_voltage_v
        msg.battery_percent = raw.battery_percent
        msg.link_state = raw.link_state
        msg.flight_mode = raw.flight_mode
        msg.mission_status = self.mission_status
        # Коды автопилота + коды лидара (если статус лидара свежий)
        age = None if self.lidar_time is None else self.now_s() - self.lidar_time
        alerts = merge_alerts(list(raw.alerts), self.lidar_alerts, age)
        alerts = add_mission_alert(alerts, self.mission_status)  # прерванная миссия — тоже тревога
        msg.alerts = add_data_alert(alerts, self.check_data(raw))  # некорректные данные — BAD_DATA
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TelemetryNode()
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
