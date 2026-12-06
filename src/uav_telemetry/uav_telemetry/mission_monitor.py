"""Узел mission_monitor: следит за ходом миссии и публикует её статус.

Подписан на /uav/raw_state (режим полёта и высота), публикует /uav/mission_status (std_msgs/String).
Правила — в mission_logic.py. Статус добавляет в телеметрию узел telemetry_node.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from std_msgs.msg import String
from uav_interfaces.msg import RawState

from uav_telemetry.mission_logic import IDLE, next_status, update_airborne


class MissionMonitor(Node):
    def __init__(self):
        super().__init__('mission_monitor')
        self.status = IDLE  # текущий статус миссии
        self.airborne = False    # поднимался ли дрон выше порога в этой миссии
        self.prev_mode = None    # режим полёта в прошлом сообщении
        self.publisher = self.create_publisher(String, '/uav/mission_status', 10)
        self.create_subscription(RawState, '/uav/raw_state', self.on_raw_state, 10)
        self.get_logger().info('mission_monitor запущен: слежу за ходом миссии по режиму полёта')

    def on_raw_state(self, raw):
        new_status = next_status(self.status, raw.flight_mode, raw.altitude_m,
                                 airborne=self.airborne, prev_mode=self.prev_mode)
        if new_status != self.status:
            # Пишем в терминал только смену статуса, а не каждое сообщение
            self.get_logger().info(
                f'Статус миссии: {self.status} -> {new_status} (режим {raw.flight_mode}, высота {raw.altitude_m:.1f} м)')
            self.status = new_status
        self.airborne = update_airborne(self.airborne, self.status, raw.altitude_m)
        self.prev_mode = raw.flight_mode
        msg = String()
        msg.data = self.status
        self.publisher.publish(msg)  # публикуем на каждое сообщение, чтобы telemetry_node всегда имел свежий статус


def main(args=None):
    rclpy.init(args=args)
    node = MissionMonitor()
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
