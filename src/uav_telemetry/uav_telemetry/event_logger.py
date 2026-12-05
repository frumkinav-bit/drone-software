"""Узел event_logger: записывает сообщения всех узлов (/rosout) в журнал событий CSV.

Параметры: log_dir (папка, по умолчанию telemetry_logs), fallback_log_dir (запасная папка),
min_level (минимальный уровень: DEBUG, INFO, WARN, ERROR; по умолчанию INFO).
Описание — в docs/errors.md.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from rcl_interfaces.msg import Log

from uav_telemetry.event_format import EVENT_COLUMNS, event_row, level_number, should_log
from uav_telemetry.log_writer import CsvLogWriter


class EventLogger(Node):
    def __init__(self):
        super().__init__('event_logger')
        self.declare_parameter('log_dir', 'telemetry_logs')
        self.declare_parameter('fallback_log_dir', '/tmp/uav_telemetry_logs')
        self.declare_parameter('min_level', 'INFO')
        log_dir = self.get_parameter('log_dir').get_parameter_value().string_value
        fallback = self.get_parameter('fallback_log_dir').get_parameter_value().string_value
        # Неверное имя уровня — ValueError: main() покажет понятное сообщение и остановит узел
        self.min_level = level_number(self.get_parameter('min_level').get_parameter_value().string_value)

        self.log = CsvLogWriter(log_dir, 'events', EVENT_COLUMNS, fallback)
        self.report_problems()
        # /rosout: сюда ROS 2 собирает сообщения всех узлов; очередь побольше, чтобы не терять всплески
        self.create_subscription(Log, '/rosout', self.on_log, 100)
        if self.log.path:
            self.get_logger().info(f'Журнал событий: {self.log.path} (уровень не ниже {self.get_parameter("min_level").value})')

    def report_problems(self):
        # Предупреждения и ошибки записи показываем в терминале (эти сообщения сами в журнал не попадут: см. on_log)
        for text in self.log.take_warnings():
            self.get_logger().warning(text)
        error = self.log.take_error()
        if error:
            self.get_logger().error(error)

    def on_log(self, msg):
        # Собственные сообщения пропускаем: иначе ошибка записи породила бы новое сообщение, а оно ещё одну ошибку
        if msg.name == self.get_name() or not should_log(msg.level, self.min_level):
            return
        self.log.write_row(event_row(msg.stamp, msg.level, msg.name, msg.msg))
        self.report_problems()

    def close(self):
        self.log.close()


def main(args=None):
    rclpy.init(args=args)
    try:
        node = EventLogger()
    except ValueError as error:
        rclpy.logging.get_logger('event_logger').error(f'Не удалось запустить: {error}')
        rclpy.shutdown()
        raise SystemExit(1)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
