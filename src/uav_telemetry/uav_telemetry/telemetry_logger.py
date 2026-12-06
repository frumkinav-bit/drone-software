"""Узел telemetry_logger: записывает телеметрию из /uav/telemetry в файл CSV.

Формат файла описан в docs/telemetry_format.md. Ошибки диска (нет папки, диск заполнен) узел не роняет:
он переходит в запасную папку fallback_log_dir или продолжает работу без записи и сообщает об этом (docs/errors.md).
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from uav_interfaces.msg import Telemetry
from uav_telemetry.log_format import COLUMNS, stamp_to_iso  # формат журнала вынесен в отдельный файл
from uav_telemetry.log_writer import CsvLogWriter  # запись в файл с обработкой ошибок


class TelemetryLogger(Node):
    def __init__(self):
        super().__init__('telemetry_logger')

        self.declare_parameter('log_dir', 'telemetry_logs')                  # папка для журналов
        self.declare_parameter('fallback_log_dir', '/tmp/uav_telemetry_logs')  # запасная папка
        log_dir = self.get_parameter('log_dir').get_parameter_value().string_value
        fallback = self.get_parameter('fallback_log_dir').get_parameter_value().string_value

        self.log = CsvLogWriter(log_dir, 'telemetry', COLUMNS, fallback)
        self.report_problems()

        self.subscription = self.create_subscription(
            Telemetry, '/uav/telemetry', self.on_telemetry, 10)
        if self.log.path:
            self.get_logger().info(f'Журнал телеметрии: {self.log.path}')

    def report_problems(self):
        # Показываем в терминале всё, что накопилось в CsvLogWriter (каждое сообщение один раз)
        for text in self.log.take_warnings():
            self.get_logger().warning(text)
        error = self.log.take_error()
        if error:
            self.get_logger().error(error)

    def on_telemetry(self, msg):
        self.log.write_row([
            stamp_to_iso(msg.header.stamp),
            msg.uav_id,
            f'{msg.latitude:.6f}',            # широта и долгота — 6 знаков после точки
            f'{msg.longitude:.6f}',
            f'{msg.altitude_m:.2f}',          # остальные числа — 2 знака
            f'{msg.speed_mps:.2f}',
            f'{msg.roll_deg:.2f}',
            f'{msg.pitch_deg:.2f}',
            f'{msg.yaw_deg:.2f}',
            f'{msg.battery_voltage_v:.2f}',
            msg.battery_percent,
            msg.link_state,
            msg.flight_mode,
            msg.mission_status,
            ';'.join(msg.alerts),             # список аварий -> одна ячейка через «;»
        ])
        self.report_problems()

    def close(self):
        self.log.close()
        text = (f'Журнал закрыт, записано строк: {self.log.written}'
                + (f', потеряно: {self.log.dropped}' if self.log.dropped else ''))
        if rclpy.ok():
            self.get_logger().info(text)
        else:
            # По Ctrl+C контекст ROS уже закрыт и в /rosout писать нельзя (иначе «publisher's context is invalid»)
            print(text, flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = TelemetryLogger()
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
