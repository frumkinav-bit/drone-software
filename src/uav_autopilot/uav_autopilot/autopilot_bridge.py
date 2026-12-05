"""Узел autopilot_bridge: связь с автопилотом.

Два режима работы (параметр source):
  stub — заглушка. Принимает команды из /uav/command и пишет их в журнал. Автопилот не нужен.
         Этот режим используется для проверки в контейнере.
  px4  — настоящая связь с PX4 через uXRCE-DDS. Читает темы /fmu/out/..., переводит их в наше
         сообщение RawState (тема /uav/raw_state) и отправляет команды в /fmu/in/vehicle_command.
         Нужны пакет px4_msgs (ветка release/1.17) и запущенный Micro XRCE-DDS Agent.
         Запускается на ноутбуке группы моделирования рядом с симуляцией.

Режим px4 написан по документации PX4, но ещё не проверен с настоящим PX4 SITL.
"""
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy, qos_profile_sensor_data)

from uav_interfaces.msg import Command, RawState
from uav_autopilot import px4_health as health
from uav_autopilot import px4_mapping as mapping


class AutopilotBridge(Node):
    def __init__(self):
        super().__init__('autopilot_bridge')

        # Параметры узла (значения по умолчанию можно менять при запуске)
        self.declare_parameter('source', 'stub')            # 'stub' или 'px4'
        self.declare_parameter('rate_hz', 10.0)             # как часто публиковать /uav/raw_state
        # Через сколько секунд тишины тема PX4 считается потерянной (обязательные темы / необязательные)
        self.declare_parameter('px4_timeout_s', 3.0)
        self.declare_parameter('px4_optional_timeout_s', 10.0)
        self.declare_parameter('consider_gcs_loss', True)   # учитывать потерю наземной станции (QGC) как потерю связи
        self.declare_parameter('consider_rc_loss', True)    # учитывать потерю пульта как потерю связи
        self.declare_parameter('weak_rssi_percent', 30)     # ниже этого уровня сигнала связь «слабая»
        # Имена тем PX4. У разных версий PX4 к ним могут добавляться суффиксы (_v1, _v2):
        # настоящие имена показывает команда `ros2 topic list`
        self.declare_parameter('topic_vehicle_status', '/fmu/out/vehicle_status_v1')  # в PX4 v1.17 у темы суффикс _v1
        self.declare_parameter('topic_battery', '/fmu/out/battery_status_v1')
        self.declare_parameter('topic_local_position', '/fmu/out/vehicle_local_position_v1')
        self.declare_parameter('topic_global_position', '/fmu/out/vehicle_global_position')
        self.declare_parameter('topic_attitude', '/fmu/out/vehicle_attitude')
        self.declare_parameter('topic_failsafe', '/fmu/out/failsafe_flags')
        self.declare_parameter('topic_command', '/fmu/in/vehicle_command')

        self.source = self.get_parameter('source').get_parameter_value().string_value
        if self.source not in ('stub', 'px4'):
            raise ValueError(f'Параметр source должен быть stub или px4, а не "{self.source}"')

        # Команды принимаем в обоих режимах
        self.command_subscription = self.create_subscription(
            Command, '/uav/command', self.on_command, 10)

        if self.source == 'px4':
            self.setup_px4()
            self.get_logger().info('autopilot_bridge запущен в режиме px4')
        else:
            self.get_logger().info('autopilot_bridge запущен в режиме stub (заглушка, автопилот не нужен)')

    # ------------------------------------------------------------------
    # Настройка режима px4
    # ------------------------------------------------------------------
    def setup_px4(self):
        # px4_msgs импортируем здесь, а не вверху файла: в режиме stub пакет не нужен
        from px4_msgs.msg import (BatteryStatus, FailsafeFlags, VehicleAttitude,
                                  VehicleCommand, VehicleGlobalPosition,
                                  VehicleLocalPosition, VehicleStatus)
        self.VehicleCommand = VehicleCommand

        self.consider_gcs_loss = self.get_parameter('consider_gcs_loss').get_parameter_value().bool_value
        self.consider_rc_loss = self.get_parameter('consider_rc_loss').get_parameter_value().bool_value
        self.weak_rssi = self.get_parameter('weak_rssi_percent').get_parameter_value().integer_value
        self.state = {}  # последние полученные данные: {'status': msg, 'battery': msg, ...}
        self.seen = {}   # когда пришло последнее сообщение каждой темы: {'status': секунды, ...}
        self.required_timeout = self.get_parameter('px4_timeout_s').get_parameter_value().double_value
        self.optional_timeout = self.get_parameter('px4_optional_timeout_s').get_parameter_value().double_value
        self.px4_lost = False       # уже сообщили, что обязательные темы PX4 пропали?
        self.lost_optional = []     # необязательные темы, о потере которых уже сообщили
        self.topic_names = {}       # {'status': '/fmu/out/vehicle_status_v1', ...} для понятных сообщений

        def topic(name):
            return self.get_parameter(name).get_parameter_value().string_value

        # PX4 публикует данные с QoS best effort: с обычным QoS сообщения не придут
        for key, msg_type, name in [
            ('status', VehicleStatus, 'topic_vehicle_status'),
            ('battery', BatteryStatus, 'topic_battery'),
            ('local', VehicleLocalPosition, 'topic_local_position'),
            ('global', VehicleGlobalPosition, 'topic_global_position'),
            ('attitude', VehicleAttitude, 'topic_attitude'),
            ('failsafe', FailsafeFlags, 'topic_failsafe'),
        ]:
            self.topic_names[key] = topic(name)
            self.create_subscription(
                msg_type, topic(name),
                lambda msg, key=key: self.on_px4_message(key, msg),  # запоминаем сообщение и время его прихода
                qos_profile_sensor_data)

        # Профиль для команд, как в примерах PX4 для Python
        command_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1)
        self.px4_command_publisher = self.create_publisher(
            VehicleCommand, topic('topic_command'), command_qos)

        self.raw_publisher = self.create_publisher(RawState, '/uav/raw_state', 10)
        rate_hz = self.get_parameter('rate_hz').get_parameter_value().double_value
        if rate_hz <= 0:  # иначе ниже было бы деление на ноль
            raise ValueError(f'Параметр rate_hz должен быть больше нуля, а не {rate_hz}')
        self.timer = self.create_timer(1.0 / rate_hz, self.publish_raw_state)
        self.waiting_logged = False

    # ------------------------------------------------------------------
    # PX4 -> RawState
    # ------------------------------------------------------------------
    def now_s(self):
        # Текущее время узла в секундах (учитывает use_sim_time)
        return self.get_clock().now().nanoseconds * 1e-9

    def on_px4_message(self, key, msg):
        self.state[key] = msg
        self.seen[key] = self.now_s()

    def names(self, keys):
        # 'status' -> '/fmu/out/vehicle_status_v1' для сообщений в журнал
        return ', '.join(self.topic_names[key] for key in keys)

    def publish_raw_state(self):
        waiting, lost_required, lost_optional = health.classify(
            self.seen, self.now_s(), self.required_timeout, self.optional_timeout)

        # Без позиции, ориентации и статуса сообщение собрать нельзя: ждём
        if waiting:
            if not self.waiting_logged:
                self.get_logger().info(
                    'Жду данные от PX4 (статус, позиция, ориентация)... Если долго нет: запущен ли Micro XRCE-DDS Agent '
                    'и совпадают ли имена тем (ros2 topic list | grep fmu)')
                self.waiting_logged = True
            return

        # Обязательные темы замолчали: старые значения за текущие не выдаём, RawState не публикуем.
        # telemetry_node при этом поднимет TELEMETRY_LOST, а здесь пишем причину.
        if lost_required:
            if not self.px4_lost:
                self.get_logger().error(
                    f'AUTOPILOT_LOST: нет данных от PX4 больше {self.required_timeout:.0f} с '
                    f'(темы: {self.names(lost_required)}). RawState не публикуется, пока данные не вернутся')
                self.px4_lost = True
            return
        if self.px4_lost:
            self.get_logger().info('Данные PX4 снова приходят')
            self.px4_lost = False

        # Необязательные темы (заряд, флаги связи) замолчали: их старые значения не используем
        if lost_optional != self.lost_optional:
            if lost_optional:
                self.get_logger().warning(
                    f'Нет данных PX4 больше {self.optional_timeout:.0f} с (темы: {self.names(lost_optional)}): '
                    'заряд и флаги связи считаются неизвестными')
            else:
                self.get_logger().info('Заряд и флаги связи PX4 снова приходят')
            self.lost_optional = lost_optional
        s = {key: value for key, value in self.state.items() if key not in lost_optional}

        roll, pitch, yaw = mapping.quaternion_to_euler_deg(*s['attitude'].q)  # q = [w, x, y, z]
        failsafe = s.get('failsafe')
        rc_lost = bool(failsafe.manual_control_signal_lost) if failsafe and self.consider_rc_loss else False
        gcs_lost = bool(failsafe.gcs_connection_lost) if failsafe and self.consider_gcs_loss else False
        battery = s.get('battery')

        msg = RawState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.latitude = float(s['global'].lat)
        msg.longitude = float(s['global'].lon)
        msg.altitude_m = mapping.altitude_from_ned_z(s['local'].z)
        msg.speed_mps = mapping.ground_speed(s['local'].vx, s['local'].vy)
        msg.roll_deg = roll
        msg.pitch_deg = pitch
        msg.yaw_deg = yaw
        msg.battery_voltage_v = float(battery.voltage_v) if battery else 0.0
        msg.battery_percent = mapping.percent_from_remaining(battery.remaining) if battery else -1
        msg.link_state = mapping.link_state_from_flags(rc_lost, gcs_lost, None, self.weak_rssi)
        msg.flight_mode = mapping.mode_from_nav_state(s['status'].nav_state)
        msg.alerts = []
        self.raw_publisher.publish(msg)

    # ------------------------------------------------------------------
    # Команды: /uav/command -> автопилот
    # ------------------------------------------------------------------
    def on_command(self, cmd):
        description = mapping.describe_command(cmd.command, cmd.mode)
        try:
            params = mapping.command_to_px4(cmd.command, cmd.mode)  # проверяем команду в любом режиме
        except ValueError as error:
            self.get_logger().error(f'Команда отклонена: {error}')
            return

        if self.source == 'stub':
            self.get_logger().info(f'Команда принята (заглушка, автопилоту не отправлена): {description}')
            return

        out = self.VehicleCommand()
        out.timestamp = int(self.get_clock().now().nanoseconds / 1000)  # микросекунды
        out.command = params['command']
        out.param1 = params['param1']
        out.param2 = params['param2']
        out.param3 = params['param3']
        out.param4 = params['param4']
        out.param5 = params['param5']
        out.param6 = params['param6']
        out.param7 = params['param7']
        out.target_system = 1
        out.target_component = 1
        out.source_system = 1
        out.source_component = 1
        out.from_external = True
        self.px4_command_publisher.publish(out)
        self.get_logger().info(f'Команда отправлена автопилоту: {description}')


def main(args=None):
    rclpy.init(args=args)
    try:
        node = AutopilotBridge()
    except ImportError as error:
        rclpy.logging.get_logger('autopilot_bridge').error(
            f'Не найден пакет px4_msgs ({error}). Подключите окружение: source ~/simulation/tools/ros_env.sh, '
            'затем source install/setup.bash; для проверки без PX4 запускайте с source:=stub')
        rclpy.shutdown()
        sys.exit(2)
    except (ValueError, OSError) as error:
        rclpy.logging.get_logger('autopilot_bridge').error(f'Не удалось запустить: {error}')
        rclpy.shutdown()
        sys.exit(1)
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
