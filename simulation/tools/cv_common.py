"""
Общие функции сценария 30 ноября (без ROS 2): запись PNG, перевод систем координат,
проекция людей в кадр камеры вниз. Используются cv_capture.py и cv_report.py.

Системы координат (как договорились в docs/conventions.md):
  мир Gazebo и все файлы сценария — ENU: X — восток, Y — север, Z — вверх, метры;
  PX4 внутри — NED: x — север, y — восток, z — вниз;
  курс (yaw_deg_from_north) — как в PX4: от севера по часовой стрелке, градусы.
"""
import math
import struct
import zlib

import numpy as np

# Камера вниз (models/project_quad/model.sdf)
CAM_W, CAM_H = 1280, 720
CAM_HFOV = 1.2043                                   # рад (69°)
FX = (CAM_W / 2) / math.tan(CAM_HFOV / 2)           # фокусное расстояние, пиксели
FY = FX
CX, CY = CAM_W / 2, CAM_H / 2

# Точка зависания над группой людей (центр группы) и ожидаемые высоты
HOVER_XY = (-3.0, 5.0)
HOVER_ALTS = (10.0, 20.0)


def ned_to_enu(x_n, y_e, z_d):
    """PX4 NED (север, восток, вниз) -> ENU (восток, север, вверх)."""
    return y_e, x_n, -z_d


def write_png(path, rgb):
    """Записать массив uint8 высота×ширина×3 в PNG без внешних библиотек."""
    h, w, _ = rgb.shape
    raw = np.concatenate([np.zeros((h, 1), np.uint8), rgb.reshape(h, w * 3)], axis=1).tobytes()

    def chunk(tag, data):
        body = tag + data
        return struct.pack(">I", len(data)) + body + struct.pack(">I", zlib.crc32(body) & 0xFFFFFFFF)

    png = (b"\x89PNG\r\n\x1a\n"
           + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
           + chunk(b"IDAT", zlib.compress(raw, 1))
           + chunk(b"IEND", b""))
    with open(path, "wb") as f:
        f.write(png)


def stage_of(alt):
    """Название этапа зависания по высоте: h10 или h20."""
    return "h10" if alt < 15.0 else "h20"


def is_hover(speed_h, vz, alt, east, north):
    """Дрон завис над группой: малая скорость, не на земле, рядом с центром группы."""
    dist = math.hypot(east - HOVER_XY[0], north - HOVER_XY[1])
    return speed_h < 0.35 and abs(vz) < 0.3 and alt > 7.0 and dist < 2.0


def project_point(e, n, up, d_e, d_n, d_up, yaw_rad):
    """Пиксель (u, v) точки мира в кадре камеры вниз.

    Камера смотрит строго вниз, верх кадра — нос дрона, правая сторона кадра — правый борт
    (проверено по позе сенсора в model.sdf). Наклон дрона не учитывается.
    Возвращает None, если точка не ниже камеры.
    """
    depth = d_up - up
    if depth <= 0.1:
        return None
    de, dn = e - d_e, n - d_n
    fwd = de * math.sin(yaw_rad) + dn * math.cos(yaw_rad)
    right = de * math.cos(yaw_rad) - dn * math.sin(yaw_rad)
    return CX + FX * right / depth, CY - FY * fwd / depth


def person_pixels(person, d_e, d_n, d_up, yaw_rad):
    """Проекция габаритной коробки человека: (целиком_в_кадре, частично, (u0, v0, u1, v1))."""
    sx, sy, sz = person["size_m"]
    py = math.radians(person["yaw_deg"])               # поворот человека, ENU, от востока против часовой
    pts = []
    for lx in (-sx / 2, sx / 2):
        for ly in (-sy / 2, sy / 2):
            for lz in (0.0, sz):
                e = person["east_m"] + lx * math.cos(py) - ly * math.sin(py)
                n = person["north_m"] + lx * math.sin(py) + ly * math.cos(py)
                p = project_point(e, n, lz, d_e, d_n, d_up, yaw_rad)
                if p is None:
                    return False, False, None
                pts.append(p)
    us = [p[0] for p in pts]
    vs = [p[1] for p in pts]
    box = (min(us), min(vs), max(us), max(vs))
    inside = lambda p: 0 <= p[0] < CAM_W and 0 <= p[1] < CAM_H
    return all(inside(p) for p in pts), any(inside(p) for p in pts), box


def quat_to_heading_deg(x, y, z, w):
    """Курс из кватерниона позы Gazebo (мир ENU) в формате PX4: градусы от севера по часовой стрелке."""
    yaw_enu = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))   # от востока против часовой
    return (90.0 - math.degrees(yaw_enu)) % 360.0
