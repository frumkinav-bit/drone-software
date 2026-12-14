#!/usr/bin/env python3
"""Делает копии миров без маркеров WP1-WP4 (столбы и шары на 5 м) для проверок лидара.

Лидар в Gazebo видит и модели без коллизий, поэтому маркеры маршрута он считает препятствиями
(OBSTACLE_NEAR на земле до взлёта из-за маркера WP4 за стартом и тревоги вблизи точек маршрута).

    python3 ~/simulation/tools/make_world_nomarkers.py
Создаёт worlds/test_field_nomarkers.sdf и worlds/test_field_cv_nomarkers.sdf. Имя мира внутри (`test_field`)
не меняется, поэтому px4_run.sh и scenario.sh работают без изменений:
    cd ~/simulation && gz sim -r worlds/test_field_nomarkers.sdf
"""
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

W = Path(__file__).resolve().parent.parent / "worlds"
for src, dst in (("test_field.sdf", "test_field_nomarkers.sdf"), ("test_field_cv.sdf", "test_field_cv_nomarkers.sdf")):
    p = W / src
    if not p.exists():
        print(f"нет {p}, пропускаю")
        continue
    text = p.read_text(encoding="utf-8")
    new, n = re.subn(r'    <model name="wp[1-4]">.*?</model>\n', "", text, flags=re.S)
    ET.fromstring(new)  # проверка, что XML остался корректным
    (W / dst).write_text(new, encoding="utf-8")
    print(f"{dst}: убрано маркеров {n}")
    if n != 4:
        sys.exit("ожидалось 4 маркера")
