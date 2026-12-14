#!/usr/bin/env python3
"""
Мир для сценария 30 ноября: worlds/test_field_cv.sdf + worlds/people_world.json.

Берёт worlds/test_field.sdf, убирает две старые фигуры person_1 и person_2 и добавляет
шесть людей: группа из пяти человек с промежутками под точкой зависания (-3, 5) и один человек
у края кадра (2,4 м к северу от центра группы). Имя мира остаётся test_field, поэтому
px4_run.sh работает без изменений.

    python3 ~/simulation/tools/generate_cv_world.py

Человек — упрощённая фигура 1,75 м из блоков (ноги, туловище, руки, голова): сверху видны
плечи и голова. Файл people_world.json — «эталон» для группы КЗ: положения в мире ENU, метры.
"""
import json
import math
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
from route import world_to_latlon  # noqa: E402

# Габариты человека, м: глубина (вперёд), ширина (между руками), рост
SIZE = (0.24, 0.54, 1.75)

# id, группа, восток X, север Y, поворот (градусы от востока против часовой), рубашка, штаны, волосы
PEOPLE = [
    ("person_1", "group", -4.4, 4.2, 30,   (0.80, 0.15, 0.15), (0.15, 0.15, 0.25), (0.10, 0.07, 0.05)),
    ("person_2", "group", -3.2, 3.9, -60,  (0.15, 0.35, 0.80), (0.20, 0.20, 0.20), (0.45, 0.30, 0.15)),
    ("person_3", "group", -1.9, 4.7, 150,  (0.90, 0.90, 0.90), (0.15, 0.25, 0.45), (0.85, 0.70, 0.35)),
    ("person_4", "group", -3.7, 6.0, 100,  (0.20, 0.60, 0.25), (0.10, 0.10, 0.10), (0.15, 0.10, 0.07)),
    ("person_5", "group", -1.7, 6.1, -20,  (0.95, 0.75, 0.10), (0.30, 0.25, 0.20), (0.05, 0.05, 0.05)),
    ("person_6", "edge",  -3.0, 7.4, 0,    (0.85, 0.45, 0.10), (0.15, 0.15, 0.30), (0.30, 0.20, 0.10)),
]
SKIN = (0.85, 0.65, 0.50)


def box(name, pose, size, color):
    x, y, z = pose
    c = " ".join(f"{v:.2f}" for v in color) + " 1"
    return (f'        <visual name="{name}"><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose>'
            f'<geometry><box><size>{size[0]:.3f} {size[1]:.3f} {size[2]:.3f}</size></box></geometry>'
            f'<material><ambient>{c}</ambient><diffuse>{c}</diffuse></material></visual>\n')


def person_xml(pid, east, north, yaw_deg, shirt, pants, hair):
    hc = " ".join(f"{v:.2f}" for v in hair) + " 1"
    s = f'    <model name="{pid}">\n      <static>true</static>\n'
    s += f'      <pose>{east:.3f} {north:.3f} 0 0 0 {math.radians(yaw_deg):.4f}</pose>\n'
    s += '      <link name="link">\n'
    s += (f'        <collision name="c"><pose>0 0 {SIZE[2] / 2:.3f} 0 0 0</pose>'
          f'<geometry><box><size>{SIZE[0]} {SIZE[1]} {SIZE[2]}</size></box></geometry></collision>\n')
    s += box("leg_l", (0, 0.095, 0.425), (0.14, 0.16, 0.85), pants)
    s += box("leg_r", (0, -0.095, 0.425), (0.14, 0.16, 0.85), pants)
    s += box("torso", (0, 0, 1.19), (0.24, 0.40, 0.68), shirt)
    s += box("arm_l", (0, 0.235, 1.15), (0.09, 0.07, 0.60), shirt)
    s += box("arm_r", (0, -0.235, 1.15), (0.09, 0.07, 0.60), shirt)
    s += (f'        <visual name="head"><pose>0 0 1.64 0 0 0</pose>'
          f'<geometry><sphere><radius>0.11</radius></sphere></geometry>'
          f'<material><ambient>{hc}</ambient><diffuse>{hc}</diffuse></material></visual>\n')
    s += '      </link>\n    </model>\n'
    return s


def main():
    src = (ROOT / "worlds" / "test_field.sdf").read_text(encoding="utf-8")
    for old in ("person_1", "person_2"):
        src, n = re.subn(rf'    <model name="{old}">.*?</model>\n', "", src, flags=re.S)
        if n != 1:
            sys.exit(f"В test_field.sdf не найдена модель {old}: файл изменён, проверьте генератор.")

    block = ("    <!-- ===================== ЛЮДИ ДЛЯ СЦЕНАРИЯ 30 НОЯБРЯ =====================\n"
             "         СГЕНЕРИРОВАНО tools/generate_cv_world.py. Группа из пяти человек под точкой\n"
             "         зависания (-3, 5) и один человек у края кадра (-3, 7,4). Координаты — в\n"
             "         worlds/people_world.json. -->\n")
    block += "".join(person_xml(p[0], p[2], p[3], p[4], p[5], p[6], p[7]) for p in PEOPLE)
    block += "\n"
    marker = "    <!-- ===================== ВЕТЕР"
    if marker not in src:
        sys.exit("В test_field.sdf не найден блок ВЕТЕР: файл изменён, проверьте генератор.")
    out = src.replace(marker, block + marker, 1)
    out = out.replace("<!--\n  test_field —",
                      "<!--\n  СГЕНЕРИРОВАН tools/generate_cv_world.py из test_field.sdf (версия для сценария 30 ноября).\n"
                      "  test_field —", 1)
    (ROOT / "worlds" / "test_field_cv.sdf").write_text(out, encoding="utf-8")

    people = []
    for pid, grp, e, n, yaw, *_ in PEOPLE:
        lat, lon = world_to_latlon(e, n)
        people.append({
            "id": pid, "group": grp,
            "east_m": e, "north_m": n, "up_m": SIZE[2] / 2,          # центр габаритной коробки
            "yaw_deg": yaw,                                           # ENU: от востока против часовой
            "size_m": list(SIZE),                                     # [глубина, ширина, рост] в осях человека
            "lat_deg": round(lat, 7), "lon_deg": round(lon, 7),
        })
    truth = {
        "description": "Положения людей в мире test_field (сценарий 30 ноября)",
        "frame": "ENU, метры: X — восток, Y — север, Z — вверх; начало — центр взлётной площадки (точка старта дрона)",
        "up_m_note": "up_m — высота центра габаритной коробки над землёй; ноги стоят на земле (z = 0)",
        "yaw_note": "yaw_deg — поворот человека вокруг вертикали, ENU (от востока против часовой стрелки)",
        "hover_center_east_north_m": [-3.0, 5.0],
        "people": people,
    }
    (ROOT / "worlds" / "people_world.json").write_text(
        json.dumps(truth, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("Готово: worlds/test_field_cv.sdf, worlds/people_world.json")


if __name__ == "__main__":
    main()
