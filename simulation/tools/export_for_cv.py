#!/usr/bin/env python3
"""
Перевод данных запуска сценария в формат инструментов группы КЗ (CV_demo/README_sim.md).

    python3 ~/simulation/tools/export_for_cv.py ~/simulation/scenario_out/run_<дата_время>

Создаёт в папке запуска каталог cv_sim/:
  frames/            кадры с уникальными именами (h10_f_0001.png, h20_f_0001.png, ...)
  frames.csv         file, t_s              (t_s — время кадра по header.stamp, время симуляции)
  pose_enu.csv       t_s, x_east_m, y_north_m, z_up_m, yaw_enu_deg  (истина Gazebo, если записана; иначе PX4)
  people.json        origin=base, люди как параллелепипеды с осями по сторонам света
  people_world_full.json  те же люди с поворотом, широтой и долготой (справочно)
  camera_info.json   параметры камеры
  КОМАНДА.txt        готовая команда project_gt.py
и архив cv_sim.zip рядом.

Преобразования:
  * курс: PX4 даёт курс от севера по часовой; КЗ ждёт ENU от востока против часовой:
    yaw_enu = (90 - курс_PX4) mod 360;
  * высота: z_up = высота PX4 + 0,035 м (модель стоит на земле на 0,035 м выше своего начала);
  * люди: у человека в people_world.json есть поворот, у КЗ параллелепипед без поворота,
    поэтому берётся охватывающий прямоугольник повёрнутой фигуры (восток × север) и рост.
"""
import csv
import json
import math
import shutil
import sys
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
MODEL_Z_ABOVE_GROUND = 0.035           # м: поза модели в мире (model.sdf)
CAM_OFFSET = (-0.004, 0.0, -0.013)     # вперёд, влево, вверх от начала модели (model.sdf, сенсор down_camera)


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    run = Path(sys.argv[1]).expanduser().resolve()
    out = run / "cv_sim"
    if out.exists():
        shutil.rmtree(out)
    (out / "frames").mkdir(parents=True)

    # --- кадры ---
    rows = list(csv.DictReader(open(run / "frames.csv", encoding="utf-8")))
    if not rows:
        sys.exit("В frames.csv нет кадров: сценарий не записал зависания.")
    with open(out / "frames.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["file", "t_s"])
        for r in rows:
            src = run / r["file"]
            new = f"{r['stage']}_{src.name}"
            shutil.copy2(src, out / "frames" / new)
            w.writerow([new, r["image_stamp_sim_s"]])

    # --- положение дрона ---
    # Если запись вела истинное положение из Gazebo (truth_pose.csv) — берём его: оно не зависит от ошибок
    # оценки PX4 по высоте и курсу. Иначе — оценка PX4 (+ 0,035 м до земли).
    truth_path = run / "truth_pose.csv"
    truth_rows = list(csv.DictReader(open(truth_path, encoding="utf-8"))) if truth_path.exists() else []
    with open(out / "pose_enu.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "x_east_m", "y_north_m", "z_up_m", "yaw_enu_deg"])
        if truth_rows:
            source = "истина Gazebo (truth_pose.csv)"
            for r in truth_rows:
                w.writerow([r["sim_time_s"], r["east_m"], r["north_m"], r["up_m"],
                            f"{(90.0 - float(r['yaw_deg_from_north'])) % 360.0:.2f}"])
        else:
            source = "оценка PX4 (истинное положение не записывалось)"
            for r in csv.DictReader(open(run / "drone_pose_log.csv", encoding="utf-8")):
                if r["sim_time_s"] in ("", "nan"):
                    continue
                yaw = (90.0 - float(r["yaw_deg_from_north"])) % 360.0
                w.writerow([r["sim_time_s"], r["east_m"], r["north_m"],
                            f"{float(r['alt_m']) + MODEL_Z_ABOVE_GROUND:.3f}", f"{yaw:.2f}"])
    print("Положение дрона в pose_enu.csv:", source)

    # --- люди ---
    src = json.loads((ROOT / "worlds" / "people_world.json").read_text(encoding="utf-8"))
    people = []
    for p in src["people"]:
        sx, sy, sz = p["size_m"]
        a = math.radians(p["yaw_deg"])
        half_e = (abs(sx * math.cos(a)) + abs(sy * math.sin(a))) / 2
        half_n = (abs(sx * math.sin(a)) + abs(sy * math.cos(a))) / 2
        people.append({"id": p["id"], "x": p["east_m"], "y": p["north_m"], "z": 0.0,
                       "size": [round(2 * half_e, 3), round(2 * half_n, 3), sz]})
    (out / "people.json").write_text(
        json.dumps({"origin": "base", "people": people}, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    shutil.copy2(ROOT / "worlds" / "people_world.json", out / "people_world_full.json")   # с поворотом, широтой и долготой

    # --- камера ---
    if (run / "camera_info.json").exists():
        shutil.copy2(run / "camera_info.json", out / "camera_info.json")

    cmd = ("python project_gt.py --pose pose_enu.csv --people people.json --frames frames.csv ^\n"
           "    --camera-info camera_info.json --cam-offset {:g} {:g} {:g} --image-up-yaw-deg 0 ^\n"
           "    --hover-heights 10 20 --output ground_truth_sim.json\n").format(*CAM_OFFSET)
    (out / "КОМАНДА.txt").write_text(
        "Верх кадра — нос дрона, камера смотрит строго вниз (--image-up-yaw-deg 0).\n"
        "Смещение камеры от начала модели: вперёд -0,004 м, влево 0, вверх -0,013 м.\n"
        "Курс уже в ENU (от востока против часовой), --yaw-convention не нужен.\n"
        "Высота z_up отсчитывается от земли (ground_z = 0). Источник положения дрона: " + source + ".\n"
        "Перед использованием проверьте на 1-2 кадрах, что рамки совпадают с людьми.\n\n"
        + cmd, encoding="utf-8")

    zpath = run / "cv_sim.zip"
    with zipfile.ZipFile(zpath, "w", zipfile.ZIP_STORED) as z:
        for fpath in sorted(out.rglob("*")):
            if fpath.is_file():
                z.write(fpath, fpath.relative_to(out))
    print(f"Готово: {out}\nАрхив: {zpath} ({zpath.stat().st_size / 1e6:.0f} МБ)")


if __name__ == "__main__":
    main()
