#!/usr/bin/env python3
"""
Итог запуска сценария: сводка по зависаниям, проверка, что люди в кадре, архив для группы КЗ.

    python3 cv_report.py <папка запуска>     (scenario.sh вызывает сам)

Пишет в папку запуска: summary.txt и for_CV.zip (кадры, frames.csv, drone_pose_log.csv,
people_world.json, camera_info.json). Только стандартная библиотека и numpy.
"""
import csv
import json
import math
import os
import sys
import zipfile
from pathlib import Path

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cv_common import HOVER_ALTS, HOVER_XY, person_pixels  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent


def read_csv(path):
    if not path.exists():
        return []
    with open(path, encoding="utf-8") as f:
        return list(csv.DictReader(f))


def circ_mean_deg(vals):
    r = [math.radians(v) for v in vals]
    return math.degrees(math.atan2(np.mean(np.sin(r)), np.mean(np.cos(r)))) % 360.0


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    run = Path(sys.argv[1])
    frames = read_csv(run / "frames.csv")
    pose = read_csv(run / "drone_pose_log.csv")
    people = json.loads((ROOT / "worlds" / "people_world.json").read_text(encoding="utf-8"))["people"]
    info = {}
    if (run / "capture_info.json").exists():
        info = json.loads((run / "capture_info.json").read_text(encoding="utf-8"))

    L = []
    L.append(f"Сценарий «старт — маршрут — запись — завершение», запуск {run.name}")
    L.append("")

    # --- полёт целиком ---
    if pose:
        alts = np.array([float(r["alt_m"]) for r in pose])
        t = [float(r["sim_time_s"]) for r in pose if r["sim_time_s"] not in ("", "nan")]
        flight = alts > 0.3
        if t and flight.any():
            tf = np.array(t)[flight[: len(t)]]
            L.append(f"Полёт: {tf.max() - tf.min():.0f} с времени симуляции, наибольшая высота {alts.max():.1f} м.")
    else:
        L.append("Журнал положения дрона пуст: узел записи не получал данные PX4.")

    # --- камера ---
    fps = info.get("camera_fps_sim")
    if fps:
        L.append(f"Камера вниз: {fps:.1f} кадров/с времени симуляции (задано 15).")
    L.append("")

    # --- этапы зависания ---
    for stage, target in zip(("h10", "h20"), HOVER_ALTS):
        rows = [r for r in frames if r["stage"] == stage]
        if not rows:
            L.append(f"Зависание на {target:g} м: кадров нет (дрон не завис над группой или камера не публиковала).")
            continue
        alt = np.array([float(r["alt_m"]) for r in rows])
        e = np.array([float(r["east_m"]) for r in rows])
        n = np.array([float(r["north_m"]) for r in rows])
        yaw = [float(r["yaw_deg_from_north"]) for r in rows]
        ts = [float(r["image_stamp_sim_s"]) for r in rows]
        dur = max(ts) - min(ts)
        L.append(f"Зависание на {target:g} м: {len(rows)} кадров за {dur:.1f} с, "
                 f"высота {alt.mean():.1f} м (разброс ±{alt.std():.2f}), "
                 f"отклонение от центра группы {math.hypot(e.mean() - HOVER_XY[0], n.mean() - HOVER_XY[1]):.2f} м, "
                 f"курс {circ_mean_deg(yaw):.0f}°.")
        # видимость людей: по каждому кадру
        have_truth = all(r.get("true_up_m") not in (None, "") for r in rows)
        if have_truth:
            tu = np.array([float(r["true_up_m"]) for r in rows])
            L.append(f"  Истинная высота (Gazebo): {tu.mean():.2f} м; оценка PX4 + 0,035 м: {alt.mean() + 0.035:.2f} м "
                     f"(разница {alt.mean() + 0.035 - tu.mean():+.2f} м).")
        ref_alt = tu.mean() if have_truth else alt.mean() + 0.035
        if abs(ref_alt - target) > 0.5:
            L.append(f"  Высота ({'истина Gazebo' if have_truth else 'оценка PX4'}) отличается от заданной {target:g} м "
                     f"на {ref_alt - target:+.2f} м.")
        vis = {p["id"]: [0, 0] for p in people}
        sizes = []
        for r in rows:
            if have_truth:
                pe, pn, pu, pyaw = (float(r["true_east_m"]), float(r["true_north_m"]),
                                    float(r["true_up_m"]) - 0.013, float(r["true_heading_deg"]))
            else:
                pe, pn, pu, pyaw = (float(r["east_m"]), float(r["north_m"]),
                                    float(r["alt_m"]) + 0.022, float(r["yaw_deg_from_north"]))
            yw = math.radians(pyaw)
            for p in people:
                full, part, box = person_pixels(p, pe, pn, pu, yw)
                vis[p["id"]][0] += full
                vis[p["id"]][1] += part
                if full and box:
                    sizes.append((box[2] - box[0], box[3] - box[1]))
        bad = [pid for pid, (full, part) in vis.items() if full < 0.9 * len(rows)]
        ok_n = len(people) - len(bad)
        L.append(f"  Людей целиком в кадре (в ≥90 % кадров): {ok_n} из {len(people)}"
                 + (f"; не попали или обрезаны: {', '.join(bad)}" if bad else "."))
        if sizes:
            s = np.mean(sizes, axis=0)
            L.append(f"  Размер человека в кадре: около {s[0]:.0f}×{s[1]:.0f} пикселей.")

    # --- флаг потери связи с наземной станцией ---
    L.append("")
    if info.get("gcs_field_missing_in_msg"):
        L.append("gcs_connection_lost: в сообщении failsafe_flags нет такого поля.")
    elif info.get("failsafe_flags_msgs"):
        L.append(f"gcs_connection_lost в /fmu/out/failsafe_flags: true в {info['gcs_connection_lost_true_msgs']} "
                 f"из {info['failsafe_flags_msgs']} сообщений (в конце — {info['gcs_connection_lost_last']}).")
    else:
        L.append("gcs_connection_lost: сообщений /fmu/out/failsafe_flags не получено.")

    # --- архив для КЗ ---
    zpath = run / "for_CV.zip"
    with zipfile.ZipFile(zpath, "w", zipfile.ZIP_STORED) as z:
        for name in ("frames.csv", "drone_pose_log.csv", "camera_info.json"):
            if (run / name).exists():
                z.write(run / name, name)
        z.write(ROOT / "worlds" / "people_world.json", "people_world.json")
        for r in frames:
            if (run / r["file"]).exists():
                z.write(run / r["file"], r["file"])
    L.append("")
    L.append(f"Для группы КЗ: {zpath} ({zpath.stat().st_size / 1e6:.0f} МБ).")
    L.append(f"Запись rosbag2 (телеметрия, лидар, /clock): {run / 'bag'}")

    text = "\n".join(L) + "\n"
    (run / "summary.txt").write_text(text, encoding="utf-8")
    print("\n" + "=" * 70 + "\n" + text + "=" * 70)


if __name__ == "__main__":
    main()
