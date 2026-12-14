#!/usr/bin/env python3
"""
Сравнение ожидаемого и фактического поведения модели (задача 7 декабря).

    python3 compare_expected.py <папка запуска> [<папка запуска 2> ...]

Читает из папки запуска scenario.sh: drone_pose_log.csv (положение дрона по оценке PX4),
capture_info.json (камера, флаг связи), truth_pose.csv (истинное положение из Gazebo — если запись
его вела). Сравнивает с тем, что задано в route.py и scenario_mission.py, печатает таблицу
«ожидалось — получено — вердикт» и пишет compare.txt в папку запуска. Несколько папок — повторные
запуски: к таблице добавляется разброс между ними (проверка воспроизводимости, ТЗ п. 2.3).

Допуски ниже — наше предложение; их нужно согласовать с группой автопилота.
"""
import csv
import json
import math
import os
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from route import ROUTE, ALT, SPEED, ACC_RADIUS          # noqa: E402
from cv_common import HOVER_XY, HOVER_ALTS               # noqa: E402

MODEL_Z = 0.035          # м: начало модели над землёй (высота PX4 + 0,035 = высота над землёй)
TOL_ALT = 0.5            # м: допуск по высоте
TOL_WP = ACC_RADIUS      # м: допуск по горизонтали в контрольных точках
TOL_HOVER_DRIFT = 0.5    # м: уход от точки зависания (среднеквадратичный)
TOL_HOVER_ALT_STD = 0.3  # м: колебания высоты при зависании
TOL_YAW = 5.0            # градусы: курс при зависании (задан 0°)
TOL_RETURN = 0.5         # м: промах при возврате домой
TOL_LAND_V = 1.0         # м/с: вертикальная скорость перед касанием
SPEED_MAX = SPEED + 0.5  # м/с


def read_csv(path):
    with open(path, encoding="utf-8") as f:
        return list(csv.DictReader(f))


def circ_mean(deg):
    r = np.radians(deg)
    return math.degrees(math.atan2(np.mean(np.sin(r)), np.mean(np.cos(r)))) % 360.0


def angdiff(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


def load(run):
    rows = read_csv(run / "drone_pose_log.csv")
    d = {k: np.array([float(r[k]) for r in rows]) for k in
         ("sim_time_s", "east_m", "north_m", "alt_m", "yaw_deg_from_north", "vx_east", "vy_north", "vz_up")}
    d["gcs"] = np.array([int(r["gcs_connection_lost"]) if r["gcs_connection_lost"] != "" else -1 for r in rows])
    d["t"] = d["sim_time_s"] - d["sim_time_s"][0]
    d["speed_h"] = np.hypot(d["vx_east"], d["vy_north"])
    info = {}
    if (run / "capture_info.json").exists():
        info = json.loads((run / "capture_info.json").read_text(encoding="utf-8"))
    truth = None
    if (run / "truth_pose.csv").exists():
        tr = read_csv(run / "truth_pose.csv")
        if tr:
            truth = {k: np.array([float(r[k]) for r in tr]) for k in
                     ("sim_time_s", "east_m", "north_m", "up_m", "yaw_deg_from_north")}
    return d, info, truth


def metrics(run):
    """Возвращает список (раздел, показатель, ожидалось, получено, ок?, число)."""
    d, info, truth = load(run)
    t, alt = d["t"], d["alt_m"]
    M = []

    def add(group, name, expect, got, ok, value=None):
        M.append((group, name, expect, got, ok, value))

    # истинная высота: из Gazebo, если есть; иначе оценка PX4 + 0,035
    if truth is not None:
        true_up = np.interp(d["sim_time_s"], truth["sim_time_s"], truth["up_m"])
        alt_ref, ref_name = true_up, "истина Gazebo"
        yaw_true = np.interp(d["sim_time_s"], truth["sim_time_s"], np.unwrap(np.radians(truth["yaw_deg_from_north"])))
        yaw_ref = np.degrees(yaw_true) % 360.0
    else:
        alt_ref, ref_name, yaw_ref = alt + MODEL_Z, "оценка PX4", d["yaw_deg_from_north"]
    # высота над землёй для взлёта, точек маршрута и зависаний: истина Gazebo (если есть), иначе оценка PX4.
    # (с версии 0.8: оценка высоты PX4 в симуляции уходит на 1-2 м от истины, см. docs/results_14_dec.md)
    alt_f = alt_ref - MODEL_Z

    # --- взлёт ---
    up = np.where(alt_f > 0.3)[0]
    t_off = t[up[0]]
    reach = np.where(alt_f >= ALT - TOL_ALT)[0]
    add("Взлёт", f"набор {ALT:g} ± {TOL_ALT:g} м", "достигнута" if len(reach) else "нет",
        f"{t[reach[0]] - t_off:.1f} с" if len(reach) else "не достигнута", bool(len(reach)),
        t[reach[0]] - t_off if len(reach) else None)

    # --- контрольные точки ---
    mask_flight = alt_f > 3.0
    hover_start = None
    near_g = np.hypot(d["east_m"] - HOVER_XY[0], d["north_m"] - HOVER_XY[1]) < 1.5
    hv = np.where(near_g & (alt_f > 7.0) & (d["speed_h"] < 0.35))[0]
    if len(hv):
        hover_start = t[hv[0]]
    for name, e, n in ROUTE:
        m = mask_flight & ((t < hover_start) if hover_start else True)
        dist = np.hypot(d["east_m"][m] - e, d["north_m"][m] - n)
        i = np.argmin(dist)
        a = alt_f[m][i]
        add("Контрольные точки", f"{name}: промах ≤ {TOL_WP:g} м, высота {ALT:g} ± {TOL_ALT:g} м",
            "", f"промах {dist[i]:.2f} м, высота {a:.2f} м",
            bool(dist[i] <= TOL_WP and abs(a - ALT) <= TOL_ALT), float(dist[i]))

    # --- зависания ---
    for target in HOVER_ALTS:
        lo, hi = (7.0, 15.0) if target < 15 else (15.0, 30.0)
        m = near_g & (d["speed_h"] < 0.35) & (np.abs(d["vz_up"]) < 0.3) & (alt > lo) & (alt < hi)
        if m.sum() < 5:
            add("Зависание", f"{target:g} м", "", "нет зависания", False)
            continue
        dur = t[m][-1] - t[m][0]
        h_true = alt_ref[m].mean()
        h_std = alt_ref[m].std()
        drift = float(np.sqrt(np.mean((d["east_m"][m] - d["east_m"][m].mean()) ** 2 +
                                      (d["north_m"][m] - d["north_m"][m].mean()) ** 2)))
        yaw_m = circ_mean(yaw_ref[m])
        yaw_px4 = circ_mean(d["yaw_deg_from_north"][m])
        add("Зависание", f"{target:g} м: высота ({ref_name}) {target:g} ± {TOL_ALT:g} м", "",
            f"{h_true:.2f} м (ошибка {h_true - target:+.2f} м, ±{h_std:.2f})",
            bool(abs(h_true - target) <= TOL_ALT and h_std <= TOL_HOVER_ALT_STD), h_true - target)
        add("Зависание", f"{target:g} м: уход по горизонтали ≤ {TOL_HOVER_DRIFT:g} м", "",
            f"{drift:.2f} м за {dur:.1f} с", bool(drift <= TOL_HOVER_DRIFT), drift)
        add("Зависание", f"{target:g} м: курс 0 ± {TOL_YAW:g}°", "",
            f"{angdiff(yaw_m, 0):+.1f}° ({ref_name})" + (f", PX4 {angdiff(yaw_px4, 0):+.1f}°" if truth is not None else ""),
            bool(abs(angdiff(yaw_m, 0)) <= TOL_YAW), angdiff(yaw_m, 0))

    # --- скорость ---
    add("Маршрут", f"скорость ≤ {SPEED_MAX:g} м/с", "", f"макс. {d['speed_h'].max():.2f} м/с",
        bool(d["speed_h"].max() <= SPEED_MAX), float(d["speed_h"].max()))

    # --- возврат и посадка ---
    end = len(t) - 1
    land_idx = np.where((t > t_off + 5) & (alt < 0.5))[0]
    li = land_idx[0] if len(land_idx) else end
    miss = math.hypot(d["east_m"][li], d["north_m"][li])
    add("Возврат и посадка", f"точка посадки ≤ {TOL_RETURN:g} м от старта", "", f"{miss:.2f} м", bool(miss <= TOL_RETURN), miss)
    seg = (t > t[li] - 6) & (t <= t[li])
    vmin = float(d["vz_up"][seg].min()) if seg.any() else 0.0
    add("Возврат и посадка", f"скорость снижения у земли ≤ {TOL_LAND_V:g} м/с", "", f"{-vmin:.2f} м/с",
        bool(-vmin <= TOL_LAND_V), -vmin)
    add("Возврат и посадка", "время взлёт — посадка", "", f"{t[li] - t_off:.0f} с", True, t[li] - t_off)

    # --- связь и камера ---
    g = d["gcs"]
    tg = float((g == 1).sum()) * np.median(np.diff(t)) if (g == 1).any() else 0.0
    after = bool(((g == 1) & (t > t_off)).any())
    add("Данные", "gcs_connection_lost только до взлёта", "", f"true {tg:.1f} с, после взлёта: {'да' if after else 'нет'}",
        not after, tg)
    fps = info.get("camera_fps_sim")
    add("Данные", "камера вниз ≥ 10 кадров/с (задано 15)", "", f"{fps:.1f} кадров/с" if fps else "нет данных (нет capture_info.json)",
        (fps >= 10) if fps else None, fps)

    # --- сверка PX4 с истиной ---
    if truth is not None:
        e0, n0, z0 = truth["east_m"][0], truth["north_m"][0], truth["up_m"][0]
        add("PX4 против Gazebo", "истина: начало записи в точке (0; 0; 0,035 м)", "",
            f"({e0:.2f}; {n0:.2f}; {z0:.3f} м)", bool(math.hypot(e0, n0) < 1.0 and abs(z0 - MODEL_Z) < 0.15), None)
        dz = (alt + MODEL_Z) - true_up
        hov = near_g & (alt > 7.0) & (d["speed_h"] < 0.35)
        add("PX4 против Gazebo", "высота PX4 + 0,035 м = истинная", "", f"среднее {dz[hov].mean():+.2f} м (на зависании); "
            f"на маршруте {dz[mask_flight & ~hov].mean():+.2f} м", bool(abs(dz[hov].mean()) <= 0.2), float(dz[hov].mean()))
        dy = np.array([angdiff(a, b) for a, b in zip(d["yaw_deg_from_north"], yaw_ref)])
        add("PX4 против Gazebo", "курс PX4 = истинный курс", "", f"среднее {dy[hov].mean():+.1f}° (на зависании); "
            f"до взлёта {dy[t < t_off - 1].mean():+.1f}°", bool(abs(dy[hov].mean()) <= 3.0), float(dy[hov].mean()))
    return M


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    runs = [Path(p).expanduser().resolve() for p in sys.argv[1:]]
    results = [metrics(r) for r in runs]
    L = []
    L.append("Сравнение ожидаемого и фактического поведения модели" + (f" ({len(runs)} запуска)" if len(runs) > 1 else ""))
    L.append("Запуски: " + ", ".join(r.name for r in runs))
    L.append("Допуски предварительные (согласовать с группой автопилота).")
    L.append("")
    group = None
    for k, row in enumerate(results[0]):
        if row[0] != group:
            group = row[0]
            L.append(f"[{group}]")
        marks = ["-- " if res[k][4] is None else ("ОК " if res[k][4] else "!! ") for res in results]
        got = " | ".join(res[k][3] for res in results)
        L.append(f"  {''.join(m if len(runs) > 1 else m for m in marks)}{row[1]}: {got}")
        if len(runs) > 1 and all(res[k][5] is not None for res in results):
            v = np.array([res[k][5] for res in results], dtype=float)
            L.append(f"       разброс между запусками: {v.max() - v.min():.2f} (мин {v.min():.2f}, макс {v.max():.2f})")
    bad = [(row[0], row[1]) for res in results for row in res if row[4] is False]
    L.append("")
    L.append(f"Отклонений: {len(bad)}" + ("" if not bad else " — " + "; ".join(sorted({f'{a}: {b}' for a, b in bad}))))
    text = "\n".join(L) + "\n"
    for r in runs:
        (r / "compare.txt").write_text(text, encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
