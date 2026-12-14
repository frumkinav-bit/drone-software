#!/usr/bin/env python3
"""
Запись данных для группы КЗ и журнал положения дрона (ROS 2). Запускается из scenario.sh
в окне с подключённым ROS 2 (source ros_env.sh).

Что делает:
  * сохраняет кадры камеры вниз в PNG, пока дрон завис над группой людей
    (малая скорость, не на земле, рядом с центром группы): frames/h10/, frames/h20/;
  * к каждому кадру пишет метку времени симуляции (из заголовка кадра) и положение дрона
    (оценка PX4, ENU) -> frames.csv;
  * весь полёт пишет положение дрона с метками времени симуляции (~10 Гц) -> drone_pose_log.csv;
  * следит за флагом gcs_connection_lost в /fmu/out/failsafe_flags;
  * измеряет частоту кадров камеры в симуляции -> capture_info.json.

    python3 cv_capture.py --out <папка запуска>      Остановить — Ctrl+C
"""
import argparse
import csv
import json
import math
import os
import sys
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, CameraInfo
from tf2_msgs.msg import TFMessage
from px4_msgs.msg import VehicleLocalPosition, FailsafeFlags

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cv_common import ned_to_enu, write_png, stage_of, is_hover, quat_to_heading_deg  # noqa: E402


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class Capture(Node):
    def __init__(self, out, truth_index=-1):
        super().__init__("cv_capture")
        self.out = out
        self.truth_index = truth_index      # номер дрона в списке поз Gazebo (мост теряет имена)
        self.truth_first = None
        for st in ("h10", "h20"):
            os.makedirs(os.path.join(out, "frames", st), exist_ok=True)
        self.pool = ThreadPoolExecutor(max_workers=1)

        self.clock = float("nan")
        self.pose = None               # (east, north, up, yaw_deg, vx_e, vy_n, vz_up, clock_at_rx)
        self.n_pose = 0
        self.gcs_lost = None
        self.gcs_lost_true = 0
        self.gcs_msgs = 0
        self.gcs_field_missing = False
        self.img_first = self.img_last = None
        self.img_count = 0
        self.counts = {"h10": 0, "h20": 0}
        self.ready_written = False
        self.wall_start = time.time()
        self.cam_info_saved = False
        self.truth = None              # (sim_time, east, north, up, heading_deg) — истина из Gazebo
        self.n_truth = 0
        self.truth_names = set()

        self.f_frames = open(os.path.join(out, "frames.csv"), "w", newline="", encoding="utf-8")
        self.w_frames = csv.writer(self.f_frames)
        self.w_frames.writerow(["file", "stage", "image_stamp_sim_s", "pose_clock_sim_s", "east_m", "north_m",
                                "alt_m", "yaw_deg_from_north", "vx_east", "vy_north", "vz_up",
                                "true_east_m", "true_north_m", "true_up_m", "true_heading_deg"])
        self.f_truth = open(os.path.join(out, "truth_pose.csv"), "w", newline="", encoding="utf-8")
        self.w_truth = csv.writer(self.f_truth)
        self.w_truth.writerow(["sim_time_s", "east_m", "north_m", "up_m", "yaw_deg_from_north"])
        self.f_pose = open(os.path.join(out, "drone_pose_log.csv"), "w", newline="", encoding="utf-8")
        self.w_pose = csv.writer(self.f_pose)
        self.w_pose.writerow(["sim_time_s", "east_m", "north_m", "alt_m", "yaw_deg_from_north",
                              "vx_east", "vy_north", "vz_up", "gcs_connection_lost"])

        px4_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                             history=HistoryPolicy.KEEP_LAST, depth=10)
        img_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=3)
        self.create_subscription(Clock, "/clock", self.on_clock, 10)
        self.create_subscription(Image, "/camera/down/image", self.on_image, img_qos)
        self.create_subscription(CameraInfo, "/camera/down/camera_info", self.on_cam_info, 5)
        self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position_v1", self.on_pose, px4_qos)
        self.create_subscription(FailsafeFlags, "/fmu/out/failsafe_flags", self.on_failsafe, px4_qos)
        self.create_subscription(TFMessage, "/sim/pose_info", self.on_truth,
                                 QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, depth=50))
        self.create_timer(1.0, self.on_timer)
        self.get_logger().info("Жду данные: /clock, камера, положение PX4...")

    # --- приём ---
    def on_clock(self, msg):
        self.clock = stamp_s(msg.clock)

    def on_failsafe(self, msg):
        if not hasattr(msg, "gcs_connection_lost"):
            self.gcs_field_missing = True
            return
        v = bool(msg.gcs_connection_lost)
        self.gcs_lost = v
        self.gcs_msgs += 1
        self.gcs_lost_true += int(v)

    def on_cam_info(self, msg):
        if self.cam_info_saved:
            return
        self.cam_info_saved = True
        info = {"width": msg.width, "height": msg.height, "frame_id": msg.header.frame_id,
                "K": list(msg.k), "P": list(msg.p), "D": list(msg.d), "distortion_model": msg.distortion_model}
        with open(os.path.join(self.out, "camera_info.json"), "w", encoding="utf-8") as f:
            json.dump(info, f, indent=2)

    def on_truth(self, msg):
        """Истинное положение модели из Gazebo (поза объекта project_quad в мире ENU).

        Мост ros_gz_bridge теряет имена объектов (child_frame_id пустой), поэтому дрон берётся по номеру
        в списке поз (--truth-index); порядок в списке не меняется, пока не меняется мир. Если номер не
        задан — ищется по имени (работает только там, где имена сохраняются).
        """
        cand = []
        if 0 <= self.truth_index < len(msg.transforms):
            cand = [msg.transforms[self.truth_index]]
        elif self.truth_index < 0:
            for tr in msg.transforms:
                name = tr.child_frame_id
                if name == "project_quad" or name.endswith("/project_quad") or name.endswith("::project_quad"):
                    cand = [tr]
                    break
                elif len(self.truth_names) < 40:
                    self.truth_names.add(name)
        for tr in cand:
            q = tr.transform.rotation
            v = tr.transform.translation
            # метка времени в TFMessage от моста — время компьютера, а не симуляции (проверено 6 декабря),
            # поэтому берём время симуляции из /clock на момент приёма сообщения
            t = self.clock if not math.isnan(self.clock) else stamp_s(tr.header.stamp)
            self.truth = (t, v.x, v.y, v.z, quat_to_heading_deg(q.x, q.y, q.z, q.w))
            if self.truth_first is None:
                self.truth_first = [round(t, 3), round(v.x, 3), round(v.y, 3), round(v.z, 3)]
            self.n_truth += 1
            if self.n_truth % 5 == 0:          # ~52 Гц -> ~10 Гц
                self.w_truth.writerow([f"{t:.3f}", f"{v.x:.3f}", f"{v.y:.3f}", f"{v.z:.3f}", f"{self.truth[4]:.2f}"])

    def on_pose(self, msg):
        e, n, up = ned_to_enu(msg.x, msg.y, msg.z)
        ve, vn, vu = ned_to_enu(msg.vx, msg.vy, msg.vz)
        yaw = math.degrees(msg.heading) % 360.0
        self.pose = (e, n, up, yaw, ve, vn, vu, self.clock)
        self.n_pose += 1
        if self.n_pose % 4 == 0:      # ~38 Гц -> ~10 Гц
            self.w_pose.writerow([f"{self.clock:.3f}", f"{e:.3f}", f"{n:.3f}", f"{up:.3f}", f"{yaw:.1f}",
                                  f"{ve:.3f}", f"{vn:.3f}", f"{vu:.3f}",
                                  "" if self.gcs_lost is None else int(self.gcs_lost)])

    def on_image(self, msg):
        t = stamp_s(msg.header.stamp)
        if self.img_first is None:
            self.img_first = t
        self.img_last = t
        self.img_count += 1
        if self.pose is None:
            return
        e, n, up, yaw, ve, vn, vu, pclock = self.pose
        if not is_hover(math.hypot(ve, vn), vu, up, e, n):
            return
        stage = stage_of(up)
        self.counts[stage] += 1
        name = f"frames/{stage}/f_{self.counts[stage]:04d}.png"
        self.w_frames.writerow([name, stage, f"{t:.3f}", f"{pclock:.3f}", f"{e:.3f}", f"{n:.3f}",
                                f"{up:.3f}", f"{yaw:.1f}", f"{ve:.3f}", f"{vn:.3f}", f"{vu:.3f}"]
                               + ([f"{self.truth[1]:.3f}", f"{self.truth[2]:.3f}", f"{self.truth[3]:.3f}",
                                   f"{self.truth[4]:.2f}"] if self.truth else ["", "", "", ""]))
        data = np.array(msg.data, dtype=np.uint8, copy=True)
        w, h, step, enc = msg.width, msg.height, msg.step, msg.encoding
        self.pool.submit(self.save, os.path.join(self.out, name), data, w, h, step, enc)

    def save(self, path, data, w, h, step, enc):
        try:
            img = data.reshape(h, step)[:, : w * 3].reshape(h, w, 3)
            if enc == "bgr8":
                img = img[:, :, ::-1]
            write_png(path, np.ascontiguousarray(img))
        except Exception as exc:       # не роняем запись из-за одного кадра
            self.get_logger().error(f"Не удалось сохранить {path}: {exc}")

    def on_timer(self):
        if not self.ready_written and self.img_count > 0 and self.pose is not None and not math.isnan(self.clock):
            self.ready_written = True
            open(os.path.join(self.out, ".capture_ready"), "w").close()
            self.get_logger().info("Данные идут. Можно запускать миссию.")

    # --- завершение ---
    def finish(self):
        self.pool.shutdown(wait=True)
        self.f_frames.close()
        self.f_pose.close()
        self.f_truth.close()
        fps = None
        if self.img_count > 1 and self.img_last > self.img_first:
            fps = (self.img_count - 1) / (self.img_last - self.img_first)
        info = {
            "camera_images_total": self.img_count,
            "camera_fps_sim": fps,
            "frames_saved": self.counts,
            "failsafe_flags_msgs": self.gcs_msgs,
            "gcs_connection_lost_true_msgs": self.gcs_lost_true,
            "gcs_connection_lost_last": self.gcs_lost,
            "gcs_field_missing_in_msg": self.gcs_field_missing,
            "truth_index": self.truth_index,
            "truth_first_pose_t_x_y_z": self.truth_first,
            "truth_msgs": self.n_truth,
            "truth_other_frame_names": sorted(self.truth_names),
            "wall_seconds": round(time.time() - self.wall_start, 1),
        }
        with open(os.path.join(self.out, "capture_info.json"), "w", encoding="utf-8") as f:
            json.dump(info, f, ensure_ascii=False, indent=2)
        self.get_logger().info(f"Сохранено кадров: h10 — {self.counts['h10']}, h20 — {self.counts['h20']}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--truth-index", type=int, default=-1,
                    help="номер дрона в списке поз /sim/pose_info (определяет scenario.sh)")
    args = ap.parse_args()
    rclpy.init()
    node = Capture(args.out, args.truth_index)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.finish()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
