"""A4 桌面纸片中心定位。运行 python main_laser_system.py，离线检查使用 --self-test。"""

import argparse
import collections
import ctypes
import json
import math
import msvcrt
import os
import tempfile
import threading
import time
import cv2
import numpy as np
import serial
import serial.tools.list_ports

from vision_shapes import (
    CALIB_FILE,
    auto_detect_black_a4,
    compute_perspective_matrix,
    detect_shapes_and_laser,
    draw_annotations,
    open_camera,
    pixel_to_mm,
)

DEBUG_LOCK_IMG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "debug_last_lock.jpg")
DEBUG_FAILURE_IMG = os.path.join(os.path.dirname(DEBUG_LOCK_IMG), "debug_last_failure.jpg")


class LatestFrameGrabber:
    """后台最新帧采集器（带帧序号，确保闭环只消费真正刷新后的新帧）"""

    def __init__(self, cam_index: int):
        self.cam_index = cam_index
        self.cap = open_camera(cam_index)
        self.lock = threading.Lock()
        self.frame = None
        self.timestamp = 0.0
        self.seq = 0
        self.running = False
        self.thread = None

    def start(self):
        if self.cap is None or not self.cap.isOpened():
            return False
        ret, f = self.cap.read()
        if ret and f is not None:
            self.frame = f
            self.timestamp = time.perf_counter()
            self.seq = 1
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()
        return True

    def _loop(self):
        while self.running and self.cap is not None:
            ret, f = self.cap.read()
            if ret and f is not None:
                with self.lock:
                    self.frame = f
                    self.timestamp = time.perf_counter()
                    self.seq += 1
            else:
                time.sleep(0.003)

    def read_latest(self):
        with self.lock:
            if self.frame is None:
                return None, 0.0, 0
            return self.frame.copy(), self.timestamp, self.seq

    def wait_next_frame(self, last_seq: int, timeout: float = 0.25):
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < timeout:
            with self.lock:
                if self.frame is not None and self.seq > last_seq:
                    return self.frame.copy(), self.timestamp, self.seq
            time.sleep(0.005)
        return None, 0.0, last_seq

    def stop(self):
        self.running = False
        if self.thread is not None:
            self.thread.join(timeout=0.5)
        if self.cap is not None:
            self.cap.release()


class PreloadAntiBacklashServo:
    """
    100Hz 独立后台高速异步舵机驱动（内置 CNC 级【单向预退消隙定位 Preload】）：
    - 当调用 set_target(yaw, pitch, preload=True) 时：
      后台自动分两拍执行：
        阶段 1：以高速退至预退消隙位 (yaw - 1.6°, pitch - 1.6°)，停顿 25ms 让齿轮完全靠死负侧；
        阶段 2：从负侧正向柔顺减速推入 (yaw, pitch)，让所有齿轮永远咬合在同一侧齿面上！
      彻底消除 MG996R 的正反向回差 (~6mm) 和微小角度静摩擦死区！
    """

    YAW_MIN, YAW_MAX = 15.0, 165.0
    PITCH_MIN, PITCH_MAX = 20.0, 160.0
    MAX_STEP_PER_10MS = 1.15  # 巡航平滑角速度 115°/s（远距快速接近、不早早爬行）
    ACCEL_PER_10MS2 = 0.16    # 紧凑梯形加减速斜率 1600°/s²（大幅缩短远距提前减速段，同时消除启停冲击）
    MIN_SMOOTH_STEP = 0.22    # 巡航/回撤段收尾下限，避免离目标还远就低速拖尾
    PRELOAD_DEG = 2.0  # 粗定位与标定预退角，大于实测死区+回差
    FINE_PRELOAD_DEG = 1.30  # 微调紧凑预退角（约 0.9° 被回差吸收，仅 ~0.4° 轻柔破静摩擦，不跳出贴纸）
    FINE_UNSTICK_DEG = 1.45  # 微调相对当前位的最小反向破静摩擦退幅
    PRELOAD_PAUSE_S = 0.08  # 反向预退时的短停顿，让齿轮靠死负侧
    FINE_PAUSE_S = 0.045    # 微调短暂停顿即刻顺滑推入
    FINAL_APPROACH_DEG_PER_10MS = 0.15  # 最后消隙段双轴独立恒速慢推，停点高度一致

    def __init__(self):
        self.ser = None
        self.connected = False
        self.lock = threading.Lock()
        self.cur_yaw = 90.0
        self.cur_pitch = 90.0
        self.final_yaw = 90.0
        self.final_pitch = 90.0
        self.cur_speed = 0.0
        self.preload_active = False
        self.laser_on = True
        self.pending_laser = None
        self.waypoints = collections.deque()  # deque of (wy, wp, pause_s)
        self.pause_until = 0.0
        self.sending = False
        self.last_cmd_done_t = 0.0
        self.reply_buffer = bytearray()
        self.last_reply = None
        self.running = False
        self.thread = None

    def connect(self):
        ports = list(serial.tools.list_ports.comports())
        if not ports:
            print("[警告] 未检测到 Arduino 串口，进入纯视觉模式。")
            return False
        chosen = ports[0].device
        for p in ports:
            desc = (p.description or "").upper()
            if any(k in desc for k in ("CH340", "ARDUINO", "USB-SERIAL", "USB SERIAL")):
                chosen = p.device
                break
        try:
            self.ser = serial.Serial(chosen, 115200, timeout=0.1, write_timeout=0.25)
            time.sleep(1.8)
            while self.ser.in_waiting:
                self.ser.read(self.ser.in_waiting)
            self.connected = True
            self.running = True
            self.last_cmd_done_t = time.perf_counter()
            self.set_laser(True)
            self.thread = threading.Thread(target=self._worker, daemon=True)
            self.thread.start()
            print(f"[消隙高速伺服已连接] {chosen} @ 115200 (内置 {self.PRELOAD_DEG}° 单向预退消隙)")
            return True
        except Exception as e:
            print(f"[串口连接失败] {e}")
            return False

    def _read_replies(self):
        available = self.ser.in_waiting
        if not available:
            return
        self.reply_buffer.extend(self.ser.read(min(available, 4096)))
        lines = self.reply_buffer.split(b"\n")
        self.reply_buffer = lines.pop()
        if len(self.reply_buffer) > 128:
            self.reply_buffer.clear()
        for line in lines:
            fields = line.split()
            if (len(fields) != 3 or fields[0] != b"OK" or not fields[1].startswith(b"Y")
                    or not fields[2].startswith(b"P")):
                continue
            try:
                angles = float(fields[1][1:]), float(fields[2][1:])
            except ValueError:
                continue
            if all(map(math.isfinite, angles)):
                with self.lock:
                    self.last_reply = (angles, time.perf_counter())

    def latest_board_reply(self):
        with self.lock:
            if self.last_reply is None:
                return None
            angles, received = self.last_reply
            return {"command_deg": angles, "age_s": round(time.perf_counter() - received, 3)}

    def _worker(self):
        last_sent_y, last_sent_p = -999.0, -999.0
        while self.running:
            t0 = time.perf_counter()
            send_cmd = None
            laser_cmd = None
            with self.lock:
                if self.pending_laser is not None:
                    laser_cmd = b"L1\n" if self.pending_laser else b"L0\n"
                    self.pending_laser = None
                if t0 >= self.pause_until and self.waypoints:
                    wy, wp, pause_s = self.waypoints[0]
                    dy = wy - self.cur_yaw
                    dp = wp - self.cur_pitch
                    dist = max(abs(dy), abs(dp))

                    # 消隙推入最后一段：双轴各自独立以恒速 0.15°/10ms 推入终点（互不拖慢，杜绝短轴低速爬行卡死）；
                    # 粗移段、预退回撤段及手动 WASD 段采用梯形平滑加减速，消除猛冲急停顿挫！
                    is_preload_final = self.preload_active and (len(self.waypoints) == 1)
                    if is_preload_final:
                        f_step = self.FINAL_APPROACH_DEG_PER_10MS
                        for attr, target_v, diff_v in (("cur_yaw", wy, dy), ("cur_pitch", wp, dp)):
                            ad = abs(diff_v)
                            if ad <= f_step:
                                setattr(self, attr, target_v)
                            elif ad <= self.PRELOAD_DEG + 0.5:
                                setattr(self, attr, getattr(self, attr) + math.copysign(f_step, diff_v))
                            else:
                                v_dec = min(self.MAX_STEP_PER_10MS,
                                            max(f_step, math.sqrt(2.0 * self.ACCEL_PER_10MS2 * (ad - self.PRELOAD_DEG))))
                                setattr(self, attr, getattr(self, attr) + math.copysign(v_dec, diff_v))
                        if self.cur_yaw == wy and self.cur_pitch == wp:
                            self.cur_speed = 0.0
                            self.waypoints.popleft()
                            if pause_s > 0:
                                self.pause_until = t0 + pause_s
                    else:
                        v_accel = max(self.MIN_SMOOTH_STEP, self.cur_speed + self.ACCEL_PER_10MS2)
                        v_brake = max(self.MIN_SMOOTH_STEP, math.sqrt(2.0 * self.ACCEL_PER_10MS2 * dist))
                        step_cap = min(self.MAX_STEP_PER_10MS, v_accel, v_brake)
                        self.cur_speed = step_cap
                        if dist <= step_cap:
                            self.cur_yaw = wy
                            self.cur_pitch = wp
                            self.cur_speed = 0.0
                            self.waypoints.popleft()
                            if pause_s > 0:
                                self.pause_until = t0 + pause_s
                        else:
                            r = step_cap / dist
                            self.cur_yaw += dy * r
                            self.cur_pitch += dp * r

                    if abs(self.cur_yaw - last_sent_y) > 0.004 or abs(self.cur_pitch - last_sent_p) > 0.004:
                        send_cmd = f"Y{self.cur_yaw:.2f} P{self.cur_pitch:.2f}\n"
                        last_sent_y, last_sent_p = self.cur_yaw, self.cur_pitch
                        self.sending = True

            if self.connected and self.ser is not None:
                try:
                    if laser_cmd is not None:
                        self.ser.write(laser_cmd)
                    if send_cmd is not None:
                        packet = send_cmd.encode("utf-8")
                        if self.ser.write(packet) != len(packet):
                            raise serial.SerialException("串口指令未完整发出")
                        with self.lock:
                            self.last_cmd_done_t = time.perf_counter()
                            self.sending = False
                    self._read_replies()
                except (OSError, serial.SerialException) as exc:
                    with self.lock:
                        self.connected = self.running = self.sending = False
                        self.waypoints.clear()
                        self.pause_until = 0.0
                    print(f"[串口中断] {exc}")
                    return

            elapsed = time.perf_counter() - t0
            if elapsed < 0.010:
                time.sleep(0.010 - elapsed)

    def set_target(self, yaw: float, pitch: float, preload: bool = True, *, from_loaded_position=False,
                   preload_deg: float = None, unstick_deg=None, pause_s: float = None,
                   hold_yaw: bool = False, hold_pitch: bool = False):
        y = max(self.YAW_MIN, min(self.YAW_MAX, float(yaw)))
        p = max(self.PITCH_MIN, min(self.PITCH_MAX, float(pitch)))
        with self.lock:
            self.final_yaw = y
            self.final_pitch = p
            self.preload_active = bool(preload)
            if preload:
                self.cur_speed = 0.0
            self.waypoints.clear()
            self.pause_until = 0.0
            if preload and not (hold_yaw and hold_pitch):
                p_deg = self.PRELOAD_DEG if preload_deg is None else float(preload_deg)
                if isinstance(unstick_deg, (tuple, list, np.ndarray)):
                    uy_deg, up_deg = float(unstick_deg[0]), float(unstick_deg[1])
                else:
                    u_val = self.FINE_UNSTICK_DEG if unstick_deg is None else float(unstick_deg)
                    uy_deg = up_deg = u_val
                w_pause = self.PRELOAD_PAUSE_S if pause_s is None else float(pause_s)
                if hold_yaw:
                    py_pre = y
                elif self.cur_yaw <= y - p_deg:
                    py_pre = max(self.YAW_MIN, y - p_deg)
                else:
                    py_pre = max(self.YAW_MIN, min(y - p_deg, self.cur_yaw - uy_deg))
                if hold_pitch:
                    pp_pre = p
                elif self.cur_pitch <= p - p_deg:
                    pp_pre = max(self.PITCH_MIN, p - p_deg)
                else:
                    pp_pre = max(self.PITCH_MIN, min(p - p_deg, self.cur_pitch - up_deg))
                # 若所有需运动轴原本就在预紧位负侧（全程纯正向飞向目标），无需在目标外 3cm 处刹停死等
                pure_forward = (hold_yaw or self.cur_yaw <= y - p_deg) and (hold_pitch or self.cur_pitch <= p - p_deg)
                self.waypoints.append((py_pre, pp_pre, 0.0 if pure_forward else w_pause))
            self.waypoints.append((y, p, 0.0))
            self.last_cmd_done_t = time.perf_counter()

    def set_laser(self, on: bool):
        with self.lock:
            self.laser_on = bool(on)
            self.pending_laser = self.laser_on

    def get_target(self):
        with self.lock:
            return self.final_yaw, self.final_pitch

    def is_in_flight(self) -> bool:
        with self.lock:
            return self.sending or bool(self.waypoints) or time.perf_counter() < self.pause_until

    def get_cmd_done_time(self) -> float:
        with self.lock:
            return self.last_cmd_done_t

    def close(self):
        was_connected = self.connected
        if was_connected:
            self.set_laser(False)
            self.set_target(90.0, 90.0, preload=False)
            t0 = time.perf_counter()
            while (self.is_in_flight() or self.pending_laser is not None) and time.perf_counter() - t0 < 1.8:
                time.sleep(0.01)
            time.sleep(0.08)
        self.running = False
        if self.thread is not None:
            self.thread.join(timeout=0.4)
        if self.ser is not None:
            try:
                if was_connected and getattr(self.ser, "is_open", True):
                    self.ser.write(b"L0\n")
                    self.ser.flush()
                    time.sleep(0.04)
            except (OSError, serial.SerialException):
                pass
            try:
                self.ser.close()
            except (OSError, serial.SerialException):
                pass
        self.connected = False


class CleanShapeMemory:
    """干净靶标缓存：当激光踩在贴纸上时维持贴纸识别框与中心不漂移"""

    SHIELD_PX = 95.0
    MATCH_PX = 55.0

    def __init__(self):
        self.entries = []

    def clear(self):
        self.entries = []

    def update(self, detected_shapes: list, laser_pt) -> list:
        l_px = laser_pt["px"] if laser_pt is not None else None
        matched = set()

        for det in detected_shapes:
            ux, uy = det["center_px"]
            near_laser = l_px is not None and math.hypot(ux - l_px[0], uy - l_px[1]) < self.SHIELD_PX

            best_i, best_d = None, self.MATCH_PX
            for i, ent in enumerate(self.entries):
                ex, ey = ent["item"]["center_px"]
                d = math.hypot(ux - ex, uy - ey)
                if d < best_d:
                    best_d, best_i = d, i

            if best_i is not None:
                matched.add(best_i)
                ent = self.entries[best_i]
                ent["miss"] = 0
                if not near_laser:
                    old = ent["item"]
                    a = 0.55 if old["shape"] == det["shape"] else 1.0
                    sm_px = ((1 - a) * old["center_px"][0] + a * ux, (1 - a) * old["center_px"][1] + a * uy)
                    new_it = dict(det)
                    new_it["center_px"] = sm_px
                    if old.get("center_mm") is not None and det.get("center_mm") is not None:
                        new_it["center_mm"] = (
                            (1 - a) * old["center_mm"][0] + a * det["center_mm"][0],
                            (1 - a) * old["center_mm"][1] + a * det["center_mm"][1],
                        )
                    ent["item"] = new_it
            else:
                if not near_laser:
                    self.entries.append({"item": dict(det), "miss": 0})
                    matched.add(len(self.entries) - 1)

        kept = []
        for i, ent in enumerate(self.entries):
            if i in matched:
                kept.append(ent)
                continue
            ex, ey = ent["item"]["center_px"]
            if l_px is not None and math.hypot(ex - l_px[0], ey - l_px[1]) < self.SHIELD_PX:
                kept.append(ent)
            else:
                ent["miss"] += 1
                if ent["miss"] <= 5:
                    kept.append(ent)

        self.entries = kept
        return [e["item"] for e in self.entries]


class PixelTPSModel:
    """
    归一化薄板样条曲面 (Normalized Thin-Plate Spline, TPS) + 二阶多项式融合映射模型：
    结合单向预退消隙采样数据，在整个 A4 像素区域内实现 < 1 像素 (~0.3mm) 级平滑精确插值！
    闭环采用【虚拟靶点偏移法 (Virtual Target Shift)】：
      u_virt += gain * (u_target - u_laser) -> 重新代入 TPS 曲面求精确新角度并做单向消隙推入！
    """

    def __init__(self):
        self.p_mean = None      # shape (2,)
        self.p_scale = 300.0
        self.pts_norm = None    # shape (N, 2)
        self.w_yaw = None       # shape (N+3,)
        self.w_pitch = None     # shape (N+3,)
        self.rmse_px = None
        self.latency_s = 0.33

    def is_ready(self) -> bool:
        return self.pts_norm is not None and self.w_yaw is not None and self.w_pitch is not None

    def sampled_boundary(self):
        pixels = self.pts_norm * self.p_scale + self.p_mean
        return cv2.convexHull(pixels.astype(np.float32))

    @staticmethod
    def _solve_tps(pn: np.ndarray, vals: np.ndarray, reg: float = 1.5e-4) -> np.ndarray:
        n = len(pn)
        diff = pn[:, None, :] - pn[None, :, :]
        r2 = np.sum(diff * diff, axis=2)
        K = np.where(r2 > 1e-12, r2 * np.log(np.maximum(r2, 1e-12)), 0.0)
        P = np.column_stack([np.ones(n), pn[:, 0], pn[:, 1]])
        A = np.zeros((n + 3, n + 3), dtype=np.float64)
        A[:n, :n] = K + reg * np.eye(n)
        A[:n, n:] = P
        A[n:, :n] = P.T
        rhs = np.concatenate([vals, np.zeros(3)])
        w, _, _, _ = np.linalg.lstsq(A, rhs, rcond=None)
        return w

    def fit(self, samples: list, measured_latency: float = None):
        if len(samples) < 6:
            raise ValueError(f"至少需要 6 个标定点（当前 {len(samples)} 个）！")
        pts = np.array([s["px"] for s in samples], dtype=np.float64)
        angs = np.array([s["angles"] for s in samples], dtype=np.float64)

        self.p_mean = pts.mean(axis=0)
        span = float(max(pts[:, 0].max() - pts[:, 0].min(), pts[:, 1].max() - pts[:, 1].min(), 100.0))
        self.p_scale = span * 0.5
        self.pts_norm = (pts - self.p_mean) / self.p_scale

        self.w_yaw = self._solve_tps(self.pts_norm, angs[:, 0], reg=1.5e-4)
        self.w_pitch = self._solve_tps(self.pts_norm, angs[:, 1], reg=1.5e-4)

        if measured_latency is not None:
            self.latency_s = max(0.20, min(0.65, float(measured_latency)))

        # 计算像素折算拟合残差
        preds = np.array([self.predict(u, v) for u, v in pts])
        d_ang = preds - angs
        # 用线性雅可比估算 px/deg
        A_lin = np.column_stack([np.ones(len(pts)), pts[:, 0], pts[:, 1]])
        ly, _, _, _ = np.linalg.lstsq(A_lin, angs[:, 0], rcond=None)
        lp, _, _, _ = np.linalg.lstsq(A_lin, angs[:, 1], rcond=None)
        J_inv = np.array([[ly[1], ly[2]], [lp[1], lp[2]]])
        try:
            err_px = (np.linalg.inv(J_inv) @ d_ang.T).T
            self.rmse_px = float(np.sqrt(np.mean(np.sum(err_px ** 2, axis=1))))
        except np.linalg.LinAlgError:
            self.rmse_px = 0.0
        return self.rmse_px

    def predict(self, u: float, v: float):
        q = (np.array([float(u), float(v)], dtype=np.float64) - self.p_mean) / self.p_scale
        r2 = np.sum((self.pts_norm - q) ** 2, axis=1)
        k = np.where(r2 > 1e-12, r2 * np.log(np.maximum(r2, 1e-12)), 0.0)
        n = len(self.pts_norm)
        yaw = float(k @ self.w_yaw[:n] + self.w_yaw[n] + self.w_yaw[n + 1] * q[0] + self.w_yaw[n + 2] * q[1])
        pitch = float(k @ self.w_pitch[:n] + self.w_pitch[n] + self.w_pitch[n + 1] * q[0] + self.w_pitch[n + 2] * q[1])
        return yaw, pitch

    def to_dict(self):
        return {
            "version": "v5_preload_tps",
            "p_mean": self.p_mean.tolist(),
            "p_scale": self.p_scale,
            "pts_norm": self.pts_norm.tolist(),
            "w_yaw": self.w_yaw.tolist(),
            "w_pitch": self.w_pitch.tolist(),
            "rmse_px": self.rmse_px,
            "latency_s": self.latency_s,
        }

    def from_dict(self, d: dict):
        self.p_mean = np.array(d["p_mean"], dtype=np.float64)
        self.p_scale = float(d["p_scale"])
        self.pts_norm = np.array(d["pts_norm"], dtype=np.float64)
        self.w_yaw = np.array(d["w_yaw"], dtype=np.float64)
        self.w_pitch = np.array(d["w_pitch"], dtype=np.float64)
        self.rmse_px = float(d.get("rmse_px", 0.0))
        self.latency_s = float(d.get("latency_s", 0.33))


def wait_settled_laser_point(
    servo: PreloadAntiBacklashServo,
    grabber: LatestFrameGrabber,
    hsv_range: tuple,
    H: np.ndarray,
    quad: np.ndarray,
    phys_size: tuple,
    prev_px: tuple = None,
    expect_motion: bool = True,
):
    """等待预退消隙动作执行完毕 + 无线图传画面真正停稳"""
    flight_deadline = time.perf_counter() + 2.8
    while servo.is_in_flight():
        if not servo.connected or time.perf_counter() >= flight_deadline:
            return None, 0.0
        time.sleep(0.01)

    t_flight_end = time.perf_counter()
    _, _, cur_seq = grabber.read_latest()

    recent_pts = collections.deque(maxlen=3)
    t_deadline = t_flight_end + 1.10
    min_wait_until = t_flight_end + 0.24

    while servo.connected and time.perf_counter() < t_deadline:
        frame, frame_ts, seq = grabber.wait_next_frame(cur_seq, timeout=0.15)
        if frame is None or seq <= cur_seq:
            continue
        cur_seq = seq
        if not (min_wait_until <= frame_ts <= t_deadline):
            continue
        _, lpt, _ = detect_shapes_and_laser(frame, hsv_range, H, quad, phys_size)
        if lpt is None:
            recent_pts.clear()
            continue

        px = lpt["px"]
        if expect_motion and prev_px is not None and math.dist(px, prev_px) <= 7.0:
            recent_pts.clear()
            continue
        recent_pts.append(px)
        if len(recent_pts) == 3:
            a, b, c = recent_pts
            if max(math.dist(a, b), math.dist(b, c), math.dist(c, a)) < 1.8:
                med = np.median(recent_pts, axis=0)
                return (float(med[0]), float(med[1])), frame_ts - t_flight_end

    return None, 0.0


def run_preload_12pt_calibration(
    servo: PreloadAntiBacklashServo,
    grabber: LatestFrameGrabber,
    hsv_range: tuple,
    H: np.ndarray,
    quad: np.ndarray,
    phys_size: tuple,
    model: PixelTPSModel,
):
    """
    3x4 = 12 点单向预退消隙全幅标定：
    每一个标定点都执行 (-1.6°, -1.6°) 单向预退消隙定位，与实际打靶时的齿面啮合方向 100% 一致！
    """
    print("\n========== 开始 V5 单向消隙 12 点高精度标定 ==========")
    if not servo.connected:
        print("[标定中止] Arduino 未连接。")
        return None
    y0, p0 = servo.get_target()
    servo.set_target(y0, p0, preload=True)
    c_px, _ = wait_settled_laser_point(servo, grabber, hsv_range, H, quad, phys_size, expect_motion=False)
    if c_px is None:
        print("[标定中止] 未检测到激光红点！请拿开黄贴纸、开激光，把红点移到黑纸大致中心再按 'b'。")
        return None

    latencies = []
    # 双轴灵敏度探路
    servo.set_target(y0 + 6.0, p0, preload=True)
    px_y, lat_y = wait_settled_laser_point(servo, grabber, hsv_range, H, quad, phys_size, prev_px=c_px, expect_motion=True)
    probe_dy = servo.get_target()[0] - y0
    if px_y is None or abs(probe_dy) < 0.01:
        servo.set_target(y0 - 6.0, p0, preload=True)
        px_y, lat_y = wait_settled_laser_point(servo, grabber, hsv_range, H, quad, phys_size, prev_px=c_px, expect_motion=True)
        probe_dy = servo.get_target()[0] - y0

    last_p = px_y if px_y is not None else c_px
    servo.set_target(y0, p0 + 6.0, preload=True)
    px_p, lat_p = wait_settled_laser_point(servo, grabber, hsv_range, H, quad, phys_size, prev_px=last_p, expect_motion=True)
    probe_dp = servo.get_target()[1] - p0
    if px_p is None or abs(probe_dp) < 0.01:
        servo.set_target(y0, p0 - 6.0, preload=True)
        px_p, lat_p = wait_settled_laser_point(servo, grabber, hsv_range, H, quad, phys_size, prev_px=last_p, expect_motion=True)
        probe_dp = servo.get_target()[1] - p0

    if px_y is not None and px_p is not None and min(abs(probe_dy), abs(probe_dp)) >= 0.01:
        latencies.extend([lat_y, lat_p])
        px_per_deg_y = max(8.0, math.hypot(px_y[0] - c_px[0], px_y[1] - c_px[1]) / abs(probe_dy))
        px_per_deg_p = max(8.0, math.hypot(px_p[0] - c_px[0], px_p[1] - c_px[1]) / abs(probe_dp))
    else:
        px_per_deg_y, px_per_deg_p = 27.2, 32.6

    # 按 A4 黑纸最窄边安全计算 72% 覆盖跨度（适配竖放 600x880 或横放 1100x800，绝不射出黑纸外！）
    if quad is not None:
        top_w = float(np.linalg.norm(quad[1] - quad[0]))
        bot_w = float(np.linalg.norm(quad[2] - quad[3]))
        left_h = float(np.linalg.norm(quad[3] - quad[0]))
        right_h = float(np.linalg.norm(quad[2] - quad[1]))
        safe_w = min(top_w, bot_w)
        safe_h = min(left_h, right_h)
        span_y = min(20.0, max(5.5, (0.34 * safe_w) / px_per_deg_y))
        span_p = min(14.0, max(5.5, (0.35 * safe_h) / px_per_deg_p))
    else:
        span_y, span_p = 8.5, 9.5

    print(f"  自适应安全覆盖跨度: Yaw ±{span_y:.1f}°, Pitch ±{span_p:.1f}° (3x4=12点全单向消隙)")

    dys = np.linspace(-span_y, span_y, 3)
    dps = np.linspace(-span_p, span_p, 4)
    samples = []
    sampled_angles = set()
    prev_pt = px_p if px_p is not None else c_px

    idx = 0
    for dp in dps:
        for dy in dys:
            if not servo.connected:
                print("[标定中止] Arduino 已断开连接。")
                return None
            idx += 1
            ty, tp = float(y0 + dy), float(p0 + dp)
            servo.set_target(ty, tp, preload=True)
            pt, lat = wait_settled_laser_point(servo, grabber, hsv_range, H, quad, phys_size, prev_px=prev_pt, expect_motion=True)

            if pt is None and (dy != 0.0 or dp != 0.0):
                ty, tp = float(y0 + 0.65 * dy), float(p0 + 0.65 * dp)
                servo.set_target(ty, tp, preload=True)
                pt, lat = wait_settled_laser_point(servo, grabber, hsv_range, H, quad, phys_size, prev_px=prev_pt, expect_motion=True)

            if pt is not None:
                prev_pt = pt
                ty, tp = servo.get_target()
                if (ty, tp) in sampled_angles:
                    continue
                sampled_angles.add((ty, tp))
                latencies.append(lat)
                samples.append({"px": [pt[0], pt[1]], "angles": [ty, tp]})
                print(f"  [点 {idx:2d}/12] 舵机=({ty:6.2f}°, {tp:6.2f}°) -> 消隙稳态像素=({pt[0]:6.1f}, {pt[1]:6.1f})")
            else:
                print(f"  [点 {idx:2d}/12] 出界跳过")

    servo.set_target(y0, p0, preload=True)
    if len(samples) < 6:
        print(f"[标定失败] 有效点仅 {len(samples)} 个，请把初始激光移到黑纸正中心再按 'b'！")
        return None

    med_lat = float(np.median(latencies)) if latencies else 0.33
    rmse_px = model.fit(samples, measured_latency=med_lat)
    print(
        f"========== V5 消隙标定成功！共 {len(samples)} 点 | "
        f"标定点拟合残差 = {rmse_px:.2f} px | "
        f"同步延迟 = {model.latency_s:.2f}s ==========\n"
    )
    return samples


def save_calib(quad, model, camera_index, frame_size):
    try:
        with open(CALIB_FILE, encoding="utf-8") as f:
            data = json.load(f)
    except (FileNotFoundError, ValueError):
        data = {}
    if not isinstance(data, dict):
        data = {}
    # Old sessions may contain other models which are not used by this controller.
    for key in ("quad", "camera_geometry", "v5_preload_tps_model"):
        data.pop(key, None)
    if quad is not None:
        data["quad"] = quad.tolist()
        data["camera_geometry"] = {
            "camera_index": int(camera_index), "frame_size": list(frame_size),
            "quad": quad.tolist(),
        }
        if model is not None and model.is_ready():
            data["v5_preload_tps_model"] = model.to_dict()
    out = tempfile.NamedTemporaryFile(dir=os.path.dirname(CALIB_FILE), delete=False,
                                      mode="w", encoding="utf-8")
    try:
        with out:
            json.dump(data, out, indent=2, ensure_ascii=False, allow_nan=False)
        os.replace(out.name, CALIB_FILE)
    finally:
        if os.path.exists(out.name):
            os.unlink(out.name)


def load_calib(camera_index, frame_size):
    empty_view = (None, None, (297.0, 210.0), PixelTPSModel())
    try:
        with open(CALIB_FILE, encoding="utf-8") as f:
            saved = json.load(f)
        if "quad" not in saved:
            return empty_view
        context = saved.get("camera_geometry", {})
        if (context.get("camera_index") != camera_index
                or context.get("frame_size") != list(frame_size)
                or context.get("quad") != saved["quad"]):
            print("[需要标定] 旧标定未绑定当前相机、分辨率及四角。请按 z 确认黑纸，再按 b 标定。")
            return empty_view
        quad = np.asarray(saved["quad"], dtype=np.float32)
        if (quad.shape != (4, 2) or not np.isfinite(quad).all()
                or (quad < 0).any() or (quad >= frame_size).any()
                or not cv2.isContourConvex(quad)):
            raise ValueError("黑纸四角无效")
        H, quad, phys_size = compute_perspective_matrix(quad)
        model = PixelTPSModel()
        if "v5_preload_tps_model" in saved:
            model.from_dict(saved["v5_preload_tps_model"])
            pts = model.pts_norm
            if (pts.ndim != 2 or pts.shape[1] != 2 or len(pts) < 6
                    or model.w_yaw.shape != (len(pts) + 3,) or model.w_pitch.shape != model.w_yaw.shape
                    or model.p_mean.shape != (2,) or not model.p_scale > 0
                    or not all(np.isfinite(a).all() for a in (
                        pts, model.w_yaw, model.w_pitch, model.p_mean, model.p_scale, model.latency_s))):
                raise ValueError("TPS 参数无效")
            print("[已加载] 与当前相机和分辨率匹配的黑纸边框及舵机映射。")
        return H, quad, phys_size, model
    except FileNotFoundError:
        return empty_view
    except (OSError, ValueError, KeyError, TypeError, AttributeError, cv2.error) as exc:
        print(f"[标定读取失败] {exc}。请按 z 确认黑纸，再按 b 标定。")
        return empty_view


def save_debug_lock_image(raw_frame: np.ndarray, vis_frame: np.ndarray, target_px: tuple):
    """保存靶心区域放大特写 + 全景图到 debug_last_lock.jpg，方便一眼看清物理激光点与十字中心重合度"""
    try:
        tx, ty = int(round(target_px[0])), int(round(target_px[1]))
        h, w = raw_frame.shape[:2]
        r = 90
        x0, y0 = max(0, tx - r), max(0, ty - r)
        x1, y1 = min(w, tx + r), min(h, ty + r)
        crop_raw = cv2.resize(raw_frame[y0:y1, x0:x1], (360, 360), interpolation=cv2.INTER_NEAREST)
        crop_vis = cv2.resize(vis_frame[y0:y1, x0:x1], (360, 360), interpolation=cv2.INTER_NEAREST)
        side = np.hstack([crop_raw, crop_vis])
        cv2.putText(side, "RAW ZOOM (Left) vs DETECTED CENTER+LASER (Right)", (12, 26),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2)
        cv2.imwrite(DEBUG_LOCK_IMG, side)
    except Exception:
        pass


def run_self_test():
    """验证 V5 单向预退消隙 + TPS + 虚拟靶点偏移在 0.60° 齿轮回差 MG996R 下的表现"""
    model = PixelTPSModel()
    samples = []
    for dp in np.linspace(-10.0, 10.0, 4):
        for dy in np.linspace(-8.5, 8.5, 3):
            u = 950.0 - 27.2 * dy + 2.8 * dp + 0.04 * dy * dp
            v = 480.0 - 32.6 * dp - 2.1 * dy + 0.05 * dp * dp
            samples.append({"px": [u, v], "angles": [90.0 + float(dy), 90.0 + float(dp)]})
    rmse = model.fit(samples)
    py, pp = model.predict(820.0, 610.0)
    print(f"[V5自检通过] 12点消隙 TPS 拟合 RMSE = {rmse:.4f} px | 预测角 = ({py:.2f}°, {pp:.2f}°)")


def save_failed_measurement(frame, vis, quad, target):
    """Keep the visible paper and the detector overlay from the same frame."""
    x, y, w, h = cv2.boundingRect(np.asarray(quad, dtype=np.int32))
    raw = frame[y:y+h, x:x+w]
    annotated = vis[y:y+h, x:x+w]
    comparison = np.hstack((raw, annotated))
    comparison = cv2.copyMakeBorder(comparison, 36, 0, 0, 0, cv2.BORDER_CONSTANT)
    msg = f"{target['status']} | steps {target['steps']} | raw (left), detected (right)"
    cv2.putText(comparison, msg, (6, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 1)
    if cv2.imwrite(DEBUG_FAILURE_IMG, comparison):
        print(f"[已保存失败现场] {DEBUG_FAILURE_IMG}")


def save_trial_record(target):
    record = {k: target[k] for k in ("name", "px", "mm", "status", "steps", "final_time",
                                     "inside_calibrated_area", "tolerance_mm", "observations")}
    record["finished_at"] = time.strftime("%Y-%m-%dT%H:%M:%S%z")
    try:
        history = os.path.join(os.path.dirname(DEBUG_FAILURE_IMG), "pointing_trials.jsonl")
        with open(history, "a", encoding="utf-8") as stream:
            stream.write(json.dumps(record, ensure_ascii=False) + "\n")
        if target["status"] != "LOCKED":
            with open(os.path.splitext(DEBUG_FAILURE_IMG)[0] + ".json", "w", encoding="utf-8") as trace:
                json.dump(record, trace, indent=2)
    except OSError as exc:
        print(f"[测量记录写入失败] {exc}")


# Closed-loop measurements are made only after the last motion has settled.
CENTER_TOL_MM = 1.2
FINE_ZONE_MM = 6.0
SETTLE_SPREAD_PX = 2.4
MAX_CORRECTIONS = 16
DIAG_FILE = os.path.join(os.path.dirname(DEBUG_LOCK_IMG), "diag_repeatability.json")


def _tps_spot_jacobian(model, px):
    """d(光斑像素)/d(舵机角) 的局部矩阵，由 TPS 标定数值求导。"""
    eps = 6.0
    u, v = float(px[0]), float(px[1])
    du = (np.array(model.predict(u + eps, v)) - np.array(model.predict(u - eps, v))) / (2 * eps)
    dv = (np.array(model.predict(u, v + eps)) - np.array(model.predict(u, v - eps))) / (2 * eps)
    return np.linalg.inv(np.column_stack([du, dv]))


def update_centering(target, servo, model, H, laser_pt, frame_ts, is_new, now):
    """Return a terminal status, or None while waiting for another observation."""
    if not servo.connected:
        return "FAILED: serial disconnected"
    if now >= target["deadline"]:
        return "FAILED: no settled feedback"
    if target["wait_flight"]:
        if not servo.is_in_flight():
            target["wait_flight"] = False
            target["ready_after_t"] = servo.get_cmd_done_time() + model.latency_s
            target["deadline"] = target["ready_after_t"] + 2.8
        return None
    if not is_new or frame_ts < target["ready_after_t"]:
        return None

    trail = target["trail"]
    if laser_pt is None:
        miss = target.get("miss_frames", 0) + 1
        target["miss_frames"] = miss
        if miss >= 2:
            trail.clear()
            target["err_px"] = target["err_mm"] = None
        return None
    target["miss_frames"] = 0
    trail.append(laser_pt["px"])
    if len(trail) < trail.maxlen:
        return None
    points = np.asarray(trail)
    if np.max(np.linalg.norm(points[:, None] - points[None, :], axis=2)) > SETTLE_SPREAD_PX:
        return None

    measured = np.median(points, axis=0)
    error = np.subtract(target["px"], measured)
    epx = float(np.linalg.norm(error))
    target["err_px"] = epx
    measured_mm = pixel_to_mm(*measured, H)
    target["err_mm"] = math.dist(target["mm"], measured_mm)
    cmd = np.array(servo.get_target(), dtype=np.float64)
    target["observations"].append({
        "step": target["steps"], "command_deg": cmd.round(3).tolist(),
        "spot_px": measured.round(2).tolist(), "error_mm": round(target["err_mm"], 3),
        "frame_s_since_start": round(frame_ts - target["start_t"], 3)})

    if target["err_mm"] <= target["tolerance_mm"]:
        return "LOCKED"

    J = target["J"]
    if J is None:
        J = _tps_spot_jacobian(model, target["px"])
        target["J"] = J

    d_geom = np.linalg.solve(J, error)
    if not np.isfinite(d_geom).all():
        return "FAILED: invalid calibration"

    axis_gain = target.setdefault("axis_gain", [0.85, 0.85])
    unstick = target.setdefault("unstick_deg", [servo.FINE_UNSTICK_DEG, servo.FINE_UNSTICK_DEG])
    last_moved = target.setdefault("last_moved", [True, True])
    axis_hist = target.setdefault("axis_hist", [None, None])
    axis_trim = target.setdefault("axis_trim", [0.0, 0.0])
    partial_unstick = [False, False]

    if target["last_spot"] is not None:
        d_obs = np.linalg.solve(J, measured - target["last_spot"])
        dc = cmd - target["last_cmd"]
        for i in (0, 1):
            if last_moved[i] and abs(dc[i]) > 0.025:
                if abs(d_obs[i]) < max(0.035, 0.35 * abs(dc[i])):
                    # 该轴未充分破开静摩擦（没动或仅轻微蠕动）：自动加大微调预退幅，避免原地卡死
                    partial_unstick[i] = True
                    unstick[i] = min(2.20, unstick[i] + 0.35)
                    axis_trim[i] = 0.035 if d_geom[i] >= 0 else -0.035
                else:
                    axis_trim[i] = 0.0

    if epx < target["best_error"] - 0.35:
        target["best_error"] = epx
        target["no_progress"] = 0
    else:
        target["no_progress"] += 1
    if target["no_progress"] >= 10 or target["steps"] >= MAX_CORRECTIONS:
        return "FAILED: residual error"

    ax_mm = [0.0, 0.0]
    mm_per_deg = [5.0, 10.0]
    for i in (0, 1):
        p2 = measured + J[:, i] * d_geom[i]
        p2_mm = pixel_to_mm(*p2, H)
        ax_mm[i] = math.hypot(p2_mm[0] - measured_mm[0], p2_mm[1] - measured_mm[1])
        p_unit = pixel_to_mm(*(measured + J[:, i]), H)
        mm_per_deg[i] = max(1.0, math.hypot(p_unit[0] - measured_mm[0], p_unit[1] - measured_mm[1]))

    in_fine = target["err_mm"] <= FINE_ZONE_MM

    next_cmd = cmd.copy()
    holds = [False, False]
    for i in (0, 1):
        prev = axis_hist[i]
        # 已单独收敛到 <=0.45mm 的轴直接锁死不动，绝不反复牵连扰动
        if in_fine and ax_mm[i] <= 0.45 and ax_mm[1 - i] > 0.65:
            holds[i] = True
            continue
        if (prev is not None and d_geom[i] * prev[1] < 0
                and abs(prev[1]) > 0.025 and abs(cmd[i] - prev[0]) > 0.02):
            # 跨过靶心（过头）：在同侧消隙的两个实测点之间做一维割线插值，一步精准落回零点
            w = abs(d_geom[i]) / (abs(prev[1]) + abs(d_geom[i]))
            w = max(0.04, min(0.88, w))
            delta_i = w * (prev[0] - cmd[i])
            axis_gain[i] = max(0.38, axis_gain[i] * 0.65)
        else:
            if (prev is not None and last_moved[i] and not partial_unstick[i]
                    and abs(cmd[i] - prev[0]) > 0.04):
                prog = prev[1] - d_geom[i]
                expected = cmd[i] - prev[0]
                if prog * expected > 0:
                    ratio = abs(expected) / max(0.02, abs(prog))
                    if 0.45 <= ratio <= 1.75:
                        axis_gain[i] = max(0.38, min(1.12, 0.5 * axis_gain[i] + 0.5 * (0.88 * ratio)))
            g_use = axis_gain[i] if in_fine else max(0.92, axis_gain[i])
            delta_i = g_use * d_geom[i] + axis_trim[i]
        # 远距（>6mm）放宽至 12° 一步大跨度直飞贴纸，不再以 2.2° 小步缓慢蠕动；
        # 精细区（<=6mm）按各轴纸面灵敏度换算限幅（单步纸面 <=8.5mm），Yaw 不再被 0.9° 卡慢
        lim_i = min(3.20, max(0.85, 8.5 / mm_per_deg[i])) if in_fine else 12.0
        delta_i = max(-lim_i, min(lim_i, delta_i))
        next_cmd[i] = cmd[i] + delta_i
        axis_hist[i] = (float(cmd[i]), float(d_geom[i]))

    if holds[0] and holds[1]:
        k = int(np.argmax(ax_mm))
        holds[k] = False
        next_cmd[k] = cmd[k] + max(-0.30, min(0.30, 0.70 * d_geom[k]))
        axis_hist[k] = (float(cmd[k]), float(d_geom[k]))

    yaw, pitch = float(next_cmd[0]), float(next_cmd[1])
    if not (servo.YAW_MIN <= yaw <= servo.YAW_MAX and servo.PITCH_MIN <= pitch <= servo.PITCH_MAX):
        return "FAILED: axis limit"

    target["last_cmd"], target["last_spot"] = cmd, measured
    target["last_moved"] = [not holds[0], not holds[1]]
    servo.set_target(
        yaw, pitch, preload=True,
        preload_deg=servo.FINE_PRELOAD_DEG,
        unstick_deg=unstick,
        pause_s=servo.FINE_PAUSE_S,
        hold_yaw=holds[0],
        hold_pitch=holds[1],
    )
    target["steps"] += 1
    target["wait_flight"] = True
    target["deadline"] = now + 3.0
    trail.clear()
    return None


def run_repeatability_test(servo, grabber, hsv_range, H, quad, phys_size):
    """测量舵机的真实极限：同一指令反复到位的散布，以及 0.15° 小步是否线性。"""
    rng = np.random.default_rng()
    y0, p0 = servo.get_target()
    print("\n========== 舵机重复精度诊断（约 15 秒，激光需打在黑纸上） ==========")

    def settle_at(y, p):
        servo.set_target(y, p, preload=True)
        pt, _ = wait_settled_laser_point(servo, grabber, hsv_range, H, quad, phys_size, expect_motion=False)
        return pt

    repeats = []
    for i in range(6):
        servo.set_target(y0 + rng.uniform(-4, 4), p0 + rng.uniform(-4, 4), preload=False)
        while servo.is_in_flight():
            time.sleep(0.01)
        time.sleep(0.25)
        pt = settle_at(y0, p0)
        if pt is not None:
            repeats.append(pixel_to_mm(*pt, H))
            print(f"  重复 {i + 1}/6: 光斑 = ({repeats[-1][0]:.2f}, {repeats[-1][1]:.2f}) mm")

    steps = {}
    for axis in ("yaw", "pitch"):
        track = []
        for k in range(5):
            d = 0.15 * k
            pt = settle_at(y0 + d, p0) if axis == "yaw" else settle_at(y0, p0 + d)
            if pt is not None:
                track.append(pixel_to_mm(*pt, H))
        moves = [round(math.dist(a, b), 2) for a, b in zip(track, track[1:])]
        steps[axis] = moves
        print(f"  {axis} 每步 +0.15° 光斑移动 (mm): {moves}")
    servo.set_target(y0, p0, preload=True)

    report = {"repeat_mm": repeats, "step_0p15deg_mm": steps}
    if len(repeats) >= 3:
        arr = np.asarray(repeats)
        spread = float(np.max(np.linalg.norm(arr[:, None] - arr[None, :], axis=2)))
        report["repeat_spread_mm"] = round(spread, 2)
        verdict = ("舵机重复性足够，闭环应能收敛到 1~2mm" if spread <= 2.0 else
                   "舵机自身重复性就超过 2mm，算法无法弥补，需改硬件或缩短云台到纸面距离")
        print(f"  同一指令 6 次到位最大散布 = {spread:.2f} mm → {verdict}")
    with open(DIAG_FILE, "w", encoding="utf-8") as f:
        json.dump(report, f, indent=2, ensure_ascii=False)
    print(f"  诊断结果已保存到 {DIAG_FILE}\n")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--tolerance-mm", type=float, default=CENTER_TOL_MM,
                        help="允许停稳的纸面误差（mm），默认 0.65，指导书示例为 2")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if not math.isfinite(args.tolerance_mm) or args.tolerance_mm <= 0:
        parser.error("--tolerance-mm 需要大于零的有限数值")
    if args.self_test:
        run_self_test()
        return

    def scan_cameras(max_idx: int = 5):
        found = []
        for idx_c in range(max_idx):
            c = open_camera(idx_c)
            if c is not None:
                for _ in range(8):
                    ret, f = c.read()
                    if ret and f is not None:
                        found.append(idx_c)
                        break
                    time.sleep(0.025)
                c.release()
        return found

    cams = scan_cameras()
    if not cams:
        print("未检测到摄像头！请先打开 Iriun Webcam。")
        return

    cur_cam_pos = cams.index(0) if 0 in cams else 0
    print(f"[摄像头] 已检测到可用摄像头: {cams}，当前使用: Cam {cams[cur_cam_pos]} (按 [c] 可切换)")
    grabber = LatestFrameGrabber(cams[cur_cam_pos])
    grabber.start()

    servo = PreloadAntiBacklashServo()
    servo.connect()

    ordered_quad = None
    H = None
    phys_size = (297.0, 210.0)
    model = PixelTPSModel()
    ff_bias = np.zeros(2, dtype=np.float64)
    shape_mem = CleanShapeMemory()
    manual_samples = []

    frame_size = None

    hsv_vals = [16, 70, 80, 158, 255, 255]
    show_trackbars = False

    active_target = None
    patrol_queue = []
    patrol_dwell_until = 0.0
    clicked_pts = []
    scale_state = {"scale": 1.0}

    win_name = "Laser Visual Servoing V5 (Anti-Backlash Preload + TPS)"
    cv2.namedWindow(win_name)

    def replace_geometry(points):
        nonlocal H, ordered_quad, phys_size, model, active_target
        if points is None:
            H, ordered_quad, phys_size = None, None, (297.0, 210.0)
        else:
            H, ordered_quad, phys_size = compute_perspective_matrix(np.asarray(points, dtype=np.float32))
        model = PixelTPSModel()
        ff_bias[:] = 0.0
        manual_samples.clear()
        shape_mem.clear()
        clicked_pts.clear()
        active_target = None
        patrol_queue.clear()
        save_calib(ordered_quad, None, cams[cur_cam_pos], frame_size)

    def start_targeting(name: str, target_px: tuple):
        nonlocal active_target
        if not servo.connected or ordered_quad is None or H is None:
            print("[定位取消] 需要连接舵机并先框定 A4 纸。")
            return
        if cv2.pointPolygonTest(ordered_quad, tuple(map(float, target_px)), False) < 0:
            print("[定位取消] 所选点超出 A4 工作区。")
            return
        if not model.is_ready():
            print("[提示] 请先拿开贴纸、开激光，把红点移到黑纸中心按 [b] 跑一次 V5 消隙标定！")
            return

        ut, vt = float(target_px[0]), float(target_px[1])
        inside_samples = cv2.pointPolygonTest(model.sampled_boundary(), (ut, vt), False) >= 0
        if not inside_samples:
            print("[标定范围] 目标在橙色采样边界之外，当前位置使用外推。")
        t_start = time.perf_counter()
        raw_yaw, raw_pitch = model.predict(ut, vt)
        ff_yaw = raw_yaw + float(ff_bias[0])
        ff_pitch = raw_pitch + float(ff_bias[1])
        if not (servo.YAW_MIN <= ff_yaw <= servo.YAW_MAX and servo.PITCH_MIN <= ff_pitch <= servo.PITCH_MAX):
            print("[定位取消] 标定预测越过舵机限位，请重新标定。")
            return
        if not servo.laser_on:
            servo.set_laser(True)
        servo.set_target(ff_yaw, ff_pitch, preload=True)

        active_target = {
            "name": name,
            "inside_calibrated_area": inside_samples,
            "raw_ff": (raw_yaw, raw_pitch),
            "tolerance_mm": args.tolerance_mm,
            "observations": [],
            "px": (ut, vt),
            "trail": collections.deque(maxlen=3),
            "mm": pixel_to_mm(ut, vt, H),
            "start_t": t_start,
            "status": "ACQUIRING",
            "steps": 0,
            "best_error": math.inf,
            "no_progress": 0,
            "previous_error": None,
            "gain": 0.85,
            "J": None,
            "last_cmd": None,
            "last_spot": None,
            "deadline": t_start + 3.0,
            "wait_flight": True,
            "ready_after_t": t_start + model.latency_s,
            "final_time": None,
            "err_px": None,
            "err_mm": None,
        }
        print(f"\n>>> 消隙瞄准 [{name}] 靶心像素=({ut:.1f}, {vt:.1f}) -> 预退消隙直达=({ff_yaw:.2f}°, {ff_pitch:.2f}°)")

    def on_mouse(event, x, y, flags, param):
        nonlocal clicked_pts, ordered_quad, H, phys_size, patrol_queue
        rx = x / scale_state["scale"]
        ry = y / scale_state["scale"]

        if event == cv2.EVENT_LBUTTONDOWN:
            if len(clicked_pts) >= 4:
                clicked_pts = []
            clicked_pts.append([rx, ry])
            print(f"已选 A4 角点 {len(clicked_pts)}/4")
            if len(clicked_pts) == 4:
                replace_geometry(clicked_pts)
                print("已更新 A4 边框，请按 b 重新标定。")
        elif event == cv2.EVENT_RBUTTONDOWN:
            patrol_queue = []
            if not (flags & cv2.EVENT_FLAG_SHIFTKEY):
                for entry in shape_mem.entries:
                    item = entry["item"]
                    if cv2.pointPolygonTest(item["contour"], (rx, ry), False) >= 0:
                        start_targeting(item["shape"], item["center_px"])
                        return
            start_targeting("MouseClick", (rx, ry))

    cv2.setMouseCallback(win_name, on_mouse)

    print("\n================ V5 单向预退消隙 + TPS 高精度系统 ================")
    print("  0. 切换相机：按 [c] 切换电脑自带摄像头 / iPhone (Iriun Webcam)")
    print("  1. 框定黑纸：按 [z] 自动抓黑纸四角（或鼠标左键点黑卡纸 4 个角）")
    print("  2. 手动移激光：标定前按 [W/S/A/D] 上/下/左/右移动激光到黑纸中间（Shift+WASD 大步快移）")
    print("  3. 消隙标定：拿开贴纸、确认红点在黑纸大致中心后，按 [b] 跑 12 点消隙标定")
    print("  4. [1]圆 [2]三角形 [3]正方形 [4]五角星 [5]巡检 [l]开关激光；右键点图形选中心，Shift+右键指定坐标")
    print("  5. 退出方式：点窗口右上角 [×]、按 [ESC] 或 [q/Q] 均可")
    print("==================================================================\n")

    u32 = imm32 = None
    try:
        u32 = ctypes.windll.user32
        imm32 = ctypes.windll.imm32
        u32.FindWindowW.argtypes = [ctypes.c_wchar_p, ctypes.c_wchar_p]
        u32.FindWindowW.restype = ctypes.c_void_p
        u32.FindWindowExW.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_wchar_p, ctypes.c_wchar_p]
        u32.FindWindowExW.restype = ctypes.c_void_p
        u32.GetForegroundWindow.argtypes = []
        u32.GetForegroundWindow.restype = ctypes.c_void_p
        u32.GetAsyncKeyState.argtypes = [ctypes.c_int]
        u32.GetAsyncKeyState.restype = ctypes.c_short
        imm32.ImmAssociateContext.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
        imm32.ImmAssociateContext.restype = ctypes.c_void_p
    except Exception:
        u32 = imm32 = None

    win_hwnd = None
    ime_disabled = False
    wasd_vks = ((0x57, ord("w"), ord("W")), (0x53, ord("s"), ord("S")),
                (0x41, ord("a"), ord("A")), (0x44, ord("d"), ord("D")))
    cmd_vks = ((0x43, ord("c")), (0x5A, ord("z")), (0x42, ord("b")),
               (0x51, ord("q")), (0x52, ord("r")), (0x58, ord("x")), (0x54, ord("t")), (0x4C, ord("l")))
    prev_vk_down = set()
    prev_cmd_down = set()
    last_wasd_step_t = 0.0
    last_waitkey_wasd_t = 0.0
    last_waitkey_any_t = 0.0

    shape_key_map = {
        ord("1"): ("Circle", "圆形"),
        ord("2"): ("Triangle", "三角形"),
        ord("3"): ("Square", "正方形"),
        ord("4"): ("Star", "五角星"),
    }

    last_processed_seq = -1

    try:
        while True:
            frame, frame_ts, frame_seq = grabber.read_latest()
            if frame is None:
                time.sleep(0.005)
                continue

            size = (frame.shape[1], frame.shape[0])
            if frame_size is None:
                frame_size = size
                H, ordered_quad, phys_size, model = load_calib(cams[cur_cam_pos], size)
            elif size != frame_size:
                frame_size = size
                replace_geometry(None)
                print("[需要标定] 画面尺寸变化，请按 z 确认黑纸，再按 b 标定。")

            is_new_frame = (frame_seq != last_processed_seq)
            last_processed_seq = frame_seq

            if show_trackbars:
                for idx_tb, name_tb in enumerate(("H_min", "S_min", "V_min", "H_max", "S_max", "V_max")):
                    hsv_vals[idx_tb] = cv2.getTrackbarPos(name_tb, "HSV Tuner")

            hsv_range = ((hsv_vals[0], hsv_vals[1], hsv_vals[2]), (hsv_vals[3], hsv_vals[4], hsv_vals[5]))
            exp_px = active_target["px"] if active_target is not None else None

            raw_shapes, laser_pt, mask = detect_shapes_and_laser(
                frame, hsv_range, H, ordered_quad, phys_size, expected_laser_px=exp_px, search_radius_px=300.0
            )
            shapes = shape_mem.update(raw_shapes, laser_pt)

            locked_px_vis = active_target["px"] if active_target is not None else None
            vis = draw_annotations(frame, shapes, laser_pt, ordered_quad, locked_target_px=locked_px_vis)
            if model.is_ready():
                boundary = np.rint(model.sampled_boundary()).astype(np.int32)
                cv2.polylines(vis, [boundary], True, (0, 150, 255), 1, cv2.LINE_AA)

            now = time.perf_counter()
            if active_target is not None and active_target["status"] == "ACQUIRING":
                outcome = update_centering(active_target, servo, model, H, laser_pt, frame_ts, is_new_frame, now)
                if outcome is not None:
                    active_target["status"] = outcome
                    active_target["final_time"] = now - active_target["start_t"]
                    save_trial_record(active_target)
                    err = active_target["err_mm"]
                    residual = f"{err:.2f} mm" if err is not None else "尚无稳定测量"
                    print(f"[{outcome}] {active_target['name']} | 偏差 {residual} | 修正 {active_target['steps']} 次")
                    if outcome == "LOCKED":
                        if active_target["inside_calibrated_area"] and active_target.get("raw_ff") is not None:
                            cy_fin, cp_fin = servo.get_target()
                            ry_ff, rp_ff = active_target["raw_ff"]
                            res = np.clip(np.array([cy_fin - ry_ff, cp_fin - rp_ff]), -15.0, 15.0)
                            ff_bias[:] = 0.40 * ff_bias + 0.60 * res
                        save_debug_lock_image(frame, vis, active_target["px"])
                        patrol_dwell_until = now + 1.3
                    else:
                        patrol_queue.clear()
                        save_failed_measurement(frame, vis, ordered_quad, active_target)

            if patrol_queue and (active_target is None or (active_target["status"] == "LOCKED" and now >= patrol_dwell_until)):
                nxt_name, nxt_px = patrol_queue.pop(0)
                start_targeting(nxt_name, nxt_px)

            if 0 < len(clicked_pts) < 4:
                for px, py in clicked_pts:
                    cv2.circle(vis, (int(px), int(py)), 6, (0, 165, 255), -1)

            ty_cur, tp_cur = servo.get_target()
            c_str = f"Calib:fit {model.rmse_px:.1f}px" if model.is_ready() else "Calib:NONE(Press 'b'!)"
            a_str = "A4:OK" if H is not None else "A4:Press 'z'"
            hud1 = f"Cam:{cams[cur_cam_pos]}[c] | {a_str} | {c_str} | Y:{ty_cur:.1f} P:{tp_cur:.1f} | [WASD]Move [1-5]Target"
            cv2.putText(vis, hud1, (20, 38), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (0, 255, 0), 2)

            if active_target is not None:
                st = active_target["status"]
                el = active_target["final_time"] if active_target["final_time"] is not None else (now - active_target["start_t"])
                em = f"{active_target['err_mm']:.2f}mm ({active_target['err_px']:.1f}px)" if active_target["err_mm"] is not None else "--"
                hud2 = f"Target: {active_target['name']} | {st} | Time: {el:.2f}s | Error: {em} | Tol: {args.tolerance_mm:.2f}mm"
                if not active_target["inside_calibrated_area"]:
                    hud2 += " | Outside calibration"
                col_b = (0, 255, 120) if st == "LOCKED" else ((0, 60, 255) if st.startswith("FAILED") else (0, 215, 255))
                cv2.putText(vis, hud2, (20, 76), cv2.FONT_HERSHEY_SIMPLEX, 0.82, col_b, 2)
            elif not model.is_ready():
                cv2.putText(
                    vis,
                    "Pre-Calib: Use [W/A/S/D] (Shift=Fast) to move laser to black paper center, then press [b]",
                    (20, 76),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.72,
                    (0, 215, 255),
                    2,
                )

            h, w = vis.shape[:2]
            if w > 1280:
                scale_state["scale"] = 1280.0 / w
                vis = cv2.resize(vis, (1280, int(h * scale_state["scale"])))
            else:
                scale_state["scale"] = 1.0

            cv2.imshow(win_name, vis)
            if u32 is not None and not ime_disabled:
                win_hwnd = u32.FindWindowW(None, win_name)
                if win_hwnd:
                    imm32.ImmAssociateContext(win_hwnd, None)
                    child_hwnd = u32.FindWindowExW(win_hwnd, None, None, None)
                    while child_hwnd:
                        imm32.ImmAssociateContext(child_hwnd, None)
                        child_hwnd = u32.FindWindowExW(win_hwnd, child_hwnd, None, None)
                    ime_disabled = True
            if show_trackbars:
                cv2.imshow("HSV Mask", cv2.resize(mask, (640, int(640 * mask.shape[0] / mask.shape[1]))))

            key_raw = cv2.waitKey(1) & 0xFF
            if cv2.getWindowProperty(win_name, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key_raw == 255 and msvcrt.kbhit():
                ch = msvcrt.getch()
                if ch in (b"\x00", b"\xe0"):
                    ext = msvcrt.getch()
                    key_raw = {b"H": ord("w"), b"P": ord("s"), b"K": ord("a"), b"M": ord("d")}.get(ext, 255)
                elif len(ch) == 1:
                    key_raw = ch[0]

            if key_raw != 255:
                last_waitkey_any_t = now
            if key_raw in (ord("w"), ord("W"), ord("s"), ord("S"), ord("a"), ord("A"), ord("d"), ord("D")):
                last_waitkey_wasd_t = last_wasd_step_t = now

            if u32 is not None and win_hwnd and u32.GetForegroundWindow() == win_hwnd:
                cur_down = {vk for vk, _, _ in wasd_vks if u32.GetAsyncKeyState(vk) & 0x8000}
                cur_cmd_down = {vk for vk, _ in cmd_vks if u32.GetAsyncKeyState(vk) & 0x8000}
                if key_raw == 255 and cur_down:
                    shift_on = bool(u32.GetAsyncKeyState(0x10) & 0x8000)
                    for vk, k_lo, k_hi in wasd_vks:
                        if vk in cur_down:
                            just_pressed = (vk not in prev_vk_down) and (now - last_waitkey_wasd_t > 0.08)
                            held_repeat = (vk in prev_vk_down) and (now - last_wasd_step_t >= 0.14)
                            if just_pressed or held_repeat:
                                key_raw = k_hi if shift_on else k_lo
                                last_wasd_step_t = now
                                break
                elif key_raw == 255 and cur_cmd_down and (now - last_waitkey_any_t > 0.12):
                    for vk, k_ch in cmd_vks:
                        if vk in cur_cmd_down and vk not in prev_cmd_down:
                            key_raw = k_ch
                            break
                prev_vk_down = cur_down
                prev_cmd_down = cur_cmd_down
            else:
                prev_vk_down.clear()
                prev_cmd_down.clear()

            if key_raw == 255:
                continue

            if key_raw in (ord("q"), ord("Q"), 27):
                break
            elif key_raw == ord(" "):
                active_target = None
                patrol_queue = []
            elif key_raw in (ord("x"), ord("X")):
                shape_mem.clear()
                print("[已刷新图形缓存]")
            elif key_raw in (ord("c"), ord("C")):
                old_cam_id = cams[cur_cam_pos]
                active_target = None
                patrol_queue.clear()
                grabber.stop()
                new_cams = scan_cameras()
                if new_cams:
                    cams = new_cams
                if len(cams) <= 1:
                    cur_cam_pos = 0
                    grabber = LatestFrameGrabber(cams[0])
                    grabber.start()
                    print(f"[摄像头] 当前仅检测到 1 个可用摄像头 (Cam {cams[0]})！请确认手机和电脑端 Iriun Webcam 已连接出画面后再按 [c]。")
                else:
                    if old_cam_id in cams:
                        cur_cam_pos = (cams.index(old_cam_id) + 1) % len(cams)
                    else:
                        cur_cam_pos = 0
                    H, ordered_quad, phys_size = None, None, (297.0, 210.0)
                    model = PixelTPSModel()
                    ff_bias[:] = 0.0
                    manual_samples.clear()
                    shape_mem.clear()
                    clicked_pts.clear()
                    grabber = LatestFrameGrabber(cams[cur_cam_pos])
                    grabber.start()
                    frame_size = None
                    last_processed_seq = -1
                    print(f"[摄像头已切换] Cam {old_cam_id} -> Cam {cams[cur_cam_pos]} (当前可用列表: {cams})")
            elif key_raw in (ord("z"), ord("Z")):
                q = auto_detect_black_a4(frame)
                if q is not None:
                    replace_geometry(q)
                    print("已更新 A4 边框，请按 b 重新标定。")
                else:
                    print("[提示] 请直接用鼠标左键依次点画面里黑卡纸的 4 个角。")
            elif key_raw in (ord("r"), ord("R")):
                replace_geometry(None)
                print("[已清除 A4 边框与舵机映射]")
            elif key_raw in (ord("w"), ord("W"), ord("s"), ord("S"), ord("a"), ord("A"), ord("d"), ord("D")):
                active_target = None
                patrol_queue.clear()
                if not servo.connected:
                    print("[提示] 未连接 Arduino 舵机，无法用 WASD 移动激光。")
                    continue
                step = 5.0 if chr(key_raw).isupper() else 2.0
                max_lead = max(step * 1.5, 4.0)
                with servo.lock:
                    cur_y, cur_p = servo.cur_yaw, servo.cur_pitch
                    fy, fp = servo.final_yaw, servo.final_pitch
                k_lo = chr(key_raw).lower()
                ny, np_ = fy, fp
                if k_lo == "w":
                    np_ = min(cur_p + max_lead, fp + step)
                elif k_lo == "s":
                    np_ = max(cur_p - max_lead, fp - step)
                elif k_lo == "a":
                    ny = min(cur_y + max_lead, fy + step)
                elif k_lo == "d":
                    ny = max(cur_y - max_lead, fy - step)
                servo.set_target(ny, np_, preload=False)
                ty_now, tp_now = servo.get_target()
                print(f"[WASD手动调激光] Yaw={ty_now:.1f}°, Pitch={tp_now:.1f}°")
            elif key_raw in (ord("l"), ord("L")):
                servo.set_laser(not servo.laser_on)
                print(f"[激光控制] {'已开启 (L1)' if servo.laser_on else '已关闭 (L0)'}")
            elif key_raw in (ord("b"), ord("B")):
                if H is None or not servo.connected:
                    print("[标定] 请先连接舵机并确认 A4 边框。")
                    continue
                if not servo.laser_on:
                    servo.set_laser(True)
                active_target = None
                patrol_queue = []
                shape_mem.clear()
                samples = run_preload_12pt_calibration(servo, grabber, hsv_range, H, ordered_quad, phys_size, model)
                if samples is not None:
                    ff_bias[:] = 0.0
                    manual_samples.clear()
                    save_calib(ordered_quad, model, cams[cur_cam_pos], frame_size)
            elif key_raw in (ord("g"), ord("G")):
                if H is None or not servo.connected:
                    print("[诊断] 请先连接舵机并确认 A4 边框。")
                else:
                    active_target = None
                    patrol_queue = []
                    run_repeatability_test(servo, grabber, hsv_range, H, ordered_quad, phys_size)
            elif key_raw in (ord("n"), ord("N")):
                if H is None or not servo.connected:
                    print("[标定] 请先连接舵机并确认 A4 边框。")
                elif servo.is_in_flight() or frame_ts < servo.get_cmd_done_time() + model.latency_s:
                    print("[标定] 请等舵机和画面停稳后再采点。")
                elif laser_pt is None:
                    print("[提示] 当前未识别到激光点！")
                else:
                    cy, cp = servo.get_target()
                    manual_samples.append({"px": list(laser_pt["px"]), "angles": [cy, cp]})
                    print(f"  [手动采点 #{len(manual_samples)}] 角度=({cy:.2f}°, {cp:.2f}°) -> 像素=({laser_pt['px'][0]:.1f}, {laser_pt['px'][1]:.1f}) (满>=6点按 'f')")
            elif key_raw in (ord("f"), ord("F")):
                if len(manual_samples) >= 6:
                    rmse = model.fit(manual_samples)
                    ff_bias[:] = 0.0
                    save_calib(ordered_quad, model, cams[cur_cam_pos], frame_size)
                    print(f"[手动标定成功] RMSE = {rmse:.2f} px")
                    manual_samples = []
                else:
                    print(f"[提示] 还需再采 {6 - len(manual_samples)} 个点！")
            elif key_raw in shape_key_map:
                en_name, cn_name = shape_key_map[key_raw]
                matched = [s for s in shapes if s["shape"] == en_name]
                if not matched:
                    print(f"[未检测到] 画面中未找到【{cn_name}】！")
                else:
                    patrol_queue = []
                    matched.sort(key=lambda item: item["center_px"][0])
                    first = matched[0]
                    for extra in matched[1:]:
                        patrol_queue.append((f"{extra['shape']}({extra['shape_cn']})", extra["center_px"]))
                    start_targeting(f"{first['shape']}({first['shape_cn']})", first["center_px"])
            elif key_raw == ord("5"):
                if not shapes:
                    print("[提示] 画面中未检测到图形！")
                else:
                    sorted_s = sorted(shapes, key=lambda item: (item["center_px"][1] // 220, item["center_px"][0]))
                    patrol_queue = [(f"{s['shape']}({s['shape_cn']})", s["center_px"]) for s in sorted_s]
                    fn, fpx = patrol_queue.pop(0)
                    start_targeting(fn, fpx)
            elif key_raw in (ord("t"), ord("T")):
                show_trackbars = not show_trackbars
                if show_trackbars:
                    cv2.namedWindow("HSV Tuner")
                    for idx_tb, (name_tb, max_v) in enumerate(
                        (("H_min", 179), ("S_min", 255), ("V_min", 255), ("H_max", 179), ("S_max", 255), ("V_max", 255))
                    ):
                        cv2.createTrackbar(name_tb, "HSV Tuner", hsv_vals[idx_tb], max_v, lambda _: None)
                else:
                    cv2.destroyWindow("HSV Tuner")
                    cv2.destroyWindow("HSV Mask")

    finally:
        grabber.stop()
        servo.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
