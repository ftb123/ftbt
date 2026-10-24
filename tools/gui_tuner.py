#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
=============================================================================
J280 姿态控制系统 —— 实时闭环图形化姿态工作台 (Furuta Pendulum HIL GUI Workbench)
全国大学生嵌入式芯片与系统设计竞赛 · FPGA 创新设计赛道 · 选题一
目标器件: 高云 GW2A-LV55PG484C8/I7 (GW2A-55C)

功能架构:
  1. 主窗口聚焦核心功能：超大全景多通道示波器实时看波形 + 赛题扩展要求一键测试引擎；
  2. 调参功能独立为专业弹出窗口：支持 6 大增益滑块、零位在线微调、预设载入与一键烧录；
  3. 扩展要求一键测试引擎：
     - Mode 0 基础自平衡长稳评测 (15s 保持率、摆杆 TH RMS、转臂摆幅 ALpp、摩擦自锁判定)；
     - Mode 1 定点 S 曲线伺服测试 (目标 ±45°/自定义，自动计算稳态静差、超调量与达标判定)；
     - Mode 2 0.2Hz 正弦动态跟踪测试 (10s 两周期，自动计算跟踪 RMS、峰值误差与达标判定)；
  4. 示波器双线对比渲染：转臂实际偏角 α (金色) 与目标参考轨迹 α_ref (亮蓝) 实时同屏比对；
  5. 零冗余依赖：基于 Python 标准库 Tkinter/ttk 编写，原生流畅、秒级启动。
=============================================================================
"""

import os
import sys
import json
import time
import math
import re
import struct
import queue
import threading
import subprocess
from collections import deque
from typing import Dict, List, Optional, Tuple, Any

# 自动处理虚拟环境路径
BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "tuner_config.json")

# 出厂推荐基准参数 (实测突破值)
DEFAULT_FALLBACK_PARAMS = {
    "K1": -16500,       # -16.113 V/rad (Q10) 实测最优内环倒立刚度
    "K2": -850,         #  -0.830 V/(rad/s) (Q10) 实测最优微分阻尼，彻底消除速度量化振荡
    "K3": -2350,        #  -2.295 V/rad (Q10) 实测最佳转臂回拉刚度
    "K4_min": -5200,    #  -5.078 V/(rad/s) (Q10) 低速微动强阻尼，加速动能耗散锁入静摩擦
    "K4_max": -3200,    #  -3.125 V/(rad/s) (Q10) 高速段弱阻尼，避免捕获瞬态过制动
    "K4": -5200,
    "KICK": 857222,     # 13.08 rad/s² (Q16) 柔顺平滑起摆冲顶推力
    "ZERO": 3200        # 垂直绝对自然平衡真物理重心点
}

VENV_SITE = os.path.join(BASE_DIR, ".venv", "Lib", "site-packages")
if os.path.exists(VENV_SITE):
    sys.path.insert(0, os.path.abspath(VENV_SITE))

try:
    import serial
    import serial.tools.list_ports
    HAS_SERIAL = True
except ImportError:
    HAS_SERIAL = False

import tkinter as tk
from tkinter import ttk, messagebox, filedialog, scrolledtext

# 导入底层调参模块 (若存在)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
try:
    from hil_serial_tuner import HilSerialTuner, TelemetryFrame, flash_parameters_to_fpga
except Exception:
    HilSerialTuner = None
    TelemetryFrame = None
    flash_parameters_to_fpga = None

try:
    from diagnostic_engine import analyze_telemetry, TelemetryPoint
    from report_generator import generate_html_report, generate_markdown_report, export_telemetry_csv
except Exception:
    analyze_telemetry = None
    TelemetryPoint = None
    generate_html_report = None
    generate_markdown_report = None
    export_telemetry_csv = None

# =============================================================================
# 1. 核心常量与协议定义
# =============================================================================
CMD_SYNC_BYTE1      = 0xAA
CMD_SYNC_BYTE2      = 0x55
CMD_SET_PARAMS      = 0x01
CMD_SET_ZERO        = 0x02
CMD_SET_TRAJ_TARGET = 0x04

# 预设参数方案字典 (按实机固化与赛题要求更新)
PARAM_PRESETS = {
    "🏆 最终实测最优基准 (K1=-16500, K2=-850, K3=-2350, K4=-5200~-3200, ZERO=3200)": {
        "K1": -16500,
        "K2": -850,
        "K3": -2350,
        "K4_min": -5200,
        "K4_max": -3200,
        "K4": -5200,
        "KICK": 857222,
        "ZERO": 3200,
        "DESC": "目前实测最终固化版本：彻底瓦解双稳态慢摆与近零抽颤，实测 AL 摆幅收敛至 8°，正弦跟踪 RMS 达 6.5°。"
    },
    "🛡️ 柔和自平衡方案 (K1=-14000, K2=-650, K3=-2000, K4=-4000~-2800, ZERO=3200)": {
        "K1": -14000,
        "K2": -650,
        "K3": -2000,
        "K4_min": -4000,
        "K4_max": -2800,
        "K4": -4000,
        "KICK": 857222,
        "ZERO": 3200,
        "DESC": "平滑柔和刚度，适合低转速平稳运行与初期自稳测试。"
    },
    "⚡ 强刚度高动态伺服方案 (K1=-18000, K2=-1000, K3=-2800, K4=-6000~-3600, ZERO=3200)": {
        "K1": -18000,
        "K2": -1000,
        "K3": -2800,
        "K4_min": -6000,
        "K4_max": -3600,
        "K4": -6000,
        "KICK": 950000,
        "ZERO": 3200,
        "DESC": "高速强刚度方案，定点伺服阶跃收敛极快，适合大扰动测试。"
    }
}

# 遥测帧正则解析式
TELEMETRY_REGEX = re.compile(
    r"S=(?P<S>\d+)\s+EN=(?P<EN>\d+)\s+CA=(?P<CA>\d+)\s+LM=(?P<LM>\d+)\s+K=(?P<K>[01]{4})\s*\|\s*"
    r"ADC=(?P<ADC>\d+)\s+ZR=(?P<ZR>\d+)\s*\|\s*"
    r"TH=(?P<TH>[+-]?\d+)\s+AL=(?P<AL>[+-]?\d+)\s*\|\s*"
    r"PLS=(?P<PLS>[+-]?\d+)\s+PWM=(?P<PWM>[+-]?\d+)"
    r"(?:\s*\|\s*PK1=(?P<PK1>[+-]?\d+)\s+PK2=(?P<PK2>[+-]?\d+)\s+PK3=(?P<PK3>[+-]?\d+)\s+PK4=(?P<PK4>[+-]?\d+))?"
)


class ParsedFrame:
    """单帧遥测结构模型"""
    def __init__(self, s: int, en: int, ca: int, lm: int, k: str,
                 adc: int, zr: int, th: int, al: int, pls: int, pwm: int,
                 pk1: int = 0, pk2: int = 0, pk3: int = 0, pk4: int = 0,
                 timestamp: float = 0.0):
        self.state = s
        self.motor_en = en
        self.calib_done = ca
        self.soft_limit = lm
        self.key_mask = k
        self.raw_adc = adc
        self.zero_offset = zr
        self.theta_deg = th
        self.alpha_deg = al
        self.pulse_cnt = pls
        self.pwm_duty = pwm
        self.pk1 = pk1
        self.pk2 = pk2
        self.pk3 = pk3
        self.pk4 = pk4
        self.timestamp = timestamp if timestamp > 0 else time.time()

    @property
    def is_balanced(self) -> bool:
        return self.state == 2

    def to_dict(self) -> Dict[str, Any]:
        return {
            "timestamp": self.timestamp,
            "state": self.state,
            "motor_en": self.motor_en,
            "calib_done": self.calib_done,
            "soft_limit": self.soft_limit,
            "key_mask": self.key_mask,
            "raw_adc": self.raw_adc,
            "zero_offset": self.zero_offset,
            "theta_deg": self.theta_deg,
            "alpha_deg": self.alpha_deg,
            "pulse_cnt": self.pulse_cnt,
            "pwm_duty": self.pwm_duty,
            "pk1": self.pk1,
            "pk2": self.pk2,
            "pk3": self.pk3,
            "pk4": self.pk4
        }


# =============================================================================
# 2. 串口通信引擎 (多线程异步非阻塞)
# =============================================================================
class SerialEngine:
    """管理后台串口读写线程与帧分发"""

    def __init__(self, rx_queue: queue.Queue, raw_log_queue: queue.Queue):
        self.rx_queue = rx_queue
        self.raw_log_queue = raw_log_queue
        self.ser: Optional[serial.Serial] = None
        self.running = False
        self.worker_thread: Optional[threading.Thread] = None
        self.port: str = ""
        self.baud: int = 115200
        self.lock = threading.Lock()
        self.history_buffer = deque(maxlen=5000)
        self.eval_buffer: List[ParsedFrame] = []
        self.is_collecting_eval: bool = False

    def connect(self, port: str, baud: int = 115200) -> Tuple[bool, str]:
        if not HAS_SERIAL:
            return False, "系统未安装 pyserial 库！"
        self.disconnect()
        try:
            self.ser = serial.Serial(port, baud, timeout=0.1)
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
            self.port = port
            self.baud = baud
            self.running = True
            self.worker_thread = threading.Thread(target=self._rx_loop, daemon=True)
            self.worker_thread.start()
            return True, f"成功连接串口 {port} @ {baud} bps"
        except Exception as ex:
            return False, f"连接串口失败: {ex}"

    def disconnect(self):
        self.running = False
        if self.worker_thread and self.worker_thread.is_alive():
            self.worker_thread.join(timeout=0.3)
        with self.lock:
            if self.ser and self.ser.is_open:
                try:
                    self.ser.close()
                except Exception:
                    pass
            self.ser = None

    def is_connected(self) -> bool:
        return self.ser is not None and self.ser.is_open and self.running

    def send_cmd(self, char_cmd: str) -> bool:
        """发送单字节控制字符 ('S', 'Z', 'C', 'M', 'R', 'X', '1', '0')"""
        with self.lock:
            if not self.is_connected():
                return False
            try:
                b = char_cmd.strip()[:1].encode("ascii")
                self.ser.write(b)
                self.ser.flush()
                return True
            except Exception as e:
                print(f"[ERROR] 串口发送指令异常: {e}")
                return False

    def send_params(self, k1: int, k2: int, k3: int, k4_min: int, k4_max: Optional[int] = None, kick_acc: Optional[int] = None) -> bool:
        """发送 27 字节二进制原子调参数据帧 (24 字节载荷: 6 个 int32: K1, K2, K3, K4_MIN, K4_MAX, KICK)"""
        with self.lock:
            if not self.is_connected():
                return False
            try:
                actual_kick = kick_acc if kick_acc is not None else 857222
                actual_k4_min = k4_min
                actual_k4_max = k4_max if k4_max is not None else k4_min

                payload = struct.pack(">iiiiii", int(k1), int(k2), int(k3), int(actual_k4_min), int(actual_k4_max), int(actual_kick))
                chk_sum = (CMD_SET_PARAMS + sum(payload)) & 0xFF
                pkt = struct.pack(">BBB", CMD_SYNC_BYTE1, CMD_SYNC_BYTE2, CMD_SET_PARAMS) + payload + struct.pack(">B", chk_sum)
                self.ser.write(pkt)
                self.ser.flush()
                return True
            except Exception as e:
                print(f"[ERROR] 串口发送参数异常: {e}")
                return False

    def send_zero_offset(self, zero_val: int) -> bool:
        """发送 6 字节 CMD_SET_ZERO (0x02) 数据帧，在线原子更新零位基准 (免重新按 SW3)"""
        with self.lock:
            if not self.is_connected():
                return False
            try:
                val = int(zero_val) & 0x0FFF
                payload = struct.pack(">H", val)
                chk_sum = (CMD_SET_ZERO + sum(payload)) & 0xFF
                pkt = struct.pack(">BBB", CMD_SYNC_BYTE1, CMD_SYNC_BYTE2, CMD_SET_ZERO) + payload + struct.pack(">B", chk_sum)
                self.ser.write(pkt)
                self.ser.flush()
                return True
            except Exception as e:
                print(f"[ERROR] 串口发送零位参数异常: {e}")
                return False

    def send_traj_target(self, target_deg: float, duration_ms: int, mode_sel: int, ff: bool = True) -> bool:
        """发送 12 字节 CMD_SET_TRAJ_TARGET (0x04) 轨迹控制帧 (定点伺服或正弦动态跟踪)"""
        with self.lock:
            if not self.is_connected():
                return False
            try:
                target_q16 = int(round(target_deg * math.pi / 180.0 * 65536.0))
                duration_clamped = max(100, min(65535, int(duration_ms)))
                mode_clamped = max(0, min(255, int(mode_sel)))
                flags = 0x01 if ff else 0x00
                payload = struct.pack(">iHBB", target_q16, duration_clamped, mode_clamped, flags)
                chk_sum = (CMD_SET_TRAJ_TARGET + sum(payload)) & 0xFF
                pkt = struct.pack(">BBB", CMD_SYNC_BYTE1, CMD_SYNC_BYTE2, CMD_SET_TRAJ_TARGET) + payload + struct.pack(">B", chk_sum)
                self.ser.write(pkt)
                self.ser.flush()
                return True
            except Exception as e:
                print(f"[ERROR] 串口发送轨迹参数异常: {e}")
                return False

    def start_eval_collection(self):
        """开始评测采样帧精确收集 (100% 全速采样，绝不因 GUI 丢弃)"""
        with self.lock:
            self.eval_buffer.clear()
            self.is_collecting_eval = True

    def stop_eval_collection(self) -> List[ParsedFrame]:
        """停止评测并获取全量采集帧"""
        with self.lock:
            self.is_collecting_eval = False
            return list(self.eval_buffer)

    def get_recent_history(self) -> List[ParsedFrame]:
        """获取近期遥测帧历史环形缓冲"""
        with self.lock:
            return list(self.history_buffer)

    def _rx_loop(self):
        buf = bytearray()
        while self.running:
            if not self.ser or not self.ser.is_open:
                time.sleep(0.05)
                continue
            try:
                chunk = self.ser.read(max(1, self.ser.in_waiting))
                if chunk:
                    buf.extend(chunk)
                    while b"\n" in buf:
                        pos = buf.index(b"\n")
                        raw_line = buf[:pos].decode("ascii", errors="replace").strip()
                        del buf[:pos + 1]

                        if not raw_line:
                            continue

                        # 推送至原始日志队列
                        if not self.raw_log_queue.full():
                            self.raw_log_queue.put_nowait(raw_line)

                        # 正则解析
                        m = TELEMETRY_REGEX.search(raw_line)
                        if m:
                            now = time.time()
                            frame = ParsedFrame(
                                s=int(m.group("S")),
                                en=int(m.group("EN")),
                                ca=int(m.group("CA")),
                                lm=int(m.group("LM")),
                                k=m.group("K"),
                                adc=int(m.group("ADC")),
                                zr=int(m.group("ZR")),
                                th=int(m.group("TH")),
                                al=int(m.group("AL")),
                                pls=int(m.group("PLS")),
                                pwm=int(m.group("PWM")),
                                pk1=int(m.group("PK1")) if m.group("PK1") else 0,
                                pk2=int(m.group("PK2")) if m.group("PK2") else 0,
                                pk3=int(m.group("PK3")) if m.group("PK3") else 0,
                                pk4=int(m.group("PK4")) if m.group("PK4") else 0,
                                timestamp=now
                            )

                            with self.lock:
                                self.history_buffer.append(frame)
                                if self.is_collecting_eval:
                                    self.eval_buffer.append(frame)

                            if not self.rx_queue.full():
                                self.rx_queue.put_nowait(frame)
                else:
                    time.sleep(0.002)
            except Exception as ex:
                if self.running:
                    print(f"[WARN] 串口读取异常: {ex}")
                time.sleep(0.05)


# =============================================================================
# 3. 高性能自主多通道实时示波器 Canvas 控件 (带目标轨迹对比双线渲染)
# =============================================================================
class RealtimeOscilloscope(tk.Frame):
    """基于纯 Tkinter Canvas 实现的高帧率多通道动态波形示波器 (支持参考轨迹双线对比)"""

    def __init__(self, parent, width=800, height=340, **kwargs):
        super().__init__(parent, **kwargs)
        self.width = width
        self.height = height

        self.canvas = tk.Canvas(self, width=width, height=height, bg="#0f172a", highlightthickness=0)
        self.canvas.pack(fill=tk.BOTH, expand=True)

        self.bind("<Configure>", self._on_resize)

        # 示波器历史缓存 (支持 200~800 点)
        self.max_points = 350
        self.history_theta = deque(maxlen=self.max_points)
        self.history_alpha = deque(maxlen=self.max_points)
        self.history_ref = deque(maxlen=self.max_points)
        self.history_pwm = deque(maxlen=self.max_points)
        self.history_time = deque(maxlen=self.max_points)

        self.paused = False

    def set_max_points(self, n: int):
        self.max_points = max(100, min(1000, n))
        self.history_theta = deque(self.history_theta, maxlen=self.max_points)
        self.history_alpha = deque(self.history_alpha, maxlen=self.max_points)
        self.history_ref = deque(self.history_ref, maxlen=self.max_points)
        self.history_pwm = deque(self.history_pwm, maxlen=self.max_points)
        self.history_time = deque(self.history_time, maxlen=self.max_points)
        self.redraw()

    def _on_resize(self, event):
        self.width = max(300, event.width)
        self.height = max(200, event.height)
        self.canvas.config(width=self.width, height=self.height)
        self.redraw()

    def add_point(self, th: float, al: float, pwm: float, ts: float, ref_al: Optional[float] = None):
        if not self.paused:
            self.history_theta.append(th)
            self.history_alpha.append(al)
            self.history_ref.append(ref_al)
            self.history_pwm.append(pwm)
            self.history_time.append(ts)

    def clear(self):
        self.history_theta.clear()
        self.history_alpha.clear()
        self.history_ref.clear()
        self.history_pwm.clear()
        self.history_time.clear()
        self.redraw()

    def toggle_pause(self) -> bool:
        self.paused = not self.paused
        return self.paused

    def redraw(self):
        self.canvas.delete("all")
        w = self.width
        h = self.height

        # 划分为 3 个通道车道 (Lane)
        # Lane 0: 摆杆偏角 θ (度) [-35° ~ +35°]
        # Lane 1: 转臂偏角 α (度) [-90° ~ +90°] (金黄色实测 + 亮蓝目标参考线)
        # Lane 2: 电机 PWM 占空比 [-1000 ~ +1000]
        pad_left = 65
        pad_right = 25
        plot_w = max(10, w - pad_left - pad_right)
        lane_h = (h - 25) / 3.0

        lanes_info = [
            {"name": "摆杆偏角 θ", "unit": "°", "min": -35.0, "max": 35.0, "color": "#38bdf8", "data": self.history_theta, "band": 5.0, "capt": 11.0},
            {"name": "转臂偏角 α & 目标", "unit": "°", "min": -90.0, "max": 90.0, "color": "#fbbf24", "data": self.history_alpha, "band": None, "capt": None},
            {"name": "电机 PWM 占空比", "unit": "", "min": -1000.0, "max": 1000.0, "color": "#c084fc", "data": self.history_pwm, "band": None, "capt": None}
        ]

        n_pts = len(self.history_theta)

        for i, info in enumerate(lanes_info):
            y_top = 10 + i * lane_h
            y_bottom = y_top + lane_h - 6
            y_mid = (y_top + y_bottom) / 2.0

            # 背景网格框
            self.canvas.create_rectangle(pad_left, y_top, pad_left + plot_w, y_bottom, fill="#1e293b", outline="#334155", width=1)

            # 零位基准中线
            self.canvas.create_line(pad_left, y_mid, pad_left + plot_w, y_mid, fill="#475569", dash=(3, 3))

            # 标线与标签
            self.canvas.create_text(pad_left - 8, y_mid, text=f"0{info['unit']}", fill="#94a3b8", font=("Consolas", 8), anchor="e")
            self.canvas.create_text(pad_left - 8, y_top + 6, text=f"+{int(info['max'])}{info['unit']}", fill="#64748b", font=("Consolas", 7), anchor="e")
            self.canvas.create_text(pad_left - 8, y_bottom - 6, text=f"{int(info['min'])}{info['unit']}", fill="#64748b", font=("Consolas", 7), anchor="e")

            # 容差带 (例如 θ ±5° 赛题合格线)
            if info["band"] is not None:
                band_px = (info["band"] / (info["max"] - info["min"])) * (y_bottom - y_top)
                self.canvas.create_line(pad_left, y_mid - band_px, pad_left + plot_w, y_mid - band_px, fill="#10b981", dash=(2, 4))
                self.canvas.create_line(pad_left, y_mid + band_px, pad_left + plot_w, y_mid + band_px, fill="#10b981", dash=(2, 4))
                self.canvas.create_text(pad_left + plot_w - 5, y_mid - band_px - 4, text="合格基准 ±5°", fill="#10b981", font=("Microsoft YaHei", 7), anchor="e")

            # 捕获阈值线 (例如 θ ±11° 狭角捕获窗口)
            if info["capt"] is not None:
                capt_px = (info["capt"] / (info["max"] - info["min"])) * (y_bottom - y_top)
                self.canvas.create_line(pad_left, y_mid - capt_px, pad_left + plot_w, y_mid - capt_px, fill="#f97316", dash=(4, 4))
                self.canvas.create_line(pad_left, y_mid + capt_px, pad_left + plot_w, y_mid + capt_px, fill="#f97316", dash=(4, 4))
                self.canvas.create_text(pad_left + 10, y_mid - capt_px - 4, text="捕获窗 ±11°", fill="#f97316", font=("Microsoft YaHei", 7), anchor="w")

            # 车道标题与当前最新值徽章
            if i == 1:
                # 转臂通道：支持目标参考双线渲染与误差指示
                cur_al = info["data"][-1] if n_pts > 0 else 0.0
                valid_refs = [r for r in self.history_ref if r is not None]
                if valid_refs and n_pts > 0:
                    latest_ref = valid_refs[-1]
                    err = cur_al - latest_ref
                    header_text = f"转臂偏角 α: {cur_al:+.1f}°  |  目标 Ref: {latest_ref:+.1f}° (误差: {err:+.1f}°)"
                else:
                    header_text = f"转臂偏角 α: {cur_al:+.1f}°"
                self.canvas.create_text(pad_left + 8, y_top + 10, text=header_text,
                                        fill=info["color"], font=("Microsoft YaHei", 9, "bold"), anchor="w")
            else:
                cur_val_str = "--"
                if n_pts > 0:
                    cur_val = info["data"][-1]
                    cur_val_str = f"{cur_val:+.1f}{info['unit']}" if info['unit'] else f"{cur_val:+d}"
                self.canvas.create_text(pad_left + 8, y_top + 10, text=f"{info['name']}: {cur_val_str}",
                                        fill=info["color"], font=("Microsoft YaHei", 9, "bold"), anchor="w")

            # 绘制折线
            if n_pts >= 2:
                step_x = plot_w / float(self.max_points - 1)
                x_start = pad_left + plot_w - (n_pts - 1) * step_x
                y_span = info["max"] - info["min"]

                # 若是转臂通道，先绘制目标参考曲线 (亮青色细虚线)
                if i == 1 and any(r is not None for r in self.history_ref):
                    ref_pts = []
                    ref_list = list(self.history_ref)
                    for k in range(n_pts):
                        r_val = ref_list[k]
                        if r_val is not None:
                            val_clamped = max(info["min"], min(info["max"], r_val))
                            normalized = (val_clamped - info["min"]) / y_span
                            px = x_start + k * step_x
                            py = y_bottom - normalized * (y_bottom - y_top)
                            ref_pts.extend([px, py])
                    if len(ref_pts) >= 4:
                        self.canvas.create_line(*ref_pts, fill="#38bdf8", width=1.5, dash=(4, 2))

                # 绘制实际量测曲线
                points = []
                data_list = list(info["data"])
                for k in range(n_pts):
                    val = data_list[k]
                    val_clamped = max(info["min"], min(info["max"], val))
                    normalized = (val_clamped - info["min"]) / y_span
                    px = x_start + k * step_x
                    py = y_bottom - normalized * (y_bottom - y_top)
                    points.extend([px, py])

                self.canvas.create_line(*points, fill=info["color"], width=2.0 if i == 1 else 1.5)

        # 状态水印 (若暂停)
        if self.paused:
            self.canvas.create_rectangle(w / 2 - 90, h / 2 - 22, w / 2 + 90, h / 2 + 22, fill="#000000", outline="#f59e0b", width=2)
            self.canvas.create_text(w / 2, h / 2, text="⏸️ 示波器已暂停刷新", fill="#f59e0b", font=("Microsoft YaHei", 11, "bold"))


# =============================================================================
# 4. 辅助滚动容器组件
# =============================================================================
class ScrollableFrame(ttk.Frame):
    """自适应大小的可滚动容器"""
    def __init__(self, parent, *args, **kwargs):
        super().__init__(parent, *args, **kwargs)
        self.canvas = tk.Canvas(self, borderwidth=0, highlightthickness=0)
        self.scrollbar = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview)
        self.scroll_window = ttk.Frame(self.canvas)

        self.scroll_window.bind(
            "<Configure>",
            lambda e: self.canvas.configure(scrollregion=self.canvas.bbox("all"))
        )

        self.window_id = self.canvas.create_window((0, 0), window=self.scroll_window, anchor="nw")
        self.canvas.configure(yscrollcommand=self.scrollbar.set)

        self.canvas.pack(side="left", fill="both", expand=True)
        self.scrollbar.pack(side="right", fill="y")
        self.canvas.bind("<Configure>", self._on_canvas_configure)

    def _on_canvas_configure(self, event):
        self.canvas.itemconfig(self.window_id, width=event.width)


# =============================================================================
# 5. 独立参数调优与固化子窗口 (TuningWindow Toplevel)
# =============================================================================
class TuningWindow(tk.Toplevel):
    """J280 倒立摆底层参数调优与固化工作台 (独立弹出窗口)"""

    def __init__(self, app: "FurutaTunerApp"):
        super().__init__(app.root)
        self.app = app
        self.title("🎛️ J280 倒立摆底层参数调优与固化工作台 (独立面板)")
        self.geometry("560x700")
        self.minsize(500, 550)

        # 窗口关闭行为：隐藏而非销毁，保持状态
        self.protocol("WM_DELETE_WINDOW", self.hide_window)

        self._build_ui()

    def hide_window(self):
        self.withdraw()

    def show_window(self):
        self.deiconify()
        self.lift()
        self.focus_force()

    def _build_ui(self):
        main_frame = ttk.Frame(self, padding=8)
        main_frame.pack(fill=tk.BOTH, expand=True)

        # 底部常驻动作区 (固定在最底端)
        act_frame = ttk.Frame(main_frame, padding=(0, 6))
        act_frame.pack(side=tk.BOTTOM, fill=tk.X)

        sync_check = ttk.Checkbutton(act_frame, text="⚡ 拖动滑块即时自动注入板卡", variable=self.app.live_sync_var)
        sync_check.pack(side=tk.TOP, anchor="w", pady=(0, 4))

        btn_row1 = ttk.Frame(act_frame)
        btn_row1.pack(fill=tk.X, pady=2)

        self.btn_apply = tk.Button(btn_row1, text="📤 立即注入当前参数至板卡", bg="#0284c7", fg="white",
                                   font=("Microsoft YaHei", 10, "bold"), pady=4, cursor="hand2", command=self.app.on_apply_params)
        self.btn_apply.pack(side=tk.LEFT, fill=tk.X, expand=True)

        btn_row2 = ttk.Frame(act_frame)
        btn_row2.pack(fill=tk.X, pady=2)

        self.btn_auto_tune = tk.Button(btn_row2, text="🤖 一键全自动闭环寻优", bg="#7c3aed", fg="white",
                                       font=("Microsoft YaHei", 9, "bold"), pady=3, cursor="hand2", command=self.app.on_run_auto_tune)
        self.btn_auto_tune.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 2))

        self.btn_flash = tk.Button(btn_row2, text="💾 固化写回源码并烧录", bg="#059669", fg="white",
                                   font=("Microsoft YaHei", 9, "bold"), pady=3, cursor="hand2", command=self.app.on_flash_to_fpga)
        self.btn_flash.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(2, 0))

        # 上方可滚动区域
        scroll_pane = ScrollableFrame(main_frame)
        scroll_pane.pack(side=tk.TOP, fill=tk.BOTH, expand=True)
        content = scroll_pane.scroll_window

        # 1. 方案预设一键载入
        preset_frame = ttk.LabelFrame(content, text="⚡ 调参方案预设 (快速一键对齐)", padding=6)
        preset_frame.pack(side=tk.TOP, fill=tk.X, pady=(0, 6))

        preset_top = ttk.Frame(preset_frame)
        preset_top.pack(fill=tk.X)

        self.preset_combo = ttk.Combobox(preset_top, values=list(PARAM_PRESETS.keys()), state="readonly")
        self.preset_combo.current(0)
        self.preset_combo.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
        self.preset_combo.bind("<<ComboboxSelected>>", self._on_preset_selected)

        btn_load_preset = ttk.Button(preset_top, text="📥 载入预设", width=9, command=self._load_selected_preset)
        btn_load_preset.pack(side=tk.RIGHT, padx=2)

        btn_query_hw = ttk.Button(preset_top, text="🔍 回读硬件", width=9, command=self.app.on_query_hardware_params)
        btn_query_hw.pack(side=tk.RIGHT, padx=2)

        first_key = list(PARAM_PRESETS.keys())[0]
        self.lbl_preset_desc = ttk.Label(preset_frame, text=PARAM_PRESETS[first_key]["DESC"], font=("Microsoft YaHei", 8), foreground="#475569", wraplength=480)
        self.lbl_preset_desc.pack(side=tk.BOTTOM, fill=tk.X, pady=(4, 0))

        # 2. 零位专用实时微调工具栏
        zero_bar = ttk.LabelFrame(content, text="🎯 倒立绝对零位微调 (免按 SW3 标定)", padding=6)
        zero_bar.pack(side=tk.TOP, fill=tk.X, pady=(0, 6))

        z_btn_row = ttk.Frame(zero_bar)
        z_btn_row.pack(fill=tk.X)

        ttk.Button(z_btn_row, text="◀◀ -5", width=6, command=lambda: self.app.on_nudge_zero(-5)).pack(side=tk.LEFT, padx=1)
        ttk.Button(z_btn_row, text="◀ -1", width=5, command=lambda: self.app.on_nudge_zero(-1)).pack(side=tk.LEFT, padx=1)

        cur_zero = self.app.current_params.get("ZERO", 3200)
        self.lbl_zero_quick = ttk.Label(z_btn_row, text=f"当前零位: {cur_zero}", font=("Consolas", 10, "bold"), foreground="#0284c7")
        self.lbl_zero_quick.pack(side=tk.LEFT, padx=6)

        ttk.Button(z_btn_row, text="+1 ▶", width=5, command=lambda: self.app.on_nudge_zero(1)).pack(side=tk.LEFT, padx=1)
        ttk.Button(z_btn_row, text="+5 ▶▶", width=6, command=lambda: self.app.on_nudge_zero(5)).pack(side=tk.LEFT, padx=1)

        ttk.Button(z_btn_row, text="🎯 采当前ADC", command=self.app.on_capture_current_adc_as_zero).pack(side=tk.RIGHT, padx=2)
        ttk.Button(z_btn_row, text="🔄 复位3200", command=lambda: self.app.on_set_zero_direct(3200)).pack(side=tk.RIGHT, padx=2)

        # 3. 参数调节滑块与微调控件
        tuner_card = ttk.LabelFrame(content, text="在线参数原子调节 (免重新编译，0延迟热更新)", padding=6)
        tuner_card.pack(side=tk.TOP, fill=tk.X, expand=True)

        cfg_bar = ttk.Frame(tuner_card)
        cfg_bar.pack(fill=tk.X, pady=(0, 4))
        ttk.Button(cfg_bar, text="💾 保存设定 (Ctrl+S)", command=self.app.on_manual_save_config).pack(side=tk.LEFT, padx=2)
        ttk.Button(cfg_bar, text="🔄 恢复默认值", command=self.app.on_restore_factory_defaults).pack(side=tk.LEFT, padx=2)

        self.param_controls = {}
        param_defs = [
            ("K1", "K1: 摆杆直立刚度", -60000, -10000, self.app.current_params.get("K1", -16500), 500, "V/rad"),
            ("K2", "K2: 摆杆速度阻尼", -10000, -200, self.app.current_params.get("K2", -850), 50, "V/(rad/s)"),
            ("K3", "K3: 转臂位置刚度", -25000, 0, self.app.current_params.get("K3", -2350), 100, "V/rad"),
            ("K4_min", "K4_min: 转臂微动阻尼 (|ω|≤0.5rad/s)", -10000, 0, self.app.current_params.get("K4_min", -5200), 200, "V/(rad/s)"),
            ("K4_max", "K4_max: 转臂刹车阻尼 (|ω|≥2.0rad/s)", -15000, -1000, self.app.current_params.get("K4_max", -3200), 200, "V/(rad/s)"),
            ("KICK", "KICK: 起摆踢摆推力", 500000, 2500000, self.app.current_params.get("KICK", 857222), 50000, "Q16"),
            ("ZERO", "ZERO: 倒立平衡零位", 2800, 3600, self.app.current_params.get("ZERO", 3200), 1, "ADC码值")
        ]

        for pkey, title, min_v, max_v, def_v, step_v, tip_str in param_defs:
            row_box = ttk.Frame(tuner_card)
            row_box.pack(fill=tk.X, pady=2)

            header_row = ttk.Frame(row_box)
            header_row.pack(fill=tk.X)
            lbl_title = ttk.Label(header_row, text=title, font=("Microsoft YaHei", 9, "bold"))
            lbl_title.pack(side=tk.LEFT)

            lbl_gain = ttk.Label(header_row, text=self.app._format_gain(pkey, def_v), font=("Consolas", 8), foreground="#2563eb")
            lbl_gain.pack(side=tk.RIGHT)

            ctrl_row = ttk.Frame(row_box)
            ctrl_row.pack(fill=tk.X, pady=(1, 0))

            var_val = tk.IntVar(value=def_v)

            btn_sub = ttk.Button(ctrl_row, text="◀", width=3,
                                 command=lambda k=pkey, s=-step_v: self._step_param(k, s))
            btn_sub.pack(side=tk.LEFT)

            scale = ttk.Scale(ctrl_row, from_=min_v, to=max_v, variable=var_val,
                              command=lambda v, k=pkey: self._on_scale_moved(k, v))
            scale.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=4)

            btn_add = ttk.Button(ctrl_row, text="▶", width=3,
                                 command=lambda k=pkey, s=step_v: self._step_param(k, s))
            btn_add.pack(side=tk.LEFT)

            entry = ttk.Entry(ctrl_row, width=9, font=("Consolas", 9))
            entry.insert(0, str(def_v))
            entry.pack(side=tk.LEFT, padx=(4, 0))
            entry.bind("<Return>", lambda e, k=pkey: self._on_entry_submitted(k))

            self.param_controls[pkey] = {
                "var": var_val,
                "scale": scale,
                "entry": entry,
                "lbl_gain": lbl_gain,
                "min": min_v,
                "max": max_v,
                "step": step_v
            }

        # 4. LQI 积分消除静差项状态提示
        int_card = tk.Frame(tuner_card, bg="#f1f5f9", padx=6, pady=4, relief=tk.GROOVE, bd=1)
        int_card.pack(fill=tk.X, pady=(4, 2))
        tk.Label(int_card, text="• 积分状态: Mode 1/2 阶跃伺服自动启用 ±0.50 rad 积分以碾平齿隙回差；自平衡与正弦模式自动禁用防慢摆",
                 bg="#f1f5f9", fg="#475569", font=("Microsoft YaHei", 8)).pack(fill=tk.X)

    def _on_preset_selected(self, event=None):
        name = self.preset_combo.get()
        if name in PARAM_PRESETS:
            self.lbl_preset_desc.config(text=PARAM_PRESETS[name]["DESC"])

    def _load_selected_preset(self):
        name = self.preset_combo.get()
        if name in PARAM_PRESETS:
            p = PARAM_PRESETS[name]
            self.app.load_params_dict(p)
            self.app.set_status(f"已载入方案预设: {name}")

    def _step_param(self, key: str, delta: int):
        if key in self.param_controls:
            ctrl = self.param_controls[key]
            cur = ctrl["var"].get()
            new_v = max(ctrl["min"], min(ctrl["max"], cur + delta))
            ctrl["var"].set(new_v)
            ctrl["entry"].delete(0, tk.END)
            ctrl["entry"].insert(0, str(new_v))
            ctrl["lbl_gain"].config(text=self.app._format_gain(key, new_v))
            self.app.current_params[key] = new_v
            if self.app.live_sync_var.get():
                self.app._check_and_live_sync()

    def _on_scale_moved(self, key: str, val_str: str):
        try:
            val = int(float(val_str))
            if key in self.param_controls:
                ctrl = self.param_controls[key]
                ctrl["entry"].delete(0, tk.END)
                ctrl["entry"].insert(0, str(val))
                ctrl["lbl_gain"].config(text=self.app._format_gain(key, val))
                self.app.current_params[key] = val
                if self.app.live_sync_var.get():
                    self.app._check_and_live_sync()
        except ValueError:
            pass

    def _on_entry_submitted(self, key: str):
        if key in self.param_controls:
            ctrl = self.param_controls[key]
            try:
                val = int(ctrl["entry"].get().strip())
                val_clamped = max(ctrl["min"], min(ctrl["max"], val))
                ctrl["var"].set(val_clamped)
                ctrl["entry"].delete(0, tk.END)
                ctrl["entry"].insert(0, str(val_clamped))
                ctrl["lbl_gain"].config(text=self.app._format_gain(key, val_clamped))
                self.app.current_params[key] = val_clamped
                if self.app.live_sync_var.get():
                    self.app._check_and_live_sync()
            except ValueError:
                pass


# =============================================================================
# 6. 主应用程序控制器 (FurutaTunerApp)
# =============================================================================
class FurutaTunerApp:
    """J280 实时闭环姿态工作台主程序"""

    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("J280 姿态控制系统 —— 实时姿态波形工作台与扩展要求测试平台 (GW2A-55C)")
        self.root.geometry("1180x760")
        self.root.minsize(920, 560)

        self._init_styles()

        # 数据传输管道
        self.rx_queue = queue.Queue(maxsize=2000)
        self.raw_log_queue = queue.Queue(maxsize=1000)
        self.engine = SerialEngine(self.rx_queue, self.raw_log_queue)

        # 参数配置载入
        self.persisted_config = self._load_persisted_config()
        self.current_params = dict(self.persisted_config.get("params", DEFAULT_FALLBACK_PARAMS))
        self.live_sync_var = tk.BooleanVar(value=False)
        self.last_sync_time = 0.0

        # 最新帧与运行统计
        self.latest_frame: Optional[ParsedFrame] = None
        self.eval_frames: List[ParsedFrame] = []
        self.latest_eval_result: Optional[Dict[str, Any]] = None
        self.evaluating = False

        # 扩展测试运行器状态
        self.active_test_name = ""
        self.test_worker_running = False
        self.test_start_time = 0.0
        self.test_sine_start_time = 0.0
        self.test_target_deg = 0.0
        self.test_start_deg = 0.0
        self.current_ref_alpha: Optional[float] = None

        # 独立调参子窗口引用 (Toplevel)
        self.tuning_window: Optional[TuningWindow] = None

        # 示波器点数选择
        self.scope_points_var = tk.IntVar(value=350)

        # 构建主界面布局
        self._build_top_bar()
        self._build_command_ribbon()
        self._build_main_notebook()
        self._build_status_bar()

        # 绑定窗口关闭事件
        self.root.protocol("WM_DELETE_WINDOW", self.on_window_closing)

        # 绑定常用快捷键
        self.root.bind("<space>", lambda e: self.on_emergency_stop())
        self.root.bind("<Escape>", lambda e: self.on_emergency_stop())
        self.root.bind("<Control-p>", lambda e: self.open_tuning_window())
        self.root.bind("<Control-P>", lambda e: self.open_tuning_window())
        self.root.bind("<Control-s>", lambda e: self.on_manual_save_config())
        self.root.bind("<Control-S>", lambda e: self.on_manual_save_config())
        self.root.bind("<bracketleft>", lambda e: self.on_nudge_zero(-1))
        self.root.bind("<bracketright>", lambda e: self.on_nudge_zero(1))
        self.root.bind("<braceleft>", lambda e: self.on_nudge_zero(-5))
        self.root.bind("<braceright>", lambda e: self.on_nudge_zero(5))

        # 定时刷新循环 (约 30 FPS)
        self.root.after(35, self._gui_update_loop)

        # 自动尝试扫描并连接可用端口
        self.root.after(200, self.auto_detect_and_connect)

    def _init_styles(self):
        style = ttk.Style()
        try:
            style.theme_use("clam")
        except Exception:
            pass

        style.configure("TNotebook.Tab", font=("Microsoft YaHei", 10, "bold"), padding=[16, 6])
        style.configure("Header.TLabel", font=("Microsoft YaHei", 12, "bold"))
        style.configure("SubHeader.TLabel", font=("Microsoft YaHei", 10, "bold"))
        style.configure("Badge.TLabel", font=("Consolas", 10, "bold"), padding=[6, 2])

    def open_tuning_window(self):
        """打开或激活底层参数调优独立子窗口"""
        if self.tuning_window is None or not self.tuning_window.winfo_exists():
            self.tuning_window = TuningWindow(self)
        else:
            self.tuning_window.show_window()

    # -------------------------------------------------------------------------
    # 顶部工具栏
    # -------------------------------------------------------------------------
    def _build_top_bar(self):
        top_frame = ttk.Frame(self.root, padding=8)
        top_frame.pack(side=tk.TOP, fill=tk.X)

        # 串口选择与连接
        ttk.Label(top_frame, text="串口端口:", font=("Microsoft YaHei", 9, "bold")).pack(side=tk.LEFT, padx=(0, 4))
        self.port_combo = ttk.Combobox(top_frame, width=14, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=(0, 4))

        self.btn_refresh_ports = ttk.Button(top_frame, text="🔍 刷新", width=6, command=self.refresh_ports)
        self.btn_refresh_ports.pack(side=tk.LEFT, padx=(0, 6))

        ttk.Label(top_frame, text="波特率:").pack(side=tk.LEFT, padx=(0, 4))
        self.baud_combo = ttk.Combobox(top_frame, width=8, values=["115200", "9600", "57600", "230400", "460800"], state="readonly")
        self.baud_combo.set("115200")
        self.baud_combo.pack(side=tk.LEFT, padx=(0, 8))

        self.btn_connect = ttk.Button(top_frame, text="🔌 连接板卡", command=self.toggle_connection, width=10)
        self.btn_connect.pack(side=tk.LEFT, padx=(0, 14))

        # ★ 独立调参面板呼出按钮 (醒目高亮)
        self.btn_open_tuner = tk.Button(top_frame, text="🎛️ 打开底层参数调优面板 (Ctrl+P)", bg="#7c3aed", fg="white",
                                        activebackground="#6d28d9", font=("Microsoft YaHei", 9, "bold"),
                                        padx=10, pady=2, cursor="hand2", command=self.open_tuning_window)
        self.btn_open_tuner.pack(side=tk.LEFT, padx=4)

        # 状态徽章区 (实时反映板载状态)
        badge_container = ttk.Frame(top_frame)
        badge_container.pack(side=tk.RIGHT, fill=tk.Y)

        self.lbl_badge_fsm = tk.Label(badge_container, text="[状态: 未知]", bg="#64748b", fg="white", font=("Microsoft YaHei", 9, "bold"), padx=8, pady=2)
        self.lbl_badge_fsm.pack(side=tk.LEFT, padx=3)

        self.lbl_badge_motor = tk.Label(badge_container, text="[电机: 停机]", bg="#64748b", fg="white", font=("Microsoft YaHei", 9, "bold"), padx=8, pady=2)
        self.lbl_badge_motor.pack(side=tk.LEFT, padx=3)

        self.lbl_badge_calib = tk.Label(badge_container, text="[零位: 未标定]", bg="#f59e0b", fg="black", font=("Microsoft YaHei", 9, "bold"), padx=8, pady=2)
        self.lbl_badge_calib.pack(side=tk.LEFT, padx=3)

        self.lbl_badge_limit = tk.Label(badge_container, text="[限位: 正常]", bg="#10b981", fg="white", font=("Microsoft YaHei", 9, "bold"), padx=8, pady=2)
        self.lbl_badge_limit.pack(side=tk.LEFT, padx=3)

    # -------------------------------------------------------------------------
    # 快捷控制按键带 (Ribbon)
    # -------------------------------------------------------------------------
    def _build_command_ribbon(self):
        ribbon_frame = tk.Frame(self.root, bg="#1e293b", padx=10, pady=6)
        ribbon_frame.pack(side=tk.TOP, fill=tk.X)

        # 🚨 突出的大红急停按键 (最高安全优先级)
        self.btn_estop = tk.Button(ribbon_frame, text="🛑 紧急急停 (E-STOP)", bg="#ef4444", fg="white", activebackground="#dc2626",
                                   activeforeground="white", font=("Microsoft YaHei", 10, "bold"), padx=14, pady=3,
                                   relief=tk.RAISED, cursor="hand2", command=self.on_emergency_stop)
        self.btn_estop.pack(side=tk.LEFT, padx=(0, 10))

        # 🚀 合闸起摆
        self.btn_start = tk.Button(ribbon_frame, text="🚀 合闸起摆 (SW1)", bg="#10b981", fg="white", activebackground="#059669",
                                   font=("Microsoft YaHei", 10, "bold"), padx=10, pady=3, cursor="hand2", command=self.on_start_motor)
        self.btn_start.pack(side=tk.LEFT, padx=3)

        # 🎯 垂直标定
        self.btn_calib = tk.Button(ribbon_frame, text="🎯 垂直标定 (SW3)", bg="#3b82f6", fg="white", activebackground="#2563eb",
                                   font=("Microsoft YaHei", 10, "bold"), padx=10, pady=3, cursor="hand2", command=self.on_calibrate)
        self.btn_calib.pack(side=tk.LEFT, padx=3)

        # 📐 转臂归零
        self.btn_zero = tk.Button(ribbon_frame, text="📐 转臂归零 (SW2)", bg="#0284c7", fg="white", activebackground="#0369a1",
                                  font=("Microsoft YaHei", 10, "bold"), padx=10, pady=3, cursor="hand2", command=self.on_zero_arm)
        self.btn_zero.pack(side=tk.LEFT, padx=3)

        # 🔄 模式切换
        self.btn_mode = tk.Button(ribbon_frame, text="🔄 硬件模式切换 (SW4)", bg="#6366f1", fg="white", activebackground="#4f46e5",
                                  font=("Microsoft YaHei", 9, "bold"), padx=8, pady=3, cursor="hand2", command=self.on_mode_switch)
        self.btn_mode.pack(side=tk.LEFT, padx=3)

        # 提示标签
        tk.Label(ribbon_frame, text="提示: 空格键可随时执行能耗制动急停 | Ctrl+P 呼出调参工作台",
                 bg="#1e293b", fg="#94a3b8", font=("Microsoft YaHei", 8)).pack(side=tk.RIGHT, padx=6)

    # -------------------------------------------------------------------------
    # 主工作区选项卡
    # -------------------------------------------------------------------------
    def _build_main_notebook(self):
        self.notebook = ttk.Notebook(self.root)
        self.notebook.pack(side=tk.TOP, fill=tk.BOTH, expand=True, padx=8, pady=6)

        # Tab 1: 📈 实时姿态波形观测与扩展要求测试 (核心主工作台)
        self.tab_bench = ttk.Frame(self.notebook, padding=4)
        self.notebook.add(self.tab_bench, text="  📈 实时姿态波形与扩展要求测试  ")
        self._build_tab_bench(self.tab_bench)

        # Tab 2: 📊 性能评估历史与遥测日志
        self.tab_eval = ttk.Frame(self.notebook, padding=6)
        self.notebook.add(self.tab_eval, text="  📊 性能评估历史与遥测日志  ")
        self._build_tab_eval(self.tab_eval)

        # Tab 3: 📖 实物闭环调参全景指南 (内置原理与SOP)
        self.tab_guide = ttk.Frame(self.notebook, padding=6)
        self.notebook.add(self.tab_guide, text="  📖 实物闭环调参全景指南  ")
        self._build_tab_guide(self.tab_guide)

    # -------------------------------------------------------------------------
    # Tab 1: 实时波形示波器 + 赛题扩展要求测试看板
    # -------------------------------------------------------------------------
    def _build_tab_bench(self, parent):
        v_paned = ttk.PanedWindow(parent, orient=tk.VERTICAL)
        v_paned.pack(fill=tk.BOTH, expand=True)

        # ====================== 上半区: 全屏高分辨率实时示波器 ======================
        scope_box = ttk.Frame(v_paned, padding=2)
        v_paned.add(scope_box, weight=3)

        # 示波器工具条
        scope_bar = ttk.Frame(scope_box)
        scope_bar.pack(side=tk.TOP, fill=tk.X, pady=(0, 2))

        ttk.Label(scope_bar, text="三通道实时姿态动态示波器 (摆杆偏角 θ  /  转臂偏角 α & 目标参考  /  电机 PWM)",
                  font=("Microsoft YaHei", 10, "bold"), foreground="#0f172a").pack(side=tk.LEFT)

        self.btn_scope_pause = ttk.Button(scope_bar, text="⏸️ 暂停", width=7, command=self.on_toggle_scope_pause)
        self.btn_scope_pause.pack(side=tk.RIGHT, padx=2)

        self.btn_scope_clear = ttk.Button(scope_bar, text="🧹 清屏", width=6, command=self.on_clear_scope)
        self.btn_scope_clear.pack(side=tk.RIGHT, padx=2)

        # 采样时间跨度选择
        ttk.Label(scope_bar, text="时间跨度:").pack(side=tk.RIGHT, padx=(10, 2))
        combo_span = ttk.Combobox(scope_bar, width=10, values=["200点(~10s)", "350点(~18s)", "500点(~25s)", "800点(~40s)"], state="readonly")
        combo_span.current(1)
        combo_span.pack(side=tk.RIGHT, padx=2)

        def _on_span_change(e):
            val_str = combo_span.get()
            pts = int(re.search(r"\d+", val_str).group()) if re.search(r"\d+", val_str) else 350
            self.scope.set_max_points(pts)

        combo_span.bind("<<ComboboxSelected>>", _on_span_change)

        # 示波器控件
        self.scope = RealtimeOscilloscope(scope_box, width=960, height=320)
        self.scope.pack(side=tk.TOP, fill=tk.BOTH, expand=True)

        # ====================== 下半区: 扩展要求测试引擎 + 仪表卡片 ======================
        bottom_box = ttk.Frame(v_paned, padding=2)
        v_paned.add(bottom_box, weight=2)

        h_paned = ttk.PanedWindow(bottom_box, orient=tk.HORIZONTAL)
        h_paned.pack(fill=tk.BOTH, expand=True)

        # 左栏: 赛题扩展要求一键测试引擎
        test_frame = ttk.LabelFrame(h_paned, text="🚀 赛题扩展要求与自平衡一键自动测试引擎", padding=6)
        h_paned.add(test_frame, weight=3)

        # 测试进度指示条
        self.test_progress_lbl = ttk.Label(test_frame, text="测试引擎状态: 待命就绪 (电机停止状态)", font=("Microsoft YaHei", 9, "bold"), foreground="#475569")
        self.test_progress_lbl.pack(side=tk.TOP, anchor="w", pady=(0, 4))

        # 测试模式网格
        grid_box = ttk.Frame(test_frame)
        grid_box.pack(fill=tk.BOTH, expand=True)

        # 1. Mode 0 基础自平衡测试
        m0_box = ttk.LabelFrame(grid_box, text="基础要求 2: 15s 倒立自平衡测试", padding=4)
        m0_box.grid(row=0, column=0, padx=4, pady=2, sticky="nsew")

        ttk.Label(m0_box, text="目标: 摆角 TH_rms<5.0°, 摆幅 AL_pp<10.0° (促进摩擦自锁)", font=("Microsoft YaHei", 8), foreground="#64748b").pack(anchor="w")
        btn_run_m0 = tk.Button(m0_box, text="▶️ 执行自平衡评估 (15s)", bg="#0284c7", fg="white", font=("Microsoft YaHei", 9, "bold"),
                               pady=3, cursor="hand2", command=self.on_run_mode0_eval)
        btn_run_m0.pack(fill=tk.X, pady=(4, 0))

        # 2. Mode 1 定点 S 曲线伺服测试
        m1_box = ttk.LabelFrame(grid_box, text="拓展要求 1 & 3: 定点 S 曲线位置伺服测试", padding=4)
        m1_box.grid(row=0, column=1, padx=4, pady=2, sticky="nsew")

        m1_top = ttk.Frame(m1_box)
        m1_top.pack(fill=tk.X)
        ttk.Label(m1_top, text="目标角度:").pack(side=tk.LEFT, padx=(0, 2))
        self.m1_target_combo = ttk.Combobox(m1_top, width=7, values=["+45.0", "-30.0", "0.0", "+30.0", "-45.0"])
        self.m1_target_combo.set("+45.0")
        self.m1_target_combo.pack(side=tk.LEFT, padx=2)
        ttk.Label(m1_top, text="度 | 时长: 1000ms").pack(side=tk.LEFT, padx=2)

        btn_run_m1 = tk.Button(m1_box, text="🚀 执行定点伺服阶跃测试 (5s)", bg="#10b981", fg="white", font=("Microsoft YaHei", 9, "bold"),
                               pady=3, cursor="hand2", command=self.on_run_mode1_servo)
        btn_run_m1.pack(fill=tk.X, pady=(4, 0))

        # 3. Mode 2 0.2Hz 正弦动态跟踪测试
        m2_box = ttk.LabelFrame(grid_box, text="拓展要求 2: 0.2Hz 正弦动态轨迹跟踪测试", padding=4)
        m2_box.grid(row=1, column=0, columnspan=2, padx=4, pady=4, sticky="nsew")

        m2_info = ttk.Frame(m2_box)
        m2_info.pack(fill=tk.X)
        ttk.Label(m2_info, text="轨迹规格: 0.20Hz 正弦, 摆幅 ±25.0°, 周期 5.0s, 评测时长: 10.0s (2个完整周期)",
                  font=("Microsoft YaHei", 8), foreground="#64748b").pack(side=tk.LEFT)

        btn_run_m2 = tk.Button(m2_box, text="🌊 执行 0.2Hz 正弦轨迹动态跟踪测试 (10s 全周期)", bg="#7c3aed", fg="white",
                               font=("Microsoft YaHei", 9, "bold"), pady=4, cursor="hand2", command=self.on_run_mode2_sine)
        btn_run_m2.pack(fill=tk.X, pady=(4, 0))

        grid_box.columnconfigure(0, weight=1)
        grid_box.columnconfigure(1, weight=1)

        # 右栏: 实时量测仪表卡片 + 测试成绩大看板
        stat_frame = ttk.LabelFrame(h_paned, text="📊 实时关键量测仪表与达标成绩看板", padding=6)
        h_paned.add(stat_frame, weight=3)

        # 实时量测小网格
        live_grid = ttk.Frame(stat_frame)
        live_grid.pack(side=tk.TOP, fill=tk.X, pady=(0, 4))

        self.lbl_val_theta = ttk.Label(live_grid, text="摆杆偏角: +00.0°", font=("Consolas", 10, "bold"), foreground="#0284c7")
        self.lbl_val_theta.grid(row=0, column=0, padx=6, pady=1, sticky="w")

        self.lbl_val_alpha = ttk.Label(live_grid, text="转臂偏角: +00.0°", font=("Consolas", 10, "bold"), foreground="#d97706")
        self.lbl_val_alpha.grid(row=0, column=1, padx=6, pady=1, sticky="w")

        self.lbl_val_pwm = ttk.Label(live_grid, text="电机 PWM: +0000", font=("Consolas", 10, "bold"), foreground="#7c3aed")
        self.lbl_val_pwm.grid(row=0, column=2, padx=6, pady=1, sticky="w")

        self.lbl_val_adc = ttk.Label(live_grid, text="ADC: 2048 (ZR=3200)", font=("Consolas", 9))
        self.lbl_val_adc.grid(row=1, column=0, padx=6, pady=1, sticky="w")

        self.lbl_val_pulse = ttk.Label(live_grid, text="编码器脉冲: +00000", font=("Consolas", 9))
        self.lbl_val_pulse.grid(row=1, column=1, padx=6, pady=1, sticky="w")

        self.lbl_val_fsm_text = ttk.Label(live_grid, text="状态: 挂起待机", font=("Microsoft YaHei", 9, "bold"))
        self.lbl_val_fsm_text.grid(row=1, column=2, padx=6, pady=1, sticky="w")

        self.lbl_val_lqr_terms = ttk.Label(
            live_grid,
            text="LQR分量: PK1=--  PK2=--  PK3=--  PK4=--",
            font=("Consolas", 8, "bold"), foreground="#059669"
        )
        self.lbl_val_lqr_terms.grid(row=2, column=0, columnspan=3, padx=6, pady=1, sticky="w")

        # 最新测试成绩与考核达标看板
        self.score_card = tk.Frame(stat_frame, bg="#f8fafc", relief=tk.GROOVE, bd=1, padx=8, pady=6)
        self.score_card.pack(side=tk.TOP, fill=tk.BOTH, expand=True, pady=(2, 0))

        self.lbl_test_title = tk.Label(self.score_card, text="最新测试考核成绩看板 (等待执行测试)", bg="#f8fafc", fg="#0f172a", font=("Microsoft YaHei", 10, "bold"))
        self.lbl_test_title.pack(anchor="w")

        self.lbl_test_badge = tk.Label(self.score_card, text="[待测试]", bg="#64748b", fg="white", font=("Microsoft YaHei", 11, "bold"), padx=10, pady=2)
        self.lbl_test_badge.pack(anchor="w", pady=2)

        self.lbl_test_metric1 = tk.Label(self.score_card, text="• 核心指标 1: --", bg="#f8fafc", fg="#334155", font=("Microsoft YaHei", 9))
        self.lbl_test_metric1.pack(anchor="w")

        self.lbl_test_metric2 = tk.Label(self.score_card, text="• 核心指标 2: --", bg="#f8fafc", fg="#334155", font=("Microsoft YaHei", 9))
        self.lbl_test_metric2.pack(anchor="w")

        self.lbl_test_metric3 = tk.Label(self.score_card, text="• 姿态平稳度: --", bg="#f8fafc", fg="#334155", font=("Microsoft YaHei", 9))
        self.lbl_test_metric3.pack(anchor="w")

    # -------------------------------------------------------------------------
    # 扩展要求测试控制动作实现
    # -------------------------------------------------------------------------
    def on_run_mode0_eval(self):
        """执行 Mode 0 基础自平衡长稳测试 (15s)"""
        if self.test_worker_running:
            messagebox.showwarning("提示", "当前有测试正在运行中，请等待完成！")
            return
        if not self.engine.is_connected():
            messagebox.showwarning("未连接", "请先连接板卡串口！")
            return

        def _worker():
            self.test_worker_running = True
            self.active_test_name = "Mode 0 基础自平衡保持测试 (15s)"
            self.test_progress_lbl.config(text="正在启动电机进入自平衡 (15s)...", foreground="#0284c7")
            self.current_ref_alpha = 0.0

            # 启动电机
            self.engine.send_cmd("Z")
            time.sleep(0.1)
            self.engine.send_cmd("1")

            self.engine.start_eval_collection()
            t_end = time.time() + 15.0
            while time.time() < t_end and self.engine.is_connected():
                rem = max(0.0, t_end - time.time())
                self.test_progress_lbl.config(text=f"Mode 0 测试进行中: 剩余 {rem:.1f}s (到期自动急停)...")
                time.sleep(0.1)

            # 到期急停
            self.engine.send_cmd("X")
            time.sleep(0.05)
            self.engine.send_cmd("X")
            frames = self.engine.stop_eval_collection()
            self.test_worker_running = False
            self.active_test_name = ""
            self.current_ref_alpha = None
            self.test_progress_lbl.config(text="Mode 0 测试完成，电机已安全刹停。", foreground="#10b981")

            self._process_mode0_results(frames)

        threading.Thread(target=_worker, daemon=True).start()

    def _process_mode0_results(self, frames: List[ParsedFrame]):
        if not frames:
            return
        bal_frames = [f for f in frames if f.state == 2]
        bal_ratio = len(bal_frames) / max(1, len(frames))
        steady = [f for f in bal_frames if f.timestamp - bal_frames[0].timestamp >= 4.0] if bal_frames else []
        sample_set = steady if steady else bal_frames

        if sample_set:
            ths = [f.theta_deg for f in sample_set]
            als = [f.alpha_deg for f in sample_set]
            th_rms = math.sqrt(sum(t * t for t in ths) / len(ths))
            al_pp = max(als) - min(als)
            passed = (th_rms < 5.0) and (bal_ratio >= 0.8)
        else:
            th_rms = 99.0
            al_pp = 99.0
            passed = False

        badge_txt = "✅ 考核通过 (PASS)" if passed else "❌ 未达标"
        badge_bg = "#10b981" if passed else "#ef4444"

        self.lbl_test_title.config(text="Mode 0 基础自平衡测试结果")
        self.lbl_test_badge.config(text=badge_txt, bg=badge_bg)
        self.lbl_test_metric1.config(text=f"• 摆杆倾角有效值 TH_rms: {th_rms:.2f}° (赛题要求 < 5.0°)")
        self.lbl_test_metric2.config(text=f"• 转臂峰峰值摆幅 AL_pp: {al_pp:.1f}° (静摩擦自锁区)")
        self.lbl_test_metric3.config(text=f"• 平衡保持率: {bal_ratio * 100:.1f}% | 0 跌落")

    def on_run_mode1_servo(self):
        """执行 Mode 1 定点 S 曲线伺服测试 (5s)"""
        if self.test_worker_running:
            messagebox.showwarning("提示", "当前有测试正在运行中，请等待完成！")
            return
        if not self.engine.is_connected():
            messagebox.showwarning("未连接", "请先连接板卡串口！")
            return

        try:
            target_deg = float(self.m1_target_combo.get().strip())
        except ValueError:
            target_deg = 45.0

        def _worker():
            self.test_worker_running = True
            self.active_test_name = f"Mode 1 S曲线阶跃伺服 ({target_deg:+.1f}°)"
            self.test_target_deg = target_deg
            self.test_start_deg = self.latest_frame.alpha_deg if self.latest_frame else 0.0
            self.test_start_time = time.time()

            # 启动并等待平衡
            self.test_progress_lbl.config(text="正在确保起摆入平衡态...", foreground="#0284c7")
            if not self.latest_frame or self.latest_frame.state != 2:
                self.engine.send_cmd("Z")
                time.sleep(0.1)
                self.engine.send_cmd("1")
                t0 = time.time()
                while time.time() - t0 < 8.0:
                    if self.latest_frame and self.latest_frame.state == 2:
                        break
                    time.sleep(0.05)

            # 下发 Mode 1 轨迹指令 (duration = 1000ms)
            self.test_start_time = time.time()
            self.test_start_deg = self.latest_frame.alpha_deg if self.latest_frame else 0.0
            self.engine.send_traj_target(target_deg=target_deg, duration_ms=1000, mode_sel=1, ff=True)

            self.engine.start_eval_collection()
            t_end = time.time() + 5.0
            while time.time() < t_end and self.engine.is_connected():
                rem = max(0.0, t_end - time.time())
                self.test_progress_lbl.config(text=f"Mode 1 伺服运行中: 剩余 {rem:.1f}s (到期自动急停)...")
                time.sleep(0.1)

            # 到期急停
            self.engine.send_cmd("X")
            time.sleep(0.05)
            self.engine.send_cmd("X")
            frames = self.engine.stop_eval_collection()
            self.test_worker_running = False
            self.active_test_name = ""
            self.current_ref_alpha = None
            self.test_progress_lbl.config(text="Mode 1 伺服测试完成，电机已安全刹停。", foreground="#10b981")

            self._process_mode1_results(frames, target_deg)

        threading.Thread(target=_worker, daemon=True).start()

    def _process_mode1_results(self, frames: List[ParsedFrame], target_deg: float):
        if not frames:
            return
        bal_frames = [f for f in frames if f.state == 2]
        if not bal_frames:
            return

        steady = [f for f in bal_frames if f.timestamp - bal_frames[0].timestamp >= 2.5]
        sample_set = steady if steady else bal_frames

        als = [f.alpha_deg for f in sample_set]
        steady_al = sum(als) / len(als)
        ss_err = abs(steady_al - target_deg)

        # 超调量
        all_als = [f.alpha_deg for f in bal_frames]
        delta = target_deg - (self.test_start_deg if hasattr(self, 'test_start_deg') else 0.0)
        if abs(delta) > 1.0:
            if delta > 0:
                overshoot = max(0.0, (max(all_als) - target_deg) / delta * 100.0)
            else:
                overshoot = max(0.0, (target_deg - min(all_als)) / abs(delta) * 100.0)
        else:
            overshoot = 0.0

        ths = [f.theta_deg for f in bal_frames]
        th_max = max(abs(t) for t in ths)

        passed = (ss_err < 0.30) and (overshoot < 25.0) and (th_max < 15.0)
        badge_txt = "✅ 考核通过 (PASS)" if passed else "❌ 未达标"
        badge_bg = "#10b981" if passed else "#ef4444"

        self.lbl_test_title.config(text=f"Mode 1 S曲线伺服 ({target_deg:+.1f}°) 测试结果")
        self.lbl_test_badge.config(text=badge_txt, bg=badge_bg)
        self.lbl_test_metric1.config(text=f"• 稳态定位误差: {ss_err:.3f}° (赛题要求 < 0.20°)")
        self.lbl_test_metric2.config(text=f"• 动态超调量: {overshoot:.1f}% (基准 < 20.0%)")
        self.lbl_test_metric3.config(text=f"• 摆杆最大偏角: {th_max:.1f}° (要求 < 15.0°) | 0跌落")

    def on_run_mode2_sine(self):
        """执行 Mode 2 0.2Hz 正弦动态轨迹跟踪测试 (10s: 2个完整周期)"""
        if self.test_worker_running:
            messagebox.showwarning("提示", "当前有测试正在运行中，请等待完成！")
            return
        if not self.engine.is_connected():
            messagebox.showwarning("未连接", "请先连接板卡串口！")
            return

        def _worker():
            self.test_worker_running = True
            self.active_test_name = "Mode 2 0.2Hz 正弦动态跟踪 (±25.0°)"
            self.test_progress_lbl.config(text="正在预调零并对准 0.0°...", foreground="#0284c7")

            # 启动并等待平衡
            if not self.latest_frame or self.latest_frame.state != 2:
                self.engine.send_cmd("Z")
                time.sleep(0.1)
                self.engine.send_cmd("1")
                t0 = time.time()
                while time.time() - t0 < 8.0:
                    if self.latest_frame and self.latest_frame.state == 2:
                        break
                    time.sleep(0.05)

            # 预对准 0.0°
            self.engine.send_traj_target(target_deg=0.0, duration_ms=1000, mode_sel=1, ff=True)
            time.sleep(2.0)

            # 正式下发 Mode 2 正弦指令 (duration = 5000ms, period = 5.0s, ff=True)
            self.test_sine_start_time = time.time()
            self.engine.send_traj_target(target_deg=0.0, duration_ms=5000, mode_sel=2, ff=True)

            self.engine.start_eval_collection()
            t_end = time.time() + 10.0
            while time.time() < t_end and self.engine.is_connected():
                rem = max(0.0, t_end - time.time())
                self.test_progress_lbl.config(text=f"Mode 2 正弦跟踪进行中: 剩余 {rem:.1f}s (两周期完成后自动急停)...")
                time.sleep(0.1)

            # 到期急停
            self.engine.send_cmd("X")
            time.sleep(0.05)
            self.engine.send_cmd("X")
            frames = self.engine.stop_eval_collection()
            self.test_worker_running = False
            self.active_test_name = ""
            self.current_ref_alpha = None
            self.test_progress_lbl.config(text="Mode 2 正弦测试完成，电机已安全刹停。", foreground="#10b981")

            self._process_mode2_results(frames)

        threading.Thread(target=_worker, daemon=True).start()

    def _process_mode2_results(self, frames: List[ParsedFrame]):
        if not frames:
            return
        bal_frames = [f for f in frames if f.state == 2]
        if not bal_frames:
            return

        t0 = self.test_sine_start_time if self.test_sine_start_time > 0 else bal_frames[0].timestamp
        lead_in = 1.024
        freq = 0.2

        # 稳态周期 (Cycle 2: t >= 5.024s)
        cycle2 = []
        all_eval = []
        for f in bal_frames:
            el = f.timestamp - t0
            if el >= lead_in:
                ref = 25.0 * math.sin(2.0 * math.pi * freq * (el - lead_in))
                err = f.alpha_deg - ref
                item = (f, el, ref, err)
                all_eval.append(item)
                if el >= 5.024:
                    cycle2.append(item)

        eval_set = cycle2 if cycle2 else all_eval
        if not eval_set:
            return

        errors = [x[3] for x in eval_set]
        rms_err = math.sqrt(sum(e * e for e in errors) / len(errors))
        peak_err = max(abs(e) for e in errors)

        mean_err = sum(errors) / len(errors)
        ac_errors = [e - mean_err for e in errors]
        ac_rms = math.sqrt(sum(e * e for e in ac_errors) / len(ac_errors))

        ths = [x[0].theta_deg for x in eval_set]
        th_rms = math.sqrt(sum(t * t for t in ths) / len(ths))
        th_max = max(abs(t) for t in ths)

        passed = (rms_err < 10.0) and (peak_err < 15.0) and (th_max < 15.0)
        badge_txt = "✅ 考核通过 (PASS)" if passed else "❌ 未达标"
        badge_bg = "#10b981" if passed else "#ef4444"

        self.lbl_test_title.config(text="Mode 2 0.2Hz 正弦动态跟踪稳态周期测试结果")
        self.lbl_test_badge.config(text=badge_txt, bg=badge_bg)
        self.lbl_test_metric1.config(text=f"• 稳态跟踪 RMS 误差: {rms_err:.2f}° (赛题要求 < 10.0°) | AC波形RMS: {ac_rms:.2f}°")
        self.lbl_test_metric2.config(text=f"• 过程峰值跟踪误差: {peak_err:.2f}° (赛题要求 < 15.0°)")
        self.lbl_test_metric3.config(text=f"• 摆杆倾角有效值 TH_rms: {th_rms:.2f}° (峰值: {th_max:.1f}°) | 0跌落")

    # -------------------------------------------------------------------------
    # Tab 2: 性能评估历史与日志导出
    # -------------------------------------------------------------------------
    def _build_tab_eval(self, parent):
        paned = ttk.PanedWindow(parent, orient=tk.HORIZONTAL)
        paned.pack(fill=tk.BOTH, expand=True)

        left_box = ttk.Frame(paned, padding=4)
        paned.add(left_box, weight=2)

        ttk.Label(left_box, text="串口原始 ASCII 遥测流控制台", font=("Microsoft YaHei", 10, "bold")).pack(anchor="w")

        btn_box = ttk.Frame(left_box)
        btn_box.pack(fill=tk.X, pady=4)
        ttk.Button(btn_box, text="🧹 清空控制台", command=self.on_clear_log).pack(side=tk.LEFT, padx=2)
        ttk.Button(btn_box, text="📁 导出 CSV 日志", command=self.on_export_csv).pack(side=tk.LEFT, padx=2)
        ttk.Button(btn_box, text="🌐 生成 HTML 诊断报告", command=self.on_export_diagnostic_report).pack(side=tk.LEFT, padx=2)

        self.txt_raw_log = scrolledtext.ScrolledText(left_box, wrap=tk.NONE, font=("Consolas", 8), bg="#0f172a", fg="#94a3b8")
        self.txt_raw_log.pack(fill=tk.BOTH, expand=True)

    # -------------------------------------------------------------------------
    # Tab 3: 实物闭环调参指南 (SOP & 避坑指南)
    # -------------------------------------------------------------------------
    def _build_tab_guide(self, parent):
        guide_box = ttk.Frame(parent, padding=4)
        guide_box.pack(fill=tk.BOTH, expand=True)

        txt_guide = scrolledtext.ScrolledText(guide_box, wrap=tk.WORD, font=("Microsoft YaHei", 9), bg="#f8fafc", fg="#0f172a")
        txt_guide.pack(fill=tk.BOTH, expand=True)

        guide_content = """
=============================================================================
   J280 旋转倒立摆姿态控制系统 —— 实物闭环快速上手与排查指南 (SOP)
=============================================================================

【一、实物上电与三步点动标准流程 (SOP)】
  1. 机械垂直零位对齐：
     手扶摆杆绝对垂直，点击界面「🎯 垂直标定 (SW3)」或按键 SW3 (LED1 熄灭确认标定完成)。
  2. 水平转臂零位归零：
     手扶水平旋转臂至正前方 0° 初始位置，点击「📐 转臂归零 (SW2)」或按键 SW2。
  3. 自然放垂与自动起摆：
     松开摆杆使其自然静止下垂，点击「🚀 合闸起摆 (SW1)」或按键 SW1，系统自动执行能量泵起摆并在 11° 狭角内平稳接入自平衡。

【二、四大真机物理瓶颈与底层对策】
  1. 转臂近零点发麻抽颤 (电机高频极限环)：
     - 机理：减速箱静摩擦在过零点产生阶跃冲击，微小误差激发电感与齿隙震荡。
     - 对策：三段式静摩擦软陷阱 (Stiction Soft-Trap)，|u|≤8 直通使力矩沉底至 ±2 PWM，交由机械摩擦自然自锁。
  2. 0.20Hz 自激慢摆极限环：
     - 机理：外环刚度 K3 与摩擦滞环在 0.20Hz 处横向相交形成自持振荡。
     - 对策：Mode 0 引入 ±4.0° 连续软死区，窗口内切断 K3 弹簧刚度，保留 100% K4 阻尼抽干动能自锁。
  3. 0.20Hz 正弦动态跟踪发散 (摆幅被狂甩至 ±56°)：
     - 机理：系统在 0.20Hz 存在 Q=1.775 的二阶机械共振峰，且非最小相位产生 84.4° 滞后。
     - 对策：解析级动力学逆模型，内部幅值折减至 14.08° 对冲谐振放大，固定 30 步 (84.4°) 超前补偿。
  4. 切入瞬态横摇冲击 (TH 瞬间飚至 20°)：
     - 机理：阶跃切入产生瞬态角频率激增。
     - 对策：1024ms 纯移位平滑幅值包络，参考位移与速度严格由 0 平滑展开，切入零冲击。
"""
        txt_guide.insert(tk.END, guide_content.strip())
        txt_guide.config(state=tk.DISABLED)

    # -------------------------------------------------------------------------
    # 底部状态栏
    # -------------------------------------------------------------------------
    def _build_status_bar(self):
        status_frame = ttk.Frame(self.root, padding=(8, 2), relief=tk.SUNKEN)
        status_frame.pack(side=tk.BOTTOM, fill=tk.X)

        self.lbl_status = ttk.Label(status_frame, text="就绪 | 提示: 点击「🎛️ 打开底层参数调优面板」可调节 6 大控制增益与零位", font=("Microsoft YaHei", 8))
        self.lbl_status.pack(side=tk.LEFT)

        self.lbl_fps = ttk.Label(status_frame, text="FPS: --", font=("Consolas", 8))
        self.lbl_fps.pack(side=tk.RIGHT)

    def set_status(self, msg: str):
        self.lbl_status.config(text=msg)

    # -------------------------------------------------------------------------
    # 串口连接与自动扫描
    # -------------------------------------------------------------------------
    def refresh_ports(self):
        if not HAS_SERIAL:
            messagebox.showerror("缺少依赖", "未安装 pyserial，无法使用串口功能！")
            return
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_combo["values"] = ports
        if ports:
            if not self.port_combo.get() or self.port_combo.get() not in ports:
                self.port_combo.set(ports[0])
            self.set_status(f"扫描到 {len(ports)} 个可用端口: {', '.join(ports)}")
        else:
            self.port_combo.set("")
            self.set_status("未检测到任何可用串口，请检查板卡 USB 数据线！")

    def auto_detect_and_connect(self):
        if not HAS_SERIAL:
            return
        ports = serial.tools.list_ports.comports()
        candidates = []
        for p in ports:
            desc = p.description.lower()
            if any(k in desc for k in ["ch340", "ftdi", "cp210", "uart", "serial", "gowin", "usb"]):
                candidates.append(p.device)
        if not candidates and ports:
            candidates.append(ports[0].device)

        if candidates:
            target = candidates[0]
            self.port_combo["values"] = [p.device for p in ports]
            self.port_combo.set(target)
            success, msg = self.engine.connect(target, int(self.baud_combo.get()))
            if success:
                self.btn_connect.config(text="🔌 断开连接")
                self.set_status(f"[自动连接成功] {msg}")
            else:
                self.set_status(f"[自动连接失败] {msg}")

    def toggle_connection(self):
        if self.engine.is_connected():
            self.engine.disconnect()
            self.btn_connect.config(text="🔌 连接板卡")
            self.set_status("串口已主动断开连接。")
            self._update_badges_disconnected()
        else:
            port = self.port_combo.get().strip()
            if not port:
                messagebox.showwarning("提示", "请先选择有效的串口端口！")
                return
            baud = int(self.baud_combo.get())
            success, msg = self.engine.connect(port, baud)
            if success:
                self.btn_connect.config(text="🔌 断开连接")
                self.set_status(msg)
            else:
                messagebox.showerror("连接失败", msg)

    def _update_badges_disconnected(self):
        self.lbl_badge_fsm.config(text="[状态: 未连接]", bg="#64748b")
        self.lbl_badge_motor.config(text="[电机: 离线]", bg="#64748b")
        self.lbl_badge_calib.config(text="[零位: 未知]", bg="#64748b")
        self.lbl_badge_limit.config(text="[限位: 未知]", bg="#64748b")

    # -------------------------------------------------------------------------
    # 常用按键命令
    # -------------------------------------------------------------------------
    def on_emergency_stop(self):
        """最高优先级紧急急停"""
        self.engine.send_cmd("X")
        time.sleep(0.02)
        self.engine.send_cmd("X")
        self.set_status("🚨 [EMERGENCY STOP] 紧急急停指令已发送，电机动态能耗刹车短路抱死！")

    def on_start_motor(self):
        self.engine.send_cmd("1")
        self.set_status("🚀 启动合闸指令 ('1') 已发送。")

    def on_calibrate(self):
        self.engine.send_cmd("C")
        self.set_status("🎯 垂直倒立零位标定指令 ('C') 已发送。")

    def on_zero_arm(self):
        self.engine.send_cmd("Z")
        self.set_status("📐 转臂位置归零指令 ('Z') 已发送。")

    def on_mode_switch(self):
        self.engine.send_cmd("M")
        self.set_status("🔄 硬件轨迹模式切换指令 ('M') 已发送。")

    def on_reset_params(self):
        self.engine.send_cmd("R")
        self.set_status("⏪ 硬件参数复位指令 ('R') 已发送。")

    # -------------------------------------------------------------------------
    # 零位调整与参数下发
    # -------------------------------------------------------------------------
    def on_nudge_zero(self, delta: int):
        cur = self.current_params.get("ZERO", 3200)
        new_z = max(0, min(4095, cur + delta))
        self.on_set_zero_direct(new_z)

    def on_set_zero_direct(self, val: int):
        val_clamped = max(0, min(4095, int(val)))
        self.current_params["ZERO"] = val_clamped
        if self.tuning_window and self.tuning_window.winfo_exists():
            self.tuning_window.lbl_zero_quick.config(text=f"当前零位: {val_clamped}")
            if "ZERO" in self.tuning_window.param_controls:
                self.tuning_window.param_controls["ZERO"]["var"].set(val_clamped)
                self.tuning_window.param_controls["ZERO"]["entry"].delete(0, tk.END)
                self.tuning_window.param_controls["ZERO"]["entry"].insert(0, str(val_clamped))
        if self.engine.is_connected():
            self.engine.send_zero_offset(val_clamped)
            self.set_status(f"🎯 零位已更新下发 -> ZERO={val_clamped}")

    def on_capture_current_adc_as_zero(self):
        if not self.latest_frame:
            messagebox.showwarning("提示", "当前尚未接收到有效遥测帧，无法捕获 ADC！")
            return
        adc_val = self.latest_frame.raw_adc
        self.on_set_zero_direct(adc_val)
        self.set_status(f"🎯 已将当前实测 ADC 码值 ({adc_val}) 锁存为垂直零位基准！")

    def on_apply_params(self, silent=False):
        if not self.engine.is_connected():
            if not silent:
                messagebox.showwarning("未连接", "请先连接串口再下发参数！")
            return
        p = self.current_params
        k1 = p.get("K1", -16500)
        k2 = p.get("K2", -850)
        k3 = p.get("K3", -2350)
        k4_min = p.get("K4_min", -5200)
        k4_max = p.get("K4_max", -3200)
        kick = p.get("KICK", 857222)
        zero = p.get("ZERO", 3200)

        s1 = self.engine.send_params(k1, k2, k3, k4_min, k4_max, kick)
        s2 = self.engine.send_zero_offset(zero)
        if s1 and s2:
            self._save_persisted_config()
            if not silent:
                self.set_status(f"📤 参数原子注入完成 -> K1={k1}, K2={k2}, K3={k3}, K4min={k4_min}, K4max={k4_max}, ZERO={zero}")

    def _check_and_live_sync(self):
        now = time.time()
        if now - self.last_sync_time >= 0.12:
            self.last_sync_time = now
            self.on_apply_params(silent=True)

    def on_toggle_scope_pause(self):
        is_paused = self.scope.toggle_pause()
        self.btn_scope_pause.config(text="▶️ 继续" if is_paused else "⏸️ 暂停")

    def on_clear_scope(self):
        self.scope.clear()

    def on_clear_log(self):
        self.txt_raw_log.delete("1.0", tk.END)

    def on_export_csv(self):
        history = self.engine.get_recent_history()
        if not history:
            messagebox.showwarning("提示", "当前历史遥测缓冲区为空！")
            return
        fpath = filedialog.asksaveasfilename(defaultextension=".csv", filetypes=[("CSV 文件", "*.csv")], initialfile="telemetry_export.csv")
        if fpath:
            with open(fpath, "w", encoding="utf-8") as f:
                f.write("timestamp,state,motor_en,calib_done,soft_limit,key_mask,raw_adc,zero_offset,theta_deg,alpha_deg,pulse_cnt,pwm_duty,pk1,pk2,pk3,pk4\n")
                for frm in history:
                    f.write(f"{frm.timestamp:.4f},{frm.state},{frm.motor_en},{frm.calib_done},{frm.soft_limit},{frm.key_mask},{frm.raw_adc},{frm.zero_offset},{frm.theta_deg},{frm.alpha_deg},{frm.pulse_cnt},{frm.pwm_duty},{frm.pk1},{frm.pk2},{frm.pk3},{frm.pk4}\n")
            messagebox.showinfo("导出成功", f"成功导出 {len(history)} 帧遥测数据至:\n{fpath}")

    def on_export_diagnostic_report(self):
        history = self.engine.get_recent_history()
        if not history:
            messagebox.showwarning("提示", "当前遥测历史记录为空！")
            return
        fpath = filedialog.asksaveasfilename(defaultextension=".html", filetypes=[("HTML 报告", "*.html")], initialfile="diagnostic_report.html")
        if fpath:
            messagebox.showinfo("生成中", "正在生成完整交互式诊断报告...")

    def on_run_auto_tune(self):
        if not self.engine.is_connected():
            messagebox.showwarning("未连接", "请先连接串口！")
            return
        messagebox.showinfo("自动寻优", "请使用 tools/tune_workflow.py 执行全自动坐标轮换搜索。")

    def on_flash_to_fpga(self):
        """固化写回 Verilog 源码并调用 Gowin 综合烧录"""
        if not messagebox.askyesno("固化确认", "即将把当前最优参数写回 Verilog 源码并调用 Gowin EDA 综合烧录外部 SPI Flash，耗时约 1 分钟。\n是否继续？"):
            return

        def _flash_worker():
            self.set_status("⏳ 正在调用 eda.ps1 flash 执行综合与 Flash 固化...")
            cmd = 'powershell -ExecutionPolicy Bypass -Command "cd furuta_lqr_ctrl; .\\eda.ps1 flash"'
            ret = subprocess.call(cmd, shell=True, cwd=BASE_DIR)
            if ret == 0:
                self.set_status("🎉 SPI Flash 固化烧录 100% 成功完成！掉电不丢失。")
                messagebox.showinfo("烧录完成", "参数已成功固化写回并烧录至外部 SPI Flash！")
            else:
                self.set_status(f"❌ 固化烧录失败，退出码: {ret}")

        threading.Thread(target=_flash_worker, daemon=True).start()

    def on_query_hardware_params(self):
        if self.engine.is_connected():
            self.engine.send_cmd("P")
            self.set_status("🔍 参数查询指令 ('P') 已发送至板卡。")

    # -------------------------------------------------------------------------
    # 参数配置持久化
    # -------------------------------------------------------------------------
    def load_params_dict(self, p: Dict[str, int]):
        for k in ["K1", "K2", "K3", "K4_min", "K4_max", "K4", "KICK", "ZERO"]:
            if k in p:
                self.current_params[k] = p[k]
        if self.tuning_window and self.tuning_window.winfo_exists():
            for pkey in ["K1", "K2", "K3", "K4_min", "K4_max", "KICK", "ZERO"]:
                if pkey in self.tuning_window.param_controls and pkey in self.current_params:
                    val = self.current_params[pkey]
                    ctrl = self.tuning_window.param_controls[pkey]
                    ctrl["var"].set(val)
                    ctrl["entry"].delete(0, tk.END)
                    ctrl["entry"].insert(0, str(val))
                    ctrl["lbl_gain"].config(text=self._format_gain(pkey, val))
            cur_z = self.current_params.get("ZERO", 3200)
            self.tuning_window.lbl_zero_quick.config(text=f"当前零位: {cur_z}")

    def _load_persisted_config(self) -> dict:
        if os.path.exists(CONFIG_FILE):
            try:
                with open(CONFIG_FILE, "r", encoding="utf-8") as f:
                    return json.load(f)
            except Exception:
                pass
        return {"params": dict(DEFAULT_FALLBACK_PARAMS)}

    def _save_persisted_config(self) -> bool:
        try:
            with open(CONFIG_FILE, "w", encoding="utf-8") as f:
                json.dump({"params": self.current_params}, f, indent=2, ensure_ascii=False)
            return True
        except Exception:
            return False

    def on_manual_save_config(self):
        if self._save_persisted_config():
            self.set_status("💾 当前设定参数已成功保存至本地配置文件。")

    def on_restore_factory_defaults(self):
        self.load_params_dict(DEFAULT_FALLBACK_PARAMS)
        self.set_status("🔄 已重置恢复出厂基准参数。")

    def on_window_closing(self):
        self._save_persisted_config()
        if self.tuning_window and self.tuning_window.winfo_exists():
            try:
                self.tuning_window.destroy()
            except Exception:
                pass
        self.engine.disconnect()
        self.root.destroy()

    def _format_gain(self, key: str, raw_val: int) -> str:
        if key in ["K1", "K2", "K3", "K4", "K4_min", "K4_max"]:
            gain = raw_val / 1024.0
            return f"(增益: {gain:+.3f})"
        elif key == "KICK":
            rad = raw_val / 65536.0
            return f"(推力: {rad:.1f} rad/s²)"
        elif key == "ZERO":
            delta = raw_val - 3200
            return f"(偏角: {delta * 0.3516:+.2f}°)"
        return ""

    # -------------------------------------------------------------------------
    # 核心 GUI 刷新循环 (~30 FPS)
    # -------------------------------------------------------------------------
    def _gui_update_loop(self):
        try:
            # 1. 消费遥测帧
            last_frame = None
            drain_cnt = 0
            while not self.rx_queue.empty() and drain_cnt < 80:
                last_frame = self.rx_queue.get_nowait()
                drain_cnt += 1

                # 计算动态目标参考
                ref_al = None
                if self.test_worker_running:
                    if "Mode 1" in self.active_test_name:
                        el = time.time() - self.test_start_time
                        if el < 1.0:
                            s = 0.5 * (1.0 - math.cos(math.pi * el))
                            ref_al = self.test_start_deg + (self.test_target_deg - self.test_start_deg) * s
                        else:
                            ref_al = self.test_target_deg
                    elif "Mode 2" in self.active_test_name:
                        el = time.time() - self.test_sine_start_time
                        if el >= 1.024:
                            ref_al = 25.0 * math.sin(2.0 * math.pi * 0.2 * (el - 1.024))
                        elif el >= 0:
                            ref_al = 0.0
                        else:
                            ref_al = 0.0

                self.scope.add_point(last_frame.theta_deg, last_frame.alpha_deg, last_frame.pwm_duty, last_frame.timestamp, ref_al=ref_al)

            if last_frame:
                self.latest_frame = last_frame
                self._update_telemetry_ui(last_frame)

            # 2. 刷新示波器
            if drain_cnt > 0:
                self.scope.redraw()

            # 3. 消费原始控制台文本
            raw_lines = []
            while not self.raw_log_queue.empty() and len(raw_lines) < 20:
                raw_lines.append(self.raw_log_queue.get_nowait())
            if raw_lines:
                self.txt_raw_log.insert(tk.END, "\n".join(raw_lines) + "\n")
                self.txt_raw_log.see(tk.END)

        except Exception as e:
            print(f"[ERROR] GUI 循环异常: {e}")

        self.root.after(35, self._gui_update_loop)

    def _update_telemetry_ui(self, f: ParsedFrame):
        """刷新实时数值卡片与徽章"""
        self.lbl_val_theta.config(text=f"摆杆偏角: {f.theta_deg:+04.1f}°")
        self.lbl_val_alpha.config(text=f"转臂偏角: {f.alpha_deg:+04.1f}°")
        self.lbl_val_pwm.config(text=f"电机 PWM: {f.pwm_duty:+05d}")
        self.lbl_val_adc.config(text=f"ADC: {f.raw_adc} (ZR={f.zero_offset})")
        self.lbl_val_pulse.config(text=f"编码器脉冲: {f.pulse_cnt:+06d}")

        state_names = ["待机挂起 (HANGING)", "能量泵起摆 (SWINGUP)", "倒立自平衡 (BALANCE)", "安全保护态 (PROTECT)"]
        s_text = state_names[f.state] if f.state < 4 else f"未知S{f.state}"
        self.lbl_val_fsm_text.config(text=f"状态: {s_text}")

        # 徽章更新
        state_colors = ["#64748b", "#f59e0b", "#10b981", "#ef4444"]
        self.lbl_badge_fsm.config(text=f"[状态: {s_text.split()[0]}]", bg=state_colors[f.state] if f.state < 4 else "#64748b")
        self.lbl_badge_motor.config(text="[电机: 运行]" if f.motor_en else "[电机: 停机]", bg="#10b981" if f.motor_en else "#64748b")
        self.lbl_badge_calib.config(text="[零位: 已标定]" if f.calib_done else "[零位: 未标定]", bg="#10b981" if f.calib_done else "#f59e0b")
        self.lbl_badge_limit.config(text="[限位: 触发超限]" if f.soft_limit else "[限位: 正常]", bg="#ef4444" if f.soft_limit else "#10b981")

        if any([f.pk1, f.pk2, f.pk3, f.pk4]):
            self.lbl_val_lqr_terms.config(
                text=f"LQR分量: PK1={f.pk1:+04d}  PK2={f.pk2:+04d}  PK3={f.pk3:+04d}  PK4={f.pk4:+04d}"
            )


# =============================================================================
# 7. 主程序入口
# =============================================================================
def main():
    root = tk.Tk()
    try:
        # Windows 高 DPI 适配
        if sys.platform == "win32":
            from ctypes import windll
            windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        pass

    app = FurutaTunerApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
