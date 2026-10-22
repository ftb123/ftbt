#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
=============================================================================
J280 姿态控制系统 —— 实时闭环图形化调参工作台 (Furuta Pendulum HIL GUI Tuner)
全国大学生嵌入式芯片与系统设计竞赛 · FPGA 创新设计赛道 · 选题一
目标器件: 高云 GW2A-LV55PG484C8/I7 (GW2A-55C)

功能特点:
  1. 零冗余依赖：基于 Python 标准库 Tkinter/ttk 编写，启动极速、原生流畅。
  2. 智能端口扫描：自动识别 FTDI/CH340/CP210x/Gowin 调试串口并一键 115200 8-N-1 互联。
  3. 多通道实时动态示波器：自主 Canvas 引擎绘制摆杆偏角 θ、转臂角 α、PWM 占空比波形。
  4. 毫秒级在线参数原子注入：滑块微调 + 数值框 + 步进按钮，支持即时生效与预设载入。
  5. 内置详尽调参指南：集成实物上电 SOP、四大真机痛点根因与对策，支持一键填入对策参数！
  6. 闭环评测与自动化寻优：集成多维度姿态量化打分 (RMS 抖动、稳态静差、保持率、Score)。
  7. 一键固化与烧录：实测满意参数一键自动写回 Verilog 源码并调用 Gowin EDA 综合烧录。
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
    "K1": -12000,
    "K2": -500,
    "K3": -2400,
    "K4_min": -600,
    "K4_max": -3200,
    "K4": -2000,
    "KICK": 857222,
    "ZERO": 3200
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
except Exception as ex:
    analyze_telemetry = None
    TelemetryPoint = None
    generate_html_report = None
    generate_markdown_report = None
    export_telemetry_csv = None

# =============================================================================
# 1. 核心常量与协议定义
# =============================================================================
CMD_SYNC_BYTE1 = 0xAA
CMD_SYNC_BYTE2 = 0x55
CMD_SET_PARAMS = 0x01
CMD_SET_ZERO   = 0x02

# 预设参数方案字典
PARAM_PRESETS = {
    "🏆 实测最优版本 (K1=-12000, K2=-500, K3=-2400, K4=-600~-3200, ZERO=3200)": {
        "K1": -12000,   # -11.719 (Q10) 柔和坚挺倒立刚度，杜绝电机高频剧烈发麻
        "K2": -500,     # -0.488  (Q10) 轻柔摆杆阻尼，彻底消除速度量化高频振荡
        "K3": -2400,    # -2.344  (Q10) 实测最佳转臂位置回拉刚度
        "K4_min": -600, # -0.586  (Q10) 低速微动弱阻尼，静止时电机绝对平滑无抽颤
        "K4_max": -3200,# -3.125  (Q10) 高速大晃动强阻尼，迅速拉回飞车
        "K4": -2000,
        "KICK": 857222, # 13.08 rad/s² (Q16) 柔和顺畅起摆推力
        "ZERO": 3200,   # 垂直绝对真物理重心平衡基准
        "DESC": "目前实测最优版本：自平衡平稳安静，彻底消除过零抽颤与死区断崖。"
    },
    "极致平稳消颤方案 (最新突破推荐)": {
        "K1": -16000,   # -15.625 (Q10) 高刚度把晃角压制在±2°内，消灭端点抓杆冲击
        "K2": -1500,    # -1.465  (Q10) 临界阻尼比(ζ≈0.70)，彻底平抑2.88Hz微摆晃动
        "K3": -2400,    # -2.344  (Q10) 柔和外环弹簧，平顺收敛消除过冲
        "K4_min": -800, # -0.781  (Q10) 低速微动弱阻尼，彻底根除量化离散发麻抽颤
        "K4_max": -3200,# -3.125  (Q10) 高速大晃动强阻尼，迅速拉回转臂飞车过冲
        "K4": -2000,
        "KICK": 857222, # 13.1 rad/s² (Q16) 柔和顺畅起摆推力
        "ZERO": 3194,   # 垂直绝对真物理重心平衡基准(实测均值偏角仅-0.29°)
        "DESC": "实机实测15s满程100%稳定自平衡，转臂晃幅仅±2°，彻底消除荡秋千与单脉冲发麻抽颤。"
    },
    "静音平稳抗滑落方案": {
        "K1": -24000,   # -23.438 (Q10) 坚实直立刚度，杜绝滑落
        "K2": -1200,    # -1.172  (Q10) 适中阻尼消除晃荡，远低于1kHz啸叫门限
        "K3": -4000,    # -3.906  (Q10) 稳健转臂定点约束
        "K4_min": -800, # -0.781  (Q10)
        "K4_max": -3200,# -3.125  (Q10) 充沛刹车阻尼给摆杆提供支撑基座
        "K4": -3200,
        "KICK": 1179648,# 18.0 rad/s² (Q16) 标称起摆冲顶推力
        "ZERO": 3196,   # 垂直绝对零位平衡基准
        "DESC": "彻底消除电机刺耳啸叫与左右抽动，同时提供坚挺刚度消除软倒滑落。"
    },
    "出厂官方基准": {
        "K1": -35843,   # -35.003 (Q10) 摆杆直立刚度
        "K2": -3279,    # -3.202  (Q10) 摆杆速度阻尼
        "K3": -9996,    # -9.7622 (Q10) 转臂位置刚度
        "K4_min": -1500,# -1.465  (Q10)
        "K4_max": -5932,# -5.7926 (Q10) 转臂速度阻尼
        "K4": -5932,
        "KICK": 1179648,# 18.0 rad/s² (Q16) 起摆踢摆推力
        "ZERO": 3196,
        "DESC": "赛题标准对标参数，高刚度快速接杆。"
    },
    "实物长稳防自转方案": {
        "K1": -30720,   # -30.000 (Q10)
        "K2": -2048,    # -2.000  (Q10)
        "K3": -3584,    # -3.500  (Q10)
        "K4_min": -800, # -0.781  (Q10)
        "K4_max": -3072,# -3.000  (Q10)
        "K4": -3072,
        "KICK": 1179648,# 18.0 rad/s² (Q16)
        "ZERO": 3196,
        "DESC": "针对非对称重心物理偏心优化，大幅消除转臂持续单向自转漂移。"
    },
    "高刚度抗强扰方案": {
        "K1": -42000,   # -41.015 (Q10)
        "K2": -3800,    # -3.711  (Q10)
        "K3": -12000,   # -11.719 (Q10)
        "K4_min": -1200,# -1.172  (Q10)
        "K4_max": -7000,# -6.836  (Q10)
        "K4": -7000,
        "KICK": 1441792,# 22.0 rad/s² (Q16)
        "ZERO": 3196,
        "DESC": "适合现场演示外力推摆抗扰，姿态刚硬回正极其迅猛。"
    },
    "大推力强力起摆冲顶": {
        "K1": -35843,
        "K2": -3279,
        "K3": -9996,
        "K4_min": -1500,
        "K4_max": -5932,
        "K4": -5932,
        "KICK": 1572864,# 24.0 rad/s² (Q16)
        "ZERO": 3196,
        "DESC": "适合轴承摩擦偏大或冲顶欠冲两三度的机械套件，果断冲过死区。"
    }
}

# 遥测帧与参数查询正则解析式 (兼容 86 字节旧帧与 128 字节新帧)
TELEMETRY_REGEX = re.compile(
    r"S=(?P<S>\d+)\s+EN=(?P<EN>\d+)\s+CA=(?P<CA>\d+)\s+LM=(?P<LM>\d+)\s+K=(?P<K>[01]{4})\s*\|\s*"
    r"ADC=(?P<ADC>\d+)\s+ZR=(?P<ZR>\d+)\s*\|\s*"
    r"TH=(?P<TH>[+-]?\d+)\s+AL=(?P<AL>[+-]?\d+)\s*\|\s*"
    r"PLS=(?P<PLS>[+-]?\d+)\s+PWM=(?P<PWM>[+-]?\d+)"
    r"(?:\s*\|\s*PK1=(?P<PK1>[+-]?\d+)\s+PK2=(?P<PK2>[+-]?\d+)\s+PK3=(?P<PK3>[+-]?\d+)\s+PK4=(?P<PK4>[+-]?\d+))?"
)

PARAMS_REGEX = re.compile(
    r"\[PARAMS\]\s+K1=(?P<K1>[+-]?\d+)\s+K2=(?P<K2>[+-]?\d+)\s+K3=(?P<K3>[+-]?\d+)\s+"
    r"K4_MIN=(?P<K4_MIN>[+-]?\d+)\s+K4_MAX=(?P<K4_MAX>[+-]?\d+)\s+"
    r"KICK=(?P<KICK>[+-]?\d+)\s+ZERO=(?P<ZERO>[+-]?\d+)"
)


class ParsedFrame:
    """遥测数据解析模型"""
    __slots__ = ('state', 'motor_en', 'calib_done', 'soft_limit', 'key_mask',
                 'raw_adc', 'zero_offset', 'theta_deg', 'alpha_deg', 'pulse_cnt',
                 'pwm_duty', 'timestamp', 'alpha_unwrapped', 'pk1', 'pk2', 'pk3', 'pk4')

    def __init__(self, s: int, en: int, ca: int, lm: int, k: str,
                 adc: int, zr: int, th: int, al: int, pls: int, pwm: int, ts: float,
                 pk1: Optional[int] = None, pk2: Optional[int] = None,
                 pk3: Optional[int] = None, pk4: Optional[int] = None):
        self.state = s          # 0: HANGING, 1: SWINGUP, 2: BALANCE, 3: PROTECT
        self.motor_en = en      # 1: 运行, 0: 停机
        self.calib_done = ca    # 1: 已标定, 0: 未标定
        self.soft_limit = lm    # 1: 软限位错误
        self.key_mask = k       # 4 位物理按键电平状态
        self.raw_adc = adc      # 原始 12 位 ADC 采样 (0~4095)
        self.zero_offset = zr   # 垂直倒立零位 (默认 3196)
        self.theta_deg = th     # 摆杆偏角 (度, 倒立顶点为 0)
        self.alpha_deg = al     # 转臂偏角 (度)
        self.pulse_cnt = pls    # 编码器 4 倍频累计脉冲
        self.pwm_duty = pwm     # 电机 PWM 占空比 (-1000 ~ +1000)
        self.timestamp = ts
        self.alpha_unwrapped = float(al)
        self.pk1 = pk1
        self.pk2 = pk2
        self.pk3 = pk3
        self.pk4 = pk4

    @property
    def is_balanced(self) -> bool:
        return self.state == 2

    def to_dict(self) -> Dict[str, Any]:
        d = {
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
            "alpha_unwrapped": self.alpha_unwrapped
        }
        if self.pk1 is not None:
            d["pk1"] = self.pk1
            d["pk2"] = self.pk2
            d["pk3"] = self.pk3
            d["pk4"] = self.pk4
        return d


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
                if kick_acc is None:
                    actual_kick = k4_max if k4_max is not None else 857222
                    actual_k4_min = k4_min
                    actual_k4_max = k4_min
                else:
                    actual_k4_min = k4_min
                    actual_k4_max = k4_max
                    actual_kick = kick_acc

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
        """后台轮询接收并解析遥测数据帧"""
        while self.running:
            try:
                if not self.ser or not self.ser.is_open:
                    break
                line = self.ser.readline().decode("ascii", errors="ignore").strip()
                if not line:
                    continue
                now = time.time()
                # 放入原始日志队列 (限制最大长度)
                if self.raw_log_queue.qsize() < 500:
                    self.raw_log_queue.put((now, line))

                # 检查是否为参数查询回显 [PARAMS]
                mp = PARAMS_REGEX.search(line)
                if mp:
                    p_info = {
                        "K1": int(mp.group("K1")),
                        "K2": int(mp.group("K2")),
                        "K3": int(mp.group("K3")),
                        "K4_min": int(mp.group("K4_MIN")),
                        "K4_max": int(mp.group("K4_MAX")),
                        "KICK": int(mp.group("KICK")),
                        "ZERO": int(mp.group("ZERO")),
                    }
                    self.rx_queue.put(("PARAMS_QUERY_ECHO", p_info))
                    continue

                m = TELEMETRY_REGEX.search(line)
                if m:
                    pk1_val = int(m.group("PK1")) if m.group("PK1") else None
                    pk2_val = int(m.group("PK2")) if m.group("PK2") else None
                    pk3_val = int(m.group("PK3")) if m.group("PK3") else None
                    pk4_val = int(m.group("PK4")) if m.group("PK4") else None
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
                        ts=now,
                        pk1=pk1_val,
                        pk2=pk2_val,
                        pk3=pk3_val,
                        pk4=pk4_val
                    )
                    with self.lock:
                        self.history_buffer.append(frame)
                        if self.is_collecting_eval:
                            self.eval_buffer.append(frame)

                    # 放入 GUI 帧队列 (若队列过长则丢弃旧帧防止延迟)
                    if self.rx_queue.qsize() > 50:
                        try:
                            self.rx_queue.get_nowait()
                        except queue.Empty:
                            pass
                    self.rx_queue.put(frame)
            except Exception as e:
                if self.running:
                    time.sleep(0.02)


# =============================================================================
# 3. 高性能自主多通道实时示波器 Canvas 控件
# =============================================================================
class RealtimeOscilloscope(tk.Frame):
    """基于纯 Tkinter Canvas 实现的高帧率多通道动态波形示波器"""

    def __init__(self, parent, width=540, height=260, **kwargs):
        super().__init__(parent, **kwargs)
        self.width = width
        self.height = height

        self.canvas = tk.Canvas(self, width=width, height=height, bg="#0f172a", highlightthickness=0)
        self.canvas.pack(fill=tk.BOTH, expand=True)

        self.bind("<Configure>", self._on_resize)

        # 示波器历史缓存 (最多保留 400 个点，约 20 秒数据)
        self.max_points = 300
        self.history_theta = deque(maxlen=self.max_points)
        self.history_alpha = deque(maxlen=self.max_points)
        self.history_pwm = deque(maxlen=self.max_points)
        self.history_time = deque(maxlen=self.max_points)

        self.paused = False

    def _on_resize(self, event):
        self.width = max(260, event.width)
        self.height = max(180, event.height)
        self.canvas.config(width=self.width, height=self.height)
        self.redraw()

    def add_point(self, th: float, al: float, pwm: float, ts: float):
        if not self.paused:
            self.history_theta.append(th)
            self.history_alpha.append(al)
            self.history_pwm.append(pwm)
            self.history_time.append(ts)

    def clear(self):
        self.history_theta.clear()
        self.history_alpha.clear()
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
        # Lane 0: 摆杆偏角 θ (度) [-35° ~ +35°] (重点聚焦倒立平衡区)
        # Lane 1: 转臂偏角 α (度) [-90° ~ +90°]
        # Lane 2: 电机 PWM 占空比 [-1000 ~ +1000]
        pad_left = 60
        pad_right = 20
        plot_w = max(10, w - pad_left - pad_right)
        lane_h = (h - 20) / 3.0

        lanes_info = [
            {"name": "摆杆偏角 θ", "unit": "°", "min": -35.0, "max": 35.0, "color": "#38bdf8", "data": self.history_theta, "target": 0.0, "band": 5.0, "capt": 11.0},
            {"name": "转臂偏角 α", "unit": "°", "min": -90.0, "max": 90.0, "color": "#fbbf24", "data": self.history_alpha, "target": 0.0, "band": 5.0, "capt": None},
            {"name": "电机 PWM", "unit": "", "min": -1000.0, "max": 1000.0, "color": "#c084fc", "data": self.history_pwm, "target": 0.0, "band": None, "capt": None}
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

            # 若有容差带 (例如 θ ±5° 赛题合格线)
            if info["band"] is not None:
                band_px = (info["band"] / (info["max"] - info["min"])) * (y_bottom - y_top)
                self.canvas.create_line(pad_left, y_mid - band_px, pad_left + plot_w, y_mid - band_px, fill="#10b981", dash=(2, 4))
                self.canvas.create_line(pad_left, y_mid + band_px, pad_left + plot_w, y_mid + band_px, fill="#10b981", dash=(2, 4))
                self.canvas.create_text(pad_left + plot_w - 5, y_mid - band_px - 4, text="合格区 ±5°", fill="#10b981", font=("Microsoft YaHei", 7), anchor="e")

            # 若有捕获阈值线 (例如 θ ±11° 捕获窗口)
            if info["capt"] is not None:
                capt_px = (info["capt"] / (info["max"] - info["min"])) * (y_bottom - y_top)
                self.canvas.create_line(pad_left, y_mid - capt_px, pad_left + plot_w, y_mid - capt_px, fill="#f97316", dash=(4, 4))
                self.canvas.create_line(pad_left, y_mid + capt_px, pad_left + plot_w, y_mid + capt_px, fill="#f97316", dash=(4, 4))
                self.canvas.create_text(pad_left + 10, y_mid - capt_px - 4, text="捕获窗 ±11°", fill="#f97316", font=("Microsoft YaHei", 7), anchor="w")

            # 车道标题与当前最新值徽章
            cur_val_str = "--"
            if n_pts > 0:
                cur_val = info["data"][-1]
                cur_val_str = f"{cur_val:+.1f}{info['unit']}" if info['unit'] else f"{cur_val:+d}"

            self.canvas.create_text(pad_left + 8, y_top + 10, text=f"{info['name']}: {cur_val_str}",
                                    fill=info["color"], font=("Microsoft YaHei", 9, "bold"), anchor="w")

            # 绘制折线
            if n_pts >= 2:
                points = []
                data_list = list(info["data"])
                step_x = plot_w / float(self.max_points - 1)
                x_start = pad_left + plot_w - (n_pts - 1) * step_x

                y_span = info["max"] - info["min"]
                for k in range(n_pts):
                    val = data_list[k]
                    # 限幅在绘制范围内
                    val_clamped = max(info["min"], min(info["max"], val))
                    normalized = (val_clamped - info["min"]) / y_span
                    px = x_start + k * step_x
                    py = y_bottom - normalized * (y_bottom - y_top)
                    points.extend([px, py])

                self.canvas.create_line(*points, fill=info["color"], width=1.5, smooth=False)

        # 状态水印 (若暂停)
        if self.paused:
            self.canvas.create_rectangle(w / 2 - 80, h / 2 - 20, w / 2 + 80, h / 2 + 20, fill="#000000", outline="#f59e0b", width=2)
            self.canvas.create_text(w / 2, h / 2, text="⏸️ 示波器已暂停", fill="#f59e0b", font=("Microsoft YaHei", 11, "bold"))


# =============================================================================
# 3.1 跨平台垂直自适应滚动容器 (ScrollableFrame)
# =============================================================================
class ScrollableFrame(ttk.Frame):
    """带平滑自适应宽度和鼠标滚轮支持的垂直滚动面板"""

    def __init__(self, container, *args, **kwargs):
        super().__init__(container, *args, **kwargs)
        self.canvas = tk.Canvas(self, borderwidth=0, highlightthickness=0)
        self.scrollbar = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview)
        self.scroll_window = ttk.Frame(self.canvas)

        self.scroll_window.bind(
            "<Configure>",
            lambda e: self.canvas.configure(scrollregion=self.canvas.bbox("all"))
        )

        self.canvas_win = self.canvas.create_window((0, 0), window=self.scroll_window, anchor="nw")
        self.canvas.configure(yscrollcommand=self.scrollbar.set)
        self.canvas.bind('<Configure>', self._on_canvas_configure)

        self.canvas.pack(side="left", fill="both", expand=True)
        self.scrollbar.pack(side="right", fill="y")

        # 鼠标进入容器区域时全局绑定滚轮事件，移出时解绑
        self.bind("<Enter>", self._bind_mousewheel)
        self.bind("<Leave>", self._unbind_mousewheel)
        self.scroll_window.bind("<Enter>", self._bind_mousewheel)
        self.scroll_window.bind("<Leave>", self._unbind_mousewheel)

    def _on_canvas_configure(self, event):
        self.canvas.itemconfig(self.canvas_win, width=event.width)

    def _bind_mousewheel(self, event=None):
        self.canvas.bind_all("<MouseWheel>", self._on_mousewheel)
        self.canvas.bind_all("<Button-4>", self._on_mousewheel_linux)
        self.canvas.bind_all("<Button-5>", self._on_mousewheel_linux)

    def _unbind_mousewheel(self, event=None):
        self.canvas.unbind_all("<MouseWheel>")
        self.canvas.unbind_all("<Button-4>")
        self.canvas.unbind_all("<Button-5>")

    def _on_mousewheel(self, event):
        self.canvas.yview_scroll(int(-1 * (event.delta / 120)), "units")

    def _on_mousewheel_linux(self, event):
        if event.num == 4:
            self.canvas.yview_scroll(-1, "units")
        elif event.num == 5:
            self.canvas.yview_scroll(1, "units")


# =============================================================================
# 4. 主上位机图形窗口 GUI 类
# =============================================================================
class FurutaTunerApp:
    """J280 实时闭环调参上位机主界面"""

    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("J280 姿态控制系统 —— 实时闭环图形化调参工作台 (GW2A-55C)")
        self.root.geometry("1060x650")
        self.root.minsize(820, 480)

        # 设置现代化视觉风格
        self._init_styles()

        # 数据传输管道
        self.rx_queue = queue.Queue(maxsize=2000)
        self.raw_log_queue = queue.Queue(maxsize=1000)
        self.engine = SerialEngine(self.rx_queue, self.raw_log_queue)

        # 持久化配置文件载入 (优先恢复退出时保存的参数配置)
        self.persisted_config = self._load_persisted_config()
        self.current_params = dict(self.persisted_config.get("params", DEFAULT_FALLBACK_PARAMS))
        self.live_sync_var = tk.BooleanVar(value=False)
        self.last_sync_time = 0.0

        # 最新帧与统计
        self.latest_frame: Optional[ParsedFrame] = None
        self.eval_frames: List[ParsedFrame] = []
        self.latest_eval_result: Optional[Dict[str, Any]] = None
        self.latest_eval_points: List[Any] = []
        self.evaluating = False
        self.log_visible = True

        # 构建界面布局
        self._build_top_bar()
        self._build_command_ribbon()
        self._build_main_notebook()
        self._build_status_bar()

        # 绑定窗口关闭事件 (确保退出时自动持久化保存当前设定值)
        self.root.protocol("WM_DELETE_WINDOW", self.on_window_closing)

        # 绑定常用快捷键
        self.root.bind("<space>", lambda e: self.on_emergency_stop())
        self.root.bind("<Escape>", lambda e: self.on_emergency_stop())
        self.root.bind("<Control-s>", lambda e: self.on_manual_save_config())
        self.root.bind("<Control-S>", lambda e: self.on_manual_save_config())
        self.root.bind("<bracketleft>", lambda e: self.on_nudge_zero(-1))
        self.root.bind("<bracketright>", lambda e: self.on_nudge_zero(1))
        self.root.bind("<braceleft>", lambda e: self.on_nudge_zero(-5))
        self.root.bind("<braceright>", lambda e: self.on_nudge_zero(5))

        # 启动定时刷新循环 (约 30 FPS)
        self.root.after(35, self._gui_update_loop)

        # 自动尝试扫描并连接可用端口
        self.root.after(200, self.auto_detect_and_connect)

    def _init_styles(self):
        style = ttk.Style()
        try:
            style.theme_use("clam")
        except Exception:
            pass

        # 调整选项卡字体与垫距
        style.configure("TNotebook.Tab", font=("Microsoft YaHei", 10, "bold"), padding=[15, 6])
        style.configure("Header.TLabel", font=("Microsoft YaHei", 12, "bold"))
        style.configure("SubHeader.TLabel", font=("Microsoft YaHei", 10, "bold"))
        style.configure("Badge.TLabel", font=("Consolas", 10, "bold"), padding=[6, 2])

    # -------------------------------------------------------------------------
    # 顶部连接与状态工具栏
    # -------------------------------------------------------------------------
    def _build_top_bar(self):
        top_frame = ttk.Frame(self.root, padding=8)
        top_frame.pack(side=tk.TOP, fill=tk.X)

        # 串口选择与连接
        ttk.Label(top_frame, text="串口端口:", font=("Microsoft YaHei", 9, "bold")).pack(side=tk.LEFT, padx=(0, 4))
        self.port_combo = ttk.Combobox(top_frame, width=14, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=(0, 4))

        self.btn_refresh_ports = ttk.Button(top_frame, text="🔍 刷新", width=6, command=self.refresh_ports)
        self.btn_refresh_ports.pack(side=tk.LEFT, padx=(0, 8))

        ttk.Label(top_frame, text="波特率:").pack(side=tk.LEFT, padx=(0, 4))
        self.baud_combo = ttk.Combobox(top_frame, width=8, values=["115200", "9600", "57600", "230400", "460800"], state="readonly")
        self.baud_combo.set("115200")
        self.baud_combo.pack(side=tk.LEFT, padx=(0, 8))

        self.btn_connect = ttk.Button(top_frame, text="🔌 连接板卡", command=self.toggle_connection, width=10)
        self.btn_connect.pack(side=tk.LEFT, padx=(0, 16))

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
                                   activeforeground="white", font=("Microsoft YaHei", 11, "bold"), padx=16, pady=4,
                                   relief=tk.RAISED, cursor="hand2", command=self.on_emergency_stop)
        self.btn_estop.pack(side=tk.LEFT, padx=(0, 12))

        # 🚀 合闸起摆
        self.btn_start = tk.Button(ribbon_frame, text="🚀 合闸起摆 (SW1)", bg="#10b981", fg="white", activebackground="#059669",
                                   font=("Microsoft YaHei", 10, "bold"), padx=12, pady=4, cursor="hand2", command=self.on_start_motor)
        self.btn_start.pack(side=tk.LEFT, padx=4)

        # 🎯 垂直标定
        self.btn_calib = tk.Button(ribbon_frame, text="🎯 垂直标定 (SW3)", bg="#3b82f6", fg="white", activebackground="#2563eb",
                                   font=("Microsoft YaHei", 10, "bold"), padx=10, pady=4, cursor="hand2", command=self.on_calibrate)
        self.btn_calib.pack(side=tk.LEFT, padx=4)

        # 📐 转臂归零
        self.btn_zero = tk.Button(ribbon_frame, text="📐 转臂归零 (SW2)", bg="#0284c7", fg="white", activebackground="#0369a1",
                                  font=("Microsoft YaHei", 10, "bold"), padx=10, pady=4, cursor="hand2", command=self.on_zero_arm)
        self.btn_zero.pack(side=tk.LEFT, padx=4)

        # 🔄 模式切换
        self.btn_mode = tk.Button(ribbon_frame, text="🔄 轨迹模式 (SW4)", bg="#6366f1", fg="white", activebackground="#4f46e5",
                                  font=("Microsoft YaHei", 10, "bold"), padx=10, pady=4, cursor="hand2", command=self.on_mode_switch)
        self.btn_mode.pack(side=tk.LEFT, padx=4)

        # ⏪ 出厂重置
        self.btn_reset = tk.Button(ribbon_frame, text="⏪ 恢复默认 (RESET)", bg="#475569", fg="white", activebackground="#334155",
                                   font=("Microsoft YaHei", 9), padx=8, pady=4, cursor="hand2", command=self.on_reset_params)
        self.btn_reset.pack(side=tk.LEFT, padx=(8, 4))

        # 提示标签
        tk.Label(ribbon_frame, text="提示: 空格键随时可执行紧急急停", bg="#1e293b", fg="#94a3b8", font=("Microsoft YaHei", 8)).pack(side=tk.RIGHT, padx=6)

    # -------------------------------------------------------------------------
    # 主工作区选项卡 (Notebook)
    # -------------------------------------------------------------------------
    def _build_main_notebook(self):
        self.notebook = ttk.Notebook(self.root)
        self.notebook.pack(side=tk.TOP, fill=tk.BOTH, expand=True, padx=8, pady=6)

        # Tab 1: 🎛️ 实时监控与闭环调参
        self.tab_tuner = ttk.Frame(self.notebook, padding=6)
        self.notebook.add(self.tab_tuner, text="  🎛️ 实时监控与闭环调参  ")
        self._build_tab_tuner(self.tab_tuner)

        # Tab 2: 📖 实物闭环调参全景指南 (程序内置版，带一键对策联动)
        self.tab_guide = ttk.Frame(self.notebook, padding=8)
        self.notebook.add(self.tab_guide, text="  📖 实物闭环调参全景指南  ")
        self._build_tab_guide(self.tab_guide)

        # Tab 3: 📊 性能评估与遥测日志
        self.tab_eval = ttk.Frame(self.notebook, padding=8)
        self.notebook.add(self.tab_eval, text="  📊 性能评估与遥测日志  ")
        self._build_tab_eval(self.tab_eval)

    # -------------------------------------------------------------------------
    # Tab 1: 实时示波器 + 在线调参面板
    # -------------------------------------------------------------------------
    def _build_tab_tuner(self, parent):
        # 左右水平分栏
        paned = ttk.PanedWindow(parent, orient=tk.HORIZONTAL)
        paned.pack(fill=tk.BOTH, expand=True)

        # 左侧面板: 示波器与仪表卡片
        left_frame = ttk.Frame(paned, padding=4)
        paned.add(left_frame, weight=3)

        # 示波器工具栏
        scope_tools = ttk.Frame(left_frame)
        scope_tools.pack(side=tk.TOP, fill=tk.X, pady=(0, 4))

        ttk.Label(scope_tools, text="三通道实时姿态动态示波器", font=("Microsoft YaHei", 10, "bold")).pack(side=tk.LEFT)

        self.btn_scope_pause = ttk.Button(scope_tools, text="⏸️ 暂停", width=8, command=self.on_toggle_scope_pause)
        self.btn_scope_pause.pack(side=tk.RIGHT, padx=2)

        self.btn_scope_clear = ttk.Button(scope_tools, text="🧹 清屏", width=7, command=self.on_clear_scope)
        self.btn_scope_clear.pack(side=tk.RIGHT, padx=2)

        # 示波器控件 (自适应缩放)
        self.scope = RealtimeOscilloscope(left_frame, width=520, height=260)
        self.scope.pack(side=tk.TOP, fill=tk.BOTH, expand=True)

        # 底部数字仪表卡片
        meter_card = ttk.LabelFrame(left_frame, text="当前姿态关键量测仪表", padding=4)
        meter_card.pack(side=tk.BOTTOM, fill=tk.X, pady=(4, 0))

        self.lbl_val_theta = ttk.Label(meter_card, text="摆杆偏角: +00.0°", font=("Consolas", 10, "bold"), foreground="#0284c7")
        self.lbl_val_theta.grid(row=0, column=0, padx=8, pady=1, sticky="w")

        self.lbl_val_alpha = ttk.Label(meter_card, text="转臂偏角: +00.0°", font=("Consolas", 10, "bold"), foreground="#d97706")
        self.lbl_val_alpha.grid(row=0, column=1, padx=8, pady=1, sticky="w")

        self.lbl_val_pwm = ttk.Label(meter_card, text="电机 PWM: +0000", font=("Consolas", 10, "bold"), foreground="#9333ea")
        self.lbl_val_pwm.grid(row=0, column=2, padx=8, pady=1, sticky="w")

        self.lbl_val_adc = ttk.Label(meter_card, text="ADC采样: 2048 (ZR=3196)", font=("Consolas", 9))
        self.lbl_val_adc.grid(row=1, column=0, padx=8, pady=1, sticky="w")

        self.lbl_val_pulse = ttk.Label(meter_card, text="编码器脉冲: +00000", font=("Consolas", 9))
        self.lbl_val_pulse.grid(row=1, column=1, padx=8, pady=1, sticky="w")

        self.lbl_val_fsm_text = ttk.Label(meter_card, text="状态机: 待机挂起 (HANGING)", font=("Microsoft YaHei", 9))
        self.lbl_val_fsm_text.grid(row=1, column=2, padx=8, pady=1, sticky="w")

        self.lbl_val_lqr_terms = ttk.Label(
            meter_card,
            text="LQR各状态控制分量: PK1=--  PK2=--  PK3=--  PK4=--",
            font=("Consolas", 9, "bold"), foreground="#059669"
        )
        self.lbl_val_lqr_terms.grid(row=2, column=0, columnspan=3, padx=8, pady=2, sticky="w")

        # 右侧面板: 参数调节控制器
        right_frame = ttk.Frame(paned, padding=4)
        paned.add(right_frame, weight=2)

        # 底部常驻核心动作区 (固定在最底端，无论屏幕大小绝对不被遮挡！)
        act_frame = ttk.Frame(right_frame, padding=(0, 4))
        act_frame.pack(side=tk.BOTTOM, fill=tk.X)

        sync_check = ttk.Checkbutton(act_frame, text="⚡ 拖动滑块即时自动注入板卡", variable=self.live_sync_var)
        sync_check.pack(side=tk.TOP, anchor="w", pady=(0, 2))

        btn_row1 = ttk.Frame(act_frame)
        btn_row1.pack(fill=tk.X, pady=1)

        self.btn_apply = tk.Button(btn_row1, text="📤 立即注入当前参数至板卡", bg="#0284c7", fg="white", activebackground="#0369a1",
                                   font=("Microsoft YaHei", 10, "bold"), pady=4, cursor="hand2", command=self.on_apply_params)
        self.btn_apply.pack(side=tk.LEFT, fill=tk.X, expand=True)

        btn_row2 = ttk.Frame(act_frame)
        btn_row2.pack(fill=tk.X, pady=1)

        self.btn_auto_tune = tk.Button(btn_row2, text="🤖 一键全自动闭环寻优", bg="#7c3aed", fg="white", activebackground="#6d28d9",
                                       font=("Microsoft YaHei", 9, "bold"), pady=3, cursor="hand2", command=self.on_run_auto_tune)
        self.btn_auto_tune.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 2))

        self.btn_flash = tk.Button(btn_row2, text="💾 固化写回源码并烧录", bg="#059669", fg="white", activebackground="#047857",
                                   font=("Microsoft YaHei", 9, "bold"), pady=3, cursor="hand2", command=self.on_flash_to_fpga)
        self.btn_flash.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(2, 0))

        # 上方可滚动区域 (嵌入 ScrollableFrame，支持鼠标滚轮与拖动，小屏幕完整上下滚动)
        scroll_pane = ScrollableFrame(right_frame)
        scroll_pane.pack(side=tk.TOP, fill=tk.BOTH, expand=True)
        scroll_content = scroll_pane.scroll_window

        # 方案预设一键载入
        preset_frame = ttk.LabelFrame(scroll_content, text="⚡ 调参方案预设 (快速一键对齐)", padding=4)
        preset_frame.pack(side=tk.TOP, fill=tk.X, pady=(0, 4))

        self.preset_combo = ttk.Combobox(preset_frame, values=list(PARAM_PRESETS.keys()), state="readonly")
        self.preset_combo.current(0)
        self.preset_combo.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
        self.preset_combo.bind("<<ComboboxSelected>>", self._on_preset_selected)

        btn_load_preset = ttk.Button(preset_frame, text="📥 载入并填入", command=self._on_load_preset_clicked)
        btn_load_preset.pack(side=tk.RIGHT, padx=(2, 0))

        btn_query_hw = ttk.Button(preset_frame, text="🔍 回读硬件 ('P')", command=self.on_query_hardware_params)
        btn_query_hw.pack(side=tk.RIGHT, padx=(2, 0))

        first_preset_key = list(PARAM_PRESETS.keys())[0]
        self.lbl_preset_desc = ttk.Label(preset_frame, text=PARAM_PRESETS[first_preset_key]["DESC"], font=("Microsoft YaHei", 8), foreground="#475569")
        self.lbl_preset_desc.pack(side=tk.BOTTOM, fill=tk.X, pady=(2, 0))

        # 零位专用实时微调工具栏 (免按 SW3，支持在线步进与当前采样一键锁存)
        zero_bar = ttk.LabelFrame(scroll_content, text="🎯 零位极速在线微调 (免按 SW3，彻底消除转臂单向自转漂移)", padding=6)
        zero_bar.pack(side=tk.TOP, fill=tk.X, pady=(0, 4))

        z_btn_row = ttk.Frame(zero_bar)
        z_btn_row.pack(fill=tk.X)

        ttk.Button(z_btn_row, text="◀◀ -5", width=6, command=lambda: self.on_nudge_zero(-5)).pack(side=tk.LEFT, padx=1)
        ttk.Button(z_btn_row, text="◀ -1", width=5, command=lambda: self.on_nudge_zero(-1)).pack(side=tk.LEFT, padx=1)

        cur_zero = self.current_params.get("ZERO", 3194)
        self.lbl_zero_quick = ttk.Label(z_btn_row, text=f"当前零位: {cur_zero} {self._format_gain('ZERO', cur_zero)}", font=("Consolas", 9, "bold"), foreground="#0369a1")
        self.lbl_zero_quick.pack(side=tk.LEFT, padx=6)

        ttk.Button(z_btn_row, text="+1 ▶", width=5, command=lambda: self.on_nudge_zero(1)).pack(side=tk.LEFT, padx=1)
        ttk.Button(z_btn_row, text="+5 ▶▶", width=6, command=lambda: self.on_nudge_zero(5)).pack(side=tk.LEFT, padx=1)

        ttk.Button(z_btn_row, text="🎯 采当前ADC为零位", command=self.on_capture_current_adc_as_zero).pack(side=tk.RIGHT, padx=2)
        ttk.Button(z_btn_row, text="🔄 复位3194", command=lambda: self.on_set_zero_direct(3194)).pack(side=tk.RIGHT, padx=2)

        # 参数调节滑块与微调控件
        tuner_card = ttk.LabelFrame(scroll_content, text="在线参数原子调节 (免重新编译，0延迟下发)", padding=6)
        tuner_card.pack(side=tk.TOP, fill=tk.X, expand=True)

        # 参数配置持久化状态与快捷保存栏
        cfg_bar = ttk.Frame(tuner_card)
        cfg_bar.pack(fill=tk.X, pady=(0, 4))

        ttk.Button(cfg_bar, text="💾 保存当前设定为默认 (Ctrl+S)", command=self.on_manual_save_config).pack(side=tk.LEFT, padx=(0, 4))
        ttk.Button(cfg_bar, text="🔄 恢复推荐出厂值", command=self.on_restore_factory_defaults).pack(side=tk.LEFT, padx=2)

        self.lbl_cfg_status = ttk.Label(cfg_bar, text="💡 退出程序时将自动保存当前设定参数", font=("Microsoft YaHei", 8), foreground="#475569")
        self.lbl_cfg_status.pack(side=tk.RIGHT, padx=4)

        self.param_controls = {}
        param_defs = [
            ("K1", "K1: 摆杆直立刚度", -60000, -10000, self.current_params.get("K1", -16000), 500, "增大使摆杆更刚硬、回正更迅猛；过大会剧烈高频抖颤。"),
            ("K2", "K2: 摆杆速度阻尼", -10000, -500, self.current_params.get("K2", -1500), 100, "增大平抑低频晃动；超过-1600会激发电磁高频啸叫。"),
            ("K3", "K3: 转臂位置刚度", -25000, 0, self.current_params.get("K3", -2400), 200, "增大克服转臂静摩擦死区；过大会引起转臂围绕零点摇晃。"),
            ("K4_min", "K4_min: 转臂微动阻尼 (|ω|≤0.5rad/s)", -6000, 0, self.current_params.get("K4_min", -800), 100, "低速微动区弱阻尼(默认-800)，消除单脉冲量化冲击引起的电机高频发麻抽颤。"),
            ("K4_max", "K4_max: 转臂刹车阻尼 (|ω|≥2.0rad/s)", -15000, -1000, self.current_params.get("K4_max", -3200), 200, "高速大晃动区强阻尼(默认-3200)，迅速踩死转臂飞车过冲；0.5~2.0rad/s平滑线性过渡。"),
            ("KICK", "KICK: 起摆踢摆推力", 500000, 2500000, self.current_params.get("KICK", 857222), 65536, "果断冲过电位器死区；冲顶欠冲差两三度可增至 1500000。"),
            ("ZERO", "ZERO: 倒立平衡零位", 2800, 3600, self.current_params.get("ZERO", 3194), 1, "绝对垂直平衡基准码值(默认3194)。增大向前倾，减小向后倾；快捷键: '[' / ']' 微调±1, '{' / '}' 粗调±5。"),
        ]

        for idx, (pkey, title, min_v, max_v, def_v, step_v, tip_str) in enumerate(param_defs):
            row_box = ttk.Frame(tuner_card)
            row_box.pack(fill=tk.X, pady=2)

            # 标题与当前增益换算值
            header_row = ttk.Frame(row_box)
            header_row.pack(fill=tk.X)
            lbl_title = ttk.Label(header_row, text=title, font=("Microsoft YaHei", 9, "bold"))
            lbl_title.pack(side=tk.LEFT)

            lbl_gain = ttk.Label(header_row, text=self._format_gain(pkey, def_v), font=("Consolas", 8), foreground="#0369a1")
            lbl_gain.pack(side=tk.RIGHT)

            # 控件行: [-] [滑块] [+] [数值输入框]
            ctrl_row = ttk.Frame(row_box)
            ctrl_row.pack(fill=tk.X, pady=(1, 0))

            var_val = tk.IntVar(value=def_v)

            btn_sub = ttk.Button(ctrl_row, text="◀", width=3,
                                 command=lambda k=pkey, s=-step_v: self._step_param(k, s))
            btn_sub.pack(side=tk.LEFT)

            scale = ttk.Scale(ctrl_row, from_=min_v, to=max_v, variable=var_val, orient=tk.HORIZONTAL,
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

        # LQI 积分消除静差项 (K5 / 转臂积分) 状态显示
        int_card = tk.Frame(tuner_card, bg="#f1f5f9", padx=6, pady=4, relief=tk.GROOVE, bd=1)
        int_card.pack(fill=tk.X, pady=(4, 2))

        int_header = tk.Frame(int_card, bg="#f1f5f9")
        int_header.pack(fill=tk.X)
        tk.Label(int_header, text="K5: 转臂积分增益 (LQI 消除静差)", bg="#f1f5f9", fg="#0f172a", font=("Microsoft YaHei", 9, "bold")).pack(side=tk.LEFT)
        tk.Label(int_header, text="增益: -4.000 (固化高效移位)", bg="#f1f5f9", fg="#059669", font=("Consolas", 8, "bold")).pack(side=tk.RIGHT)

        int_info = tk.Label(int_card, text="• 积分使能窗口: 摆角 ±10.0° (大晃动期冻结累加，彻底消解饱和 Windup)\n• 积分输出限幅: ±0.50 rad (~166 PWM 纠偏拉力，助力稳态静差 < 0.20°)",
                            bg="#f1f5f9", fg="#475569", font=("Microsoft YaHei", 8), justify=tk.LEFT)
        int_info.pack(fill=tk.X, pady=(1, 0))

    def _format_gain(self, key: str, raw_val: int) -> str:
        if key in ["K1", "K2", "K3", "K4", "K4_min", "K4_max"]:
            gain = raw_val / 1024.0
            return f"(增益: {gain:+.3f})"
        elif key == "KICK":
            rad = raw_val / 65536.0
            return f"(推力: {rad:.1f} rad/s²)"
        elif key == "ZERO":
            delta = raw_val - 3196
            deg = delta * 360.0 / 4096.0
            return f"(Δ{delta:+d} / {deg:+.2f}°)"
        return ""

    def _step_param(self, key: str, step: int):
        ctrl = self.param_controls[key]
        cur = ctrl["var"].get()
        new_v = max(ctrl["min"], min(ctrl["max"], cur + step))
        ctrl["var"].set(new_v)
        ctrl["entry"].delete(0, tk.END)
        ctrl["entry"].insert(0, str(new_v))
        ctrl["lbl_gain"].config(text=self._format_gain(key, new_v))
        self.current_params[key] = new_v
        if key == "ZERO" and hasattr(self, "lbl_zero_quick"):
            self.lbl_zero_quick.config(text=f"当前零位: {new_v} {self._format_gain('ZERO', new_v)}")
        if self.live_sync_var.get():
            self._trigger_live_sync()

    def _on_scale_moved(self, key: str, val_str: str):
        v = int(float(val_str))
        ctrl = self.param_controls[key]
        ctrl["entry"].delete(0, tk.END)
        ctrl["entry"].insert(0, str(v))
        ctrl["lbl_gain"].config(text=self._format_gain(key, v))
        self.current_params[key] = v
        if key == "ZERO" and hasattr(self, "lbl_zero_quick"):
            self.lbl_zero_quick.config(text=f"当前零位: {v} {self._format_gain('ZERO', v)}")
        if self.live_sync_var.get():
            self._trigger_live_sync()
        else:
            self.set_status(f"📝 {key} 设为 {v} (未下发: 请点击【立即注入当前参数至板卡】，或勾选上方即时注入)")

    def _on_entry_submitted(self, key: str):
        ctrl = self.param_controls[key]
        try:
            v = int(ctrl["entry"].get().strip())
            v = max(ctrl["min"], min(ctrl["max"], v))
            ctrl["var"].set(v)
            ctrl["lbl_gain"].config(text=self._format_gain(key, v))
            self.current_params[key] = v
            if key == "ZERO" and hasattr(self, "lbl_zero_quick"):
                self.lbl_zero_quick.config(text=f"当前零位: {v} {self._format_gain('ZERO', v)}")
            if self.live_sync_var.get():
                self._trigger_live_sync()
        except ValueError:
            pass

    def _trigger_live_sync(self):
        # 150ms 节流防抖
        now = time.time()
        if now - self.last_sync_time > 0.15:
            self.last_sync_time = now
            self.on_apply_params(silent=True)

    def _on_preset_selected(self, event):
        sel = self.preset_combo.get()
        if sel in PARAM_PRESETS:
            self.lbl_preset_desc.config(text=PARAM_PRESETS[sel]["DESC"])

    def _on_load_preset_clicked(self):
        sel = self.preset_combo.get()
        if sel in PARAM_PRESETS:
            p = PARAM_PRESETS[sel]
            self.load_params_dict(p)
            self.set_status(f"已载入方案: {sel}，可点击【立即注入】下发。")

    def load_params_dict(self, p: Dict[str, int]):
        p_copy = dict(p)
        # 兼容旧预设中仅包含 K4 的情况
        if "K4" in p_copy:
            if "K4_min" not in p_copy:
                p_copy["K4_min"] = p_copy["K4"]
            if "K4_max" not in p_copy:
                p_copy["K4_max"] = p_copy["K4"]
        for k in ["K1", "K2", "K3", "K4_min", "K4_max", "KICK", "ZERO"]:
            if k in p_copy and k in self.param_controls:
                v = p_copy[k]
                ctrl = self.param_controls[k]
                ctrl["var"].set(v)
                ctrl["entry"].delete(0, tk.END)
                ctrl["entry"].insert(0, str(v))
                ctrl["lbl_gain"].config(text=self._format_gain(k, v))
                self.current_params[k] = v
        # 同步保留 K4 键兼容旧代码调用
        self.current_params["K4"] = self.current_params.get("K4_max", self.current_params.get("K4_min", -2000))
        if "ZERO" in p and hasattr(self, "lbl_zero_quick"):
            self.lbl_zero_quick.config(text=f"当前零位: {p['ZERO']} {self._format_gain('ZERO', p['ZERO'])}")

    # -------------------------------------------------------------------------
    # 调参配置本地持久化管理 (自动保存退出时的设定值并于启动时无缝恢复)
    # -------------------------------------------------------------------------
    def _load_persisted_config(self) -> dict:
        """从本地 json 配置文件读取上次退出时保存的参数与端口设置"""
        if os.path.exists(CONFIG_FILE):
            try:
                with open(CONFIG_FILE, "r", encoding="utf-8") as f:
                    data = json.load(f)
                if isinstance(data, dict) and "params" in data:
                    params = data["params"]
                    # 兼容历史配置文件中仅有 K4 的情形
                    if "K4" in params:
                        if "K4_min" not in params:
                            params["K4_min"] = params["K4"]
                        if "K4_max" not in params:
                            params["K4_max"] = params["K4"]
                    valid_params = {}
                    for k in ["K1", "K2", "K3", "K4_min", "K4_max", "KICK", "ZERO"]:
                        if k in params and isinstance(params[k], (int, float)):
                            valid_params[k] = int(params[k])
                        else:
                            valid_params[k] = DEFAULT_FALLBACK_PARAMS[k]
                    valid_params["K4"] = valid_params.get("K4_max", DEFAULT_FALLBACK_PARAMS.get("K4", -2000))
                    data["params"] = valid_params
                    print(f"[CONFIG] 成功从 {CONFIG_FILE} 载入上次保存的调参配置: {valid_params}")
                    return data
            except Exception as e:
                print(f"[WARN] 读取持久化配置异常: {e}，将采用推荐默认参数。")
        return {
            "params": dict(DEFAULT_FALLBACK_PARAMS),
            "port": "",
            "baud": "115200"
        }

    def _save_persisted_config(self) -> bool:
        """将当前界面的参数与串口选择持久化写入本地 json 配置文件"""
        try:
            # 优先从当前控件输入框提取实时数值
            live_params = {}
            for k in ["K1", "K2", "K3", "K4_min", "K4_max", "KICK", "ZERO"]:
                if hasattr(self, "param_controls") and k in self.param_controls:
                    ctrl = self.param_controls[k]
                    try:
                        val = int(ctrl["entry"].get().strip())
                        val = max(ctrl["min"], min(ctrl["max"], val))
                        live_params[k] = val
                    except Exception:
                        live_params[k] = self.current_params.get(k, DEFAULT_FALLBACK_PARAMS[k])
                else:
                    live_params[k] = self.current_params.get(k, DEFAULT_FALLBACK_PARAMS[k])

            # 同步更新 K4 兼容键
            live_params["K4"] = live_params.get("K4_max", live_params.get("K4_min", -2000))

            port_val = self.port_combo.get().strip() if hasattr(self, "port_combo") else ""
            baud_val = self.baud_combo.get().strip() if hasattr(self, "baud_combo") else "115200"

            payload = {
                "updated_at": time.strftime("%Y-%m-%d %H:%M:%S"),
                "port": port_val,
                "baud": baud_val,
                "params": live_params
            }
            with open(CONFIG_FILE, "w", encoding="utf-8") as f:
                json.dump(payload, f, indent=2, ensure_ascii=False)
            print(f"[CONFIG] 调参设定已持久化保存至 {CONFIG_FILE}: {live_params}")
            return True
        except Exception as e:
            print(f"[ERROR] 持久化保存参数失败: {e}")
            return False

    def on_window_closing(self):
        """窗口关闭拦截：保存参数并安全断开串口"""
        try:
            self._save_persisted_config()
        except Exception as e:
            print(f"[ERROR] 退出保存参数异常: {e}")
        try:
            if hasattr(self, "engine") and self.engine.is_connected():
                self.engine.disconnect()
        except Exception:
            pass
        self.root.destroy()

    def on_manual_save_config(self):
        """手动保存当前参数配置为启动默认"""
        if self._save_persisted_config():
            self.set_status("💾 当前设定参数已成功保存！下次启动将自动载入。")
            if hasattr(self, "lbl_cfg_status"):
                self.lbl_cfg_status.config(text=f"✅ 已于 {time.strftime('%H:%M:%S')} 保存为启动默认", foreground="#059669")

    def on_restore_factory_defaults(self):
        """恢复出厂推荐参数"""
        ans = messagebox.askyesno("恢复出厂推荐", "是否将当前参数重置为出厂推荐最佳参数？\n(K1=-16000, K2=-1500, K3=-2400, K4_min=-800, K4_max=-3200, ZERO=3194)")
        if ans:
            self.load_params_dict(DEFAULT_FALLBACK_PARAMS)
            self._save_persisted_config()
            self.set_status("🔄 已恢复为推荐最佳参数，并已保存为启动配置。")
            if hasattr(self, "lbl_cfg_status"):
                self.lbl_cfg_status.config(text="🔄 已恢复并保存出厂推荐参数", foreground="#0284c7")

    # -------------------------------------------------------------------------
    # Tab 2: 📖 实物闭环调参全景指南 (内置富文本排版 + 一键填入对策按键)
    # -------------------------------------------------------------------------
    def _build_tab_guide(self, parent):
        # 顶部快速跳转条
        nav_frame = ttk.Frame(parent)
        nav_frame.pack(side=tk.TOP, fill=tk.X, pady=(0, 6))

        ttk.Label(nav_frame, text="📖 现场实操速查导航:", font=("Microsoft YaHei", 9, "bold")).pack(side=tk.LEFT, padx=(0, 6))

        ttk.Button(nav_frame, text="1. 上电60秒SOP", command=lambda: self._scroll_guide_to("sec_sop")).pack(side=tk.LEFT, padx=3)
        ttk.Button(nav_frame, text="2. 参数规律字典", command=lambda: self._scroll_guide_to("sec_dict")).pack(side=tk.LEFT, padx=3)
        ttk.Button(nav_frame, text="3. 现场四大痛点", command=lambda: self._scroll_guide_to("sec_pain")).pack(side=tk.LEFT, padx=3)
        ttk.Button(nav_frame, text="4. 安全与急停", command=lambda: self._scroll_guide_to("sec_safe")).pack(side=tk.LEFT, padx=3)

        # 文本容器
        self.guide_text = scrolledtext.ScrolledText(parent, wrap=tk.WORD, font=("Consolas", 10), bg="#f8fafc", fg="#0f172a", padx=12, pady=10)
        self.guide_text.pack(side=tk.TOP, fill=tk.BOTH, expand=True)

        # 底部快捷应用栏
        apply_bar = ttk.LabelFrame(parent, text="⚡ 痛点对策参数一键联动注入", padding=6)
        apply_bar.pack(side=tk.BOTTOM, fill=tk.X, pady=(6, 0))

        ttk.Button(apply_bar, text="🛡️ 应用消除加速自转参数",
                   command=lambda: self._apply_countermeasure_preset("自转消除", {"K1": -30720, "K2": -2048, "K3": -3584, "K4_min": -800, "K4_max": -3072, "K4": -3072, "KICK": 1179648})).pack(side=tk.LEFT, padx=4)

        ttk.Button(apply_bar, text="🚀 应用大推力防欠冲参数",
                   command=lambda: self._apply_countermeasure_preset("防欠冲", {"K1": -35843, "K2": -3279, "K3": -9996, "K4_min": -1500, "K4_max": -5932, "K4": -5932, "KICK": 1572864})).pack(side=tk.LEFT, padx=4)

        ttk.Button(apply_bar, text="💎 恢复推荐极致消颤基准",
                   command=lambda: self._apply_countermeasure_preset("消颤基准", PARAM_PRESETS.get("极致平稳消颤方案 (最新突破推荐)", list(PARAM_PRESETS.values())[0]))).pack(side=tk.LEFT, padx=4)

        self._populate_guide_content()

    def _scroll_guide_to(self, mark_name: str):
        try:
            self.guide_text.see(mark_name)
        except Exception:
            pass

    def _apply_countermeasure_preset(self, tag: str, params: Dict[str, int]):
        self.load_params_dict(params)
        self.notebook.select(self.tab_tuner)
        self.on_apply_params()
        messagebox.showinfo("对策参数已注入", f"已成功将【{tag}】对策参数填入调参面板并同步写入板卡寄存器！\n请观察倒立摆反应。")

    def _populate_guide_content(self):
        t = self.guide_text
        t.tag_configure("title", font=("Microsoft YaHei", 14, "bold"), foreground="#0369a1", spacing1=10, spacing3=6)
        t.tag_configure("h1", font=("Microsoft YaHei", 12, "bold"), foreground="#1e293b", spacing1=14, spacing3=4)
        t.tag_configure("h2", font=("Microsoft YaHei", 10, "bold"), foreground="#0f766e", spacing1=8, spacing3=2)
        t.tag_configure("bold", font=("Consolas", 10, "bold"))
        t.tag_configure("alert", font=("Microsoft YaHei", 9, "bold"), foreground="#b91c1c", background="#fee2e2")
        t.tag_configure("tip", font=("Microsoft YaHei", 9), foreground="#15803d")
        t.tag_configure("code", font=("Consolas", 9), foreground="#6d28d9", background="#f3e8ff")

        t.insert(tk.END, "J280 姿态控制系统 —— 实物闭环快速自动调参指南 (TUNING GUIDE)\n\n", "title")

        # 第〇章
        t.mark_set("sec_sop", tk.END)
        t.insert(tk.END, "【第〇章：硬件现场上电 60 秒标准作业流程 (SOP)】\n", "h1")
        t.insert(tk.END, """若现场板卡刚刚通电上电，请依序执行五步轻检：
  1. 轻拨体检：手指拨起摆杆约 45° 松手，自然自由往复摆动应 ≥ 15 次（确认微型滚珠轴承未拧过紧）；
  2. 标定零点：手扶摆杆垂直绝对倒立点，点击【垂直标定】（或板载 SW3），板载 LED1 由慢闪变常亮；
  3. 扶正归零：手扶水平转臂指向正前方基准位置，点击【转臂归零】（或板载 SW2），编码器脉冲归零；
  4. 自然释放：松开双手让摆杆在重力作用下自然下垂悬挂（状态机处于 S=0 HANGING 待机态）；
  5. 合闸起摆：点击【合闸起摆】（或板载 SW1），电机启动自适应能量泵，冲顶并在顶点瞬间捕获自平衡！
""", "tip")

        # 第一章
        t.mark_set("sec_dict", tk.END)
        t.insert(tk.END, "\n【第一章：关键控制参数物理效应与规律速查表】\n", "h1")
        t.insert(tk.END, """本系统全状态 LQI 扩展反馈律：u = -(K1·θ + K2·θ̇ + K3·α + K4·α̇ + K5·∫(α - α_target)dt)

● K1 [摆杆直立刚度] (默认: -35843 / -35.003 V/rad)
   物理效应：增大使倒立支撑更硬、抗推力回正更迅猛。
   极限表现：若过大（如超过 -48000），摆杆将在顶点附近出现高频震颤，电机急剧发烫。

● K2 [摆杆速度阻尼] (默认: -3279 / -3.202 V/(rad/s))
   物理效应：平抑 10 位并行 ADC 速度差分量化噪声，抑制接杆瞬间的速度过冲。
   极限表现：若过大（如超过 -6000），摆杆感觉黏滞沉重，接杆时反应迟缓导致软摔。

● K3 [转臂位置刚度] (默认: -9996 / -9.762 V/rad)
   物理效应：给转臂施加定点回中力矩，用于克服导轨与电刷的静摩擦死区。
   极限表现：若过大，转臂为了回原点产生巨大加速度，将直接把上方的摆杆拽翻。

● K4 [转臂速度阻尼] (默认: -5932 / -5.793 V/(rad/s))
   物理效应：强阻尼平抑大转角飞车与超调，确保转臂在旋转回中时柔顺平稳刹车。
   极限表现：若过小，转臂在受到扰动后会来回大幅摇晃漂移，无法静止。

● K5 [转臂积分消除静差] (当前固化值: -4.000 / Q10 移位 <<< 12)
   物理效应：累加转臂角度误差，在不抢占防倾倒力矩的前提下缓慢增加回拉偏置电压，彻底消除电机静摩擦死区造成的残余静差。
   实现细节：理论 CARE 解为 -4.000 (Q10 = 4096 = 2^12)。为极度节约高云 FPGA 的 MULT18X18 乘法器资源（余量仅剩 3 个），RTL 直接使用无 DSP 开销的算术左移实现。配合 ±10° 条件积分窗口 (晃动期冻结) 与 ±0.50 rad 限幅 (防饱和)，使稳态静差达到惊人的 0.03° (<0.20° 拓展要求)。

● KICK [起摆踢摆推力] (默认: 1179648 / 18.0 rad/s²)
   物理效应：初次启动与过零换向时果断穿透 WDD35D4 电位器水平 97° 阻滞区。
   极限表现：推力不足则无法荡起；若摆杆冲顶总差微弱两三度，可上调至 1441792~1572864。
\n""")

        # 第二章
        t.mark_set("sec_pain", tk.END)
        t.insert(tk.END, "【第二章：实物闭环调参四大高频真机痛点与精准对策】\n", "h1")

        t.insert(tk.END, "▶ 痛点 1：摆杆在 165° 提前切入自平衡导致接杆摔落\n", "h2")
        t.insert(tk.END, """【现象】：摆杆未到最高点，在 165° 左右（S=2）电机突然反向抽动，摆杆瞬间向后跌落。
【根因】：捕获角窗口设得过宽（如 14°~16°）。摆杆在 165° 处仍有下坠重力矩，LQR 过早介入不仅无法托住摆杆，反作用力直接将其扯落。
【对策】：RTL 中已将捕获窗口收窄至 11.0° (169°~180°) 且角速度 < 3.0 rad/s。实测切入点严格位于 ≥ 179°。
""")

        t.insert(tk.END, "▶ 痛点 2：起摆蓄力冲顶“还是差一点角度”（在 165°~168° 速度归零回落）\n", "h2")
        t.insert(tk.END, """【现象】：摆杆往复摆动蓄能良好，但冲顶时总差两三度触碰不到 169° 捕获窗口。
【根因】：电位器滑片摩擦与轴承黏滞阻尼耗能，理论无摩擦能量泵判定 E>=0 过早停泵（欠冲）。
【对策】：增大摩擦补偿裕量（从 +5% 调升至 +8.5%~10%），并将踢摆推力提升至 22~24 rad/s²（1441792~1572864）。
""")

        t.insert(tk.END, "▶ 痛点 3：接杆维持后单向加速旋转或滑落跌倒（转满 4 圈撞软限位）\n", "h2")
        t.insert(tk.END, """【现象】：接杆瞬间平稳，但维持数秒后转臂持续单向加速自转，最终撞击软限位断电刹停。
【根因】：套件 L 型折弯摆杆物理质心非对称几何偏心！真机实际倒立重力自平衡绝对垂直中值位于 ADC ≈ 3196 (非对称中心 2048)。若零位设错会产生高达 1.0 rad/s² 的恒定角加速度自转。
【对策】：固化真实物理零位 3196，并装载【实物长稳防自转方案】（K1=-30720, K3=-3584, K4=-3072），配合 ±10° 条件 LQI 积分器消静差，彻底杜绝自转！
""")

        t.insert(tk.END, "▶ 痛点 4：转臂大幅拉扯导致电机电压饱和削波、摆杆失能跌落\n", "h2")
        t.insert(tk.END, """【现象】：起摆进入平衡后，若转臂偏角较大，电机发出剧烈高压叫声，随后摆杆突然失控跌落。
【根因】：转臂外环在大偏差时请求电压过高（>7V），挤占了 12V 动力轨，导致内环防倾倒控制力矩被削波饱和。
【对策】：在 RTL 中启用外环动力裕量限幅（位置误差限幅 ±45°，速度限幅 ±3.5 rad/s），确保内环拥有 ≥60% 的防倾倒绝对支配权。
\n""")

        # 第三章
        t.mark_set("sec_safe", tk.END)
        t.insert(tk.END, "【第三章：双重安全保护与急停须知】\n", "h1")
        t.insert(tk.END, """1. 硬件物理按键最高安全特权：
   无论上位机处于何种调参或自动优化状态，只要按下板载 SW1（或硬件复位 SW5），FPGA 将在 20ns 内无条件立即切断电机使能（TB6612 动态刹车制动）！
2. 上位机急停快捷键：
   在上位机界面任何位置按下【空格键 (Space)】或【Esc 键】，或点击界面左上方大红按键【🛑 紧急急停】，均会以最高优先级毫秒级关断电机！
""")
        t.config(state=tk.DISABLED)

    # -------------------------------------------------------------------------
    # Tab 3: 📊 性能评估与遥测日志
    # -------------------------------------------------------------------------
    def _build_tab_eval(self, parent):
        # 1. 顶部评测与操作控制面板
        eval_ctrl_frame = ttk.LabelFrame(parent, text="闭环自平衡性能量化评测与智能诊断引擎", padding=8)
        eval_ctrl_frame.pack(side=tk.TOP, fill=tk.X, pady=(0, 6))

        row1 = ttk.Frame(eval_ctrl_frame)
        row1.pack(fill=tk.X, pady=(0, 4))

        ttk.Label(row1, text="评测时长 (秒):").pack(side=tk.LEFT, padx=(0, 4))
        self.spin_eval_duration = ttk.Spinbox(row1, from_=3, to=60, width=5)
        self.spin_eval_duration.set(6)
        self.spin_eval_duration.pack(side=tk.LEFT, padx=(0, 8))

        self.btn_run_eval = tk.Button(row1, text="▶ 开始性能评测与深度诊断", bg="#0284c7", fg="white", activebackground="#0369a1",
                                      font=("Microsoft YaHei", 9, "bold"), padx=10, pady=2, cursor="hand2", command=self.on_start_eval)
        self.btn_run_eval.pack(side=tk.LEFT, padx=(0, 8))

        self.eval_progress = ttk.Progressbar(row1, orient=tk.HORIZONTAL, length=180, mode="determinate")
        self.eval_progress.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 8))

        self.lbl_eval_status = ttk.Label(row1, text="就绪", foreground="#64748b")
        self.lbl_eval_status.pack(side=tk.RIGHT)

        # 操作工具栏按钮行
        row_tools = ttk.Frame(eval_ctrl_frame)
        row_tools.pack(fill=tk.X, pady=(4, 0))

        self.btn_apply_prescription = tk.Button(
            row_tools, text="💡 一键采纳调参建议", bg="#10b981", fg="white", activebackground="#059669",
            font=("Microsoft YaHei", 9, "bold"), padx=10, pady=2, cursor="hand2", state=tk.DISABLED,
            command=self.on_apply_prescription
        )
        self.btn_apply_prescription.pack(side=tk.LEFT, padx=(0, 8))

        ttk.Button(row_tools, text="🔍 回读硬件参数 ('P')", command=self.on_query_hardware_params).pack(side=tk.LEFT, padx=(0, 6))

        self.btn_export_report = ttk.Button(row_tools, text="📊 导出详细诊断报告 (HTML/MD)", command=self.on_export_diagnostic_report)
        self.btn_export_report.pack(side=tk.LEFT, padx=(0, 6))

        self.btn_export_csv = ttk.Button(row_tools, text="💾 导出全字段遥测 CSV", command=self.on_export_csv)
        self.btn_export_csv.pack(side=tk.LEFT, padx=(0, 6))

        self.btn_toggle_log = ttk.Button(row_tools, text="▼ 折叠原始串口流", command=self.on_toggle_log)
        self.btn_toggle_log.pack(side=tk.LEFT, padx=(0, 6))

        ttk.Button(row_tools, text="🧹 清空日志", command=self.on_clear_log).pack(side=tk.LEFT)

        # 2. 中部诊断结果卡片区域
        diag_container = ttk.Frame(parent)
        diag_container.pack(side=tk.TOP, fill=tk.BOTH, expand=True, pady=(0, 4))

        # A. 综合健康度大徽章
        banner_frame = ttk.Frame(diag_container)
        banner_frame.pack(side=tk.TOP, fill=tk.X, pady=(0, 4))

        self.lbl_overall_score = tk.Label(
            banner_frame, text="★ 系统综合健康度评分: 就绪 (请点击上方按钮开始闭环评测)",
            bg="#f1f5f9", fg="#475569", font=("Microsoft YaHei", 10, "bold"), padx=10, pady=3, relief=tk.GROOVE
        )
        self.lbl_overall_score.pack(side=tk.LEFT, fill=tk.X, expand=True)

        # B. 五大子系统健康状态卡片区 (横向 5 列等宽)
        cards_frame = ttk.LabelFrame(diag_container, text="🛡️ 五大控制子系统健康度与缺陷量化模型", padding=6)
        cards_frame.pack(side=tk.TOP, fill=tk.X, pady=(0, 4))

        for c in range(5):
            cards_frame.columnconfigure(c, weight=1, uniform="subcard")

        self.sub_card_widgets = {}
        sub_meta = [
            ("swingup_catch", "① 起摆狭角捕获", "冲顶与接杆"),
            ("attitude_stiffness", "② 姿态刚度 (K1)", "抖动与荡秋千"),
            ("damping_chatter", "③ 阻尼消颤 (K2/K4)", "量化微颤与发麻"),
            ("arm_autorotation", "④ 防自转 (K3/ZERO)", "自转与重力偏心"),
            ("actuator_margin", "⑤ 动力裕量 (PWM)", "电压饱和削波")
        ]

        for col_idx, (sid, title, subtitle) in enumerate(sub_meta):
            c_frame = tk.Frame(cards_frame, bg="#ffffff", relief=tk.SOLID, bd=1, padx=6, pady=4)
            c_frame.grid(row=0, column=col_idx, padx=3, pady=2, sticky="nsew")

            lbl_t = tk.Label(c_frame, text=title, font=("Microsoft YaHei", 8, "bold"), bg="#ffffff", fg="#334155")
            lbl_t.pack(anchor="w")

            lbl_score = tk.Label(c_frame, text="-- 分", font=("Consolas", 12, "bold"), bg="#ffffff", fg="#64748b")
            lbl_score.pack(anchor="w", pady=(1, 0))

            lbl_badge = tk.Label(c_frame, text="[ 就绪 ]", font=("Microsoft YaHei", 8), bg="#f1f5f9", fg="#64748b")
            lbl_badge.pack(anchor="w", pady=(1, 2))

            lbl_metric = tk.Label(c_frame, text=subtitle, font=("Microsoft YaHei", 7), bg="#ffffff", fg="#94a3b8")
            lbl_metric.pack(anchor="w")

            self.sub_card_widgets[sid] = {
                "frame": c_frame,
                "score": lbl_score,
                "badge": lbl_badge,
                "metric": lbl_metric
            }

        # C. 深度瓶颈归因分析卡片
        rc_frame = ttk.LabelFrame(diag_container, text="🔍 子系统瓶颈与故障归因深度剖析", padding=6)
        rc_frame.pack(side=tk.TOP, fill=tk.X, pady=(0, 4))

        self.lbl_root_cause = tk.Label(
            rc_frame, text="系统处于待机就绪状态。评测完成后将根据动力学模型自动诊断瓶颈机理并给出对策。",
            font=("Microsoft YaHei", 8), bg="#fffbeb", fg="#92400e", padx=8, pady=3, anchor="w", justify=tk.LEFT
        )
        self.lbl_root_cause.pack(fill=tk.X)

        # D. 智能调参处方签表格
        rx_frame = ttk.LabelFrame(diag_container, text="💡 智能调参处方签 (根据量化指标自动反解微调参数)", padding=6)
        rx_frame.pack(side=tk.TOP, fill=tk.BOTH, expand=True, pady=(0, 2))

        tree_cols = ("param", "name", "current", "suggested", "delta", "priority", "reason", "expected")
        self.tree_prescription = ttk.Treeview(rx_frame, columns=tree_cols, show="headings", height=3)
        self.tree_prescription.heading("param", text="参数")
        self.tree_prescription.heading("name", text="中文释义")
        self.tree_prescription.heading("current", text="当前值")
        self.tree_prescription.heading("suggested", text="建议值")
        self.tree_prescription.heading("delta", text="调整 (Δ)")
        self.tree_prescription.heading("priority", text="优先级")
        self.tree_prescription.heading("reason", text="根因物理依据")
        self.tree_prescription.heading("expected", text="预期物理效果")

        self.tree_prescription.column("param", width=65, anchor="center")
        self.tree_prescription.column("name", width=120, anchor="w")
        self.tree_prescription.column("current", width=70, anchor="center")
        self.tree_prescription.column("suggested", width=75, anchor="center")
        self.tree_prescription.column("delta", width=65, anchor="center")
        self.tree_prescription.column("priority", width=65, anchor="center")
        self.tree_prescription.column("reason", width=250, anchor="w")
        self.tree_prescription.column("expected", width=230, anchor="w")

        tree_scroll = ttk.Scrollbar(rx_frame, orient=tk.VERTICAL, command=self.tree_prescription.yview)
        self.tree_prescription.configure(yscrollcommand=tree_scroll.set)
        self.tree_prescription.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        tree_scroll.pack(side=tk.RIGHT, fill=tk.Y)

        # 3. 底部可折叠原始串口流监控
        self.log_container_frame = ttk.LabelFrame(parent, text="实时原始遥测流监控 (1ms 硬件遥测)", padding=4)
        self.log_container_frame.pack(side=tk.BOTTOM, fill=tk.X, pady=(2, 0))

        tool_row = ttk.Frame(self.log_container_frame)
        tool_row.pack(side=tk.TOP, fill=tk.X, pady=(0, 2))

        self.chk_auto_scroll = tk.BooleanVar(value=True)
        ttk.Checkbutton(tool_row, text="自动滚屏", variable=self.chk_auto_scroll).pack(side=tk.LEFT, padx=(0, 8))

        self.raw_log_text = scrolledtext.ScrolledText(self.log_container_frame, wrap=tk.NONE, font=("Consolas", 8), bg="#0f172a", fg="#e2e8f0", height=4)
        self.raw_log_text.pack(side=tk.TOP, fill=tk.BOTH, expand=True)

    # -------------------------------------------------------------------------
    # 底部状态栏
    # -------------------------------------------------------------------------
    def _build_status_bar(self):
        status_frame = ttk.Frame(self.root, padding=(6, 2))
        status_frame.pack(side=tk.BOTTOM, fill=tk.X)

        self.lbl_status_msg = ttk.Label(status_frame, text="就绪。请确认连接 J280 板载调试串口 (115200 8-N-1)。", font=("Microsoft YaHei", 8))
        self.lbl_status_msg.pack(side=tk.LEFT)

        self.lbl_fps_info = ttk.Label(status_frame, text="帧率: 0 fps | 接收帧数: 0", font=("Consolas", 8), foreground="#64748b")
        self.lbl_fps_info.pack(side=tk.RIGHT)

    def set_status(self, msg: str):
        self.lbl_status_msg.config(text=msg)

    # -------------------------------------------------------------------------
    # 串口连接与端口管理
    # -------------------------------------------------------------------------
    def refresh_ports(self):
        if not HAS_SERIAL:
            messagebox.showerror("缺少依赖", "系统未检测到 pyserial 模块！\n请在终端运行: pip install pyserial")
            return
        ports = list(serial.tools.list_ports.comports())
        dev_list = [p.device for p in ports]
        self.port_combo["values"] = dev_list
        if dev_list:
            if not self.port_combo.get() or self.port_combo.get() not in dev_list:
                self.port_combo.current(0)
            self.set_status(f"扫描到 {len(dev_list)} 个可用端口: {', '.join(dev_list)}")
        else:
            self.port_combo.set("")
            self.set_status("未检测到任何串口设备，请检查 USB 调试线连接。")

    def auto_detect_and_connect(self):
        self.refresh_ports()
        if not HAS_SERIAL:
            return
        ports = list(serial.tools.list_ports.comports())
        best_port = None

        # 优先匹配上次成功使用并持久化保存的端口
        saved_port = self.persisted_config.get("port", "").strip() if hasattr(self, "persisted_config") else ""
        if saved_port and any(p.device == saved_port for p in ports):
            best_port = saved_port

        if not best_port:
            for p in ports:
                desc = (p.description or "").lower()
                hwid = (p.hwid or "").lower()
                if any(k in desc or k in hwid for k in ["ftdi", "ch340", "cp210", "gowin", "uart", "serial"]):
                    best_port = p.device
                    break
        if not best_port and ports:
            best_port = ports[0].device

        if best_port:
            self.port_combo.set(best_port)
            ok, msg = self.engine.connect(best_port, int(self.baud_combo.get()))
            if ok:
                self.btn_connect.config(text="🔌 断开连接")
                self.set_status(msg)
            else:
                self.set_status(f"自动连接 {best_port} 失败: {msg}")

    def toggle_connection(self):
        if self.engine.is_connected():
            self.engine.disconnect()
            self.btn_connect.config(text="🔌 连接板卡")
            self._update_badges_disconnected()
            self.set_status("串口已主动断开。")
        else:
            port = self.port_combo.get().strip()
            if not port:
                messagebox.showwarning("提示", "请先选择串口端口！")
                return
            baud = int(self.baud_combo.get().strip())
            ok, msg = self.engine.connect(port, baud)
            if ok:
                self.btn_connect.config(text="🔌 断开连接")
                self.set_status(msg)
            else:
                messagebox.showerror("连接失败", msg)
                self.set_status(msg)

    def _update_badges_disconnected(self):
        self.lbl_badge_fsm.config(text="[状态: 断开]", bg="#64748b", fg="white")
        self.lbl_badge_motor.config(text="[电机: 离线]", bg="#64748b", fg="white")
        self.lbl_badge_calib.config(text="[零位: 未知]", bg="#64748b", fg="white")
        self.lbl_badge_limit.config(text="[限位: 未知]", bg="#64748b", fg="white")

    # -------------------------------------------------------------------------
    # 控制指令响应
    # -------------------------------------------------------------------------
    def on_emergency_stop(self):
        """紧急急停 (最高优先级)"""
        ok = self.engine.send_cmd("X")
        if ok:
            self.set_status("🛑 已发送紧急急停指令 (E-STOP)，TB6612 进入动态能耗刹车！")
        else:
            self.set_status("⚠️ 串口未连接，急停指令未能发送！请直接按板载 SW1！")

    def on_start_motor(self):
        """合闸起摆"""
        if self.latest_frame and not self.latest_frame.calib_done:
            ans = messagebox.askyesno("零位未标定", "检测到摆杆尚未标定垂直倒立绝对零位 (CA=0)！\n是否立即触发重力零位自校准并合闸起摆？")
            if not ans:
                return
            self.engine.send_cmd("C")
            time.sleep(0.1)

        # 启动前清零转臂，确保充沛限位预算
        self.engine.send_cmd("Z")
        time.sleep(0.05)
        self.engine.send_cmd("1")
        self.set_status("🚀 已发送合闸起摆指令 (1)，状态机开始自适应能量泵！")

    def on_calibrate(self):
        """垂直标定"""
        self.engine.send_cmd("C")
        self.set_status("🎯 已发送绝对垂直零位标定指令 (SW3/C)。")

    def on_zero_arm(self):
        """转臂归零"""
        self.engine.send_cmd("Z")
        self.set_status("📐 已发送水平转臂归零指令 (SW2/Z)。")

    def on_mode_switch(self):
        """模式切换"""
        self.engine.send_cmd("M")
        self.set_status("🔄 已发送轨迹模式轮换指令 (SW4/M)。")

    def on_reset_params(self):
        """恢复硬件默认"""
        self.engine.send_cmd("R")
        self.set_status("⏪ 已发送恢复板载默认参数指令 (R)。")

    def on_nudge_zero(self, delta: int):
        """在线实时增减零位偏置 (免按 SW3 立即生效，消除单向漂移)"""
        cur = self.current_params.get("ZERO", 3196)
        new_v = max(2000, min(4000, cur + delta))
        if "ZERO" in self.param_controls:
            ctrl = self.param_controls["ZERO"]
            ctrl["var"].set(new_v)
            ctrl["entry"].delete(0, tk.END)
            ctrl["entry"].insert(0, str(new_v))
            ctrl["lbl_gain"].config(text=self._format_gain("ZERO", new_v))
        self.current_params["ZERO"] = new_v
        if hasattr(self, "lbl_zero_quick"):
            self.lbl_zero_quick.config(text=f"当前零位: {new_v} {self._format_gain('ZERO', new_v)}")
        if self.engine.is_connected():
            self.engine.send_zero_offset(new_v)
            deg = (new_v - 3196) * 360.0 / 4096.0
            self.set_status(f"🎯 零位已微调 {delta:+d} -> 当前 ZR={new_v} (偏移 {deg:+.2f}°)")
        else:
            self.set_status(f"📝 零位设为 {new_v} (串口未连接，请先连接板卡)")

    def on_set_zero_direct(self, val: int):
        """直接指定零位基准码值"""
        val = max(2000, min(4000, val))
        if "ZERO" in self.param_controls:
            ctrl = self.param_controls["ZERO"]
            ctrl["var"].set(val)
            ctrl["entry"].delete(0, tk.END)
            ctrl["entry"].insert(0, str(val))
            ctrl["lbl_gain"].config(text=self._format_gain("ZERO", val))
        self.current_params["ZERO"] = val
        if hasattr(self, "lbl_zero_quick"):
            self.lbl_zero_quick.config(text=f"当前零位: {val} {self._format_gain('ZERO', val)}")
        if self.engine.is_connected():
            self.engine.send_zero_offset(val)
            self.set_status(f"🎯 零位已设置为 {val} 并原子注入板卡！")
        else:
            self.set_status(f"📝 零位设为 {val} (串口未连接)")

    def on_capture_current_adc_as_zero(self):
        """一键采集当前 ADC 并计算对齐为绝对倒立零位 (免按 SW3)"""
        if not self.latest_frame:
            messagebox.showinfo("提示", "尚未接收到有效遥测数据，请先连接板卡调试串口。")
            return
        adc = self.latest_frame.raw_adc
        if adc < 1800 or adc > 3900:
            # 自然悬垂态: 利用重力铅垂线基准 +2280 映射至倒立顶位
            new_zr = (adc + 2280) % 4096
            tip_msg = f"检测到摆杆当前自然下垂 (ADC={adc})。\n利用地球重力铅垂线基准:\n{adc} + 2280 = {new_zr}\n是否立即将 {new_zr} 设为新零位基准？"
        else:
            # 已扶直或在倒立区: 直接对齐
            new_zr = adc
            tip_msg = f"检测到摆杆已处于直立区 (ADC={adc})。\n是否直接将当前采样值 {new_zr} 设为绝对倒立零位？"
        ans = messagebox.askyesno("零位对齐确认", tip_msg)
        if ans:
            self.on_set_zero_direct(new_zr)

    def on_apply_params(self, silent=False):
        """发送 27 字节调参数据帧 (24 字节载荷) 与 6 字节零位数据帧"""
        if not self.engine.is_connected():
            if not silent:
                messagebox.showwarning("串口未连接", "串口尚未建立连接！\n请先在界面左上方选择端口并点击【🔌 连接板卡】。")
                self.set_status("⚠️ 串口未连接，参数未能注入板卡！")
            return
        p = self.current_params
        k4_min = p.get("K4_min", p.get("K4", -800))
        k4_max = p.get("K4_max", p.get("K4", -3200))
        ok_lqr = self.engine.send_params(p["K1"], p["K2"], p["K3"], k4_min, k4_max, p["KICK"])
        ok_zero = True
        if "ZERO" in p:
            ok_zero = self.engine.send_zero_offset(p["ZERO"])
        if ok_lqr and ok_zero:
            if not silent:
                zr_str = f" ZERO={p.get('ZERO', 3194)}" if "ZERO" in p else ""
                self.set_status(f"📤 参数已毫秒级原子注入 -> K1={p['K1']} K2={p['K2']} K3={p['K3']} K4_min={k4_min} K4_max={k4_max}{zr_str}")
        else:
            if not silent:
                self.set_status("⚠️ 参数发送失败，请检查串口连接！")

    def on_toggle_scope_pause(self):
        paused = self.scope.toggle_pause()
        self.btn_scope_pause.config(text="▶ 继续" if paused else "⏸️ 暂停")

    def on_clear_scope(self):
        self.scope.clear()

    # -------------------------------------------------------------------------
    # 评测与自动化
    # -------------------------------------------------------------------------
    # -------------------------------------------------------------------------
    # 评测与自动化
    # -------------------------------------------------------------------------
    def on_start_eval(self):
        if not self.engine.is_connected():
            messagebox.showwarning("提示", "请先连接串口后再进行评测！")
            return
        if self.evaluating:
            return

        try:
            sec = float(self.spin_eval_duration.get().strip())
        except ValueError:
            sec = 6.0

        self.evaluating = True
        self.eval_frames.clear()
        self.engine.start_eval_collection()
        self.btn_run_eval.config(state=tk.DISABLED)
        self.btn_apply_prescription.config(state=tk.DISABLED)
        self.eval_progress["value"] = 0
        self.lbl_eval_status.config(text=f"评测中 (0.0 / {sec:.1f}s)...")

        # 后台线程计时评测
        def eval_worker():
            t_start = time.time()
            t_end = t_start + sec
            # 若电机未开，自动合闸起摆
            if self.latest_frame and not self.latest_frame.motor_en:
                self.engine.send_cmd("1")
                time.sleep(1.0)

            while time.time() < t_end and self.evaluating:
                now = time.time()
                elapsed = now - t_start
                pct = min(100.0, (elapsed / sec) * 100.0)
                self.root.after(0, lambda p=pct, el=elapsed: self._update_eval_ui_progress(p, el, sec))
                time.sleep(0.05)

            # 评测到期自动急停刹车 (安全保护)
            self.engine.send_cmd("X")
            self.root.after(0, self._finish_evaluation)

        threading.Thread(target=eval_worker, daemon=True).start()

    def _update_eval_ui_progress(self, pct: float, elapsed: float, total: float):
        self.eval_progress["value"] = pct
        self.lbl_eval_status.config(text=f"评测中 ({elapsed:.1f} / {total:.1f}s)...")

    def _finish_evaluation(self):
        self.evaluating = False
        self.btn_run_eval.config(state=tk.NORMAL)
        self.eval_progress["value"] = 100
        self.lbl_eval_status.config(text="评测完成并自动动态刹停。")

        # 停止采集并获取帧 (全速率，绝无抽稀遗漏)
        frames = self.engine.stop_eval_collection()
        if not frames:
            frames = list(self.eval_frames)

        if not frames:
            messagebox.showwarning("无数据", "在设定的评测时长内未采集到有效遥测数据！")
            return

        self.latest_eval_points = frames

        # 调用深度诊断分析引擎
        if analyze_telemetry:
            eval_res = analyze_telemetry(frames, self.current_params)
        else:
            # 极简回退逻辑 (理论不触发)
            eval_res = {"status": "error", "message": "diagnostic_engine 模块未载入"}

        self.latest_eval_result = eval_res
        self._update_eval_diagnosis_ui(eval_res)

    def _update_eval_diagnosis_ui(self, eval_res: Dict[str, Any]):
        if not eval_res or eval_res.get("status") == "error":
            messagebox.showwarning("评测失败", eval_res.get("message", "评测数据解析异常"))
            return

        self.latest_eval_result = eval_res

        overall_score = eval_res.get("overall_score", 0.0)
        overall_status = eval_res.get("overall_status", "yellow")
        status_map = {
            "green": ("#10b981", "#d1fae5", "优秀 / 稳定自平衡"),
            "yellow": ("#f59e0b", "#fef3c7", "预警 / 需微调参数"),
            "red": ("#ef4444", "#fee2e2", "异常 / 存在性能瓶颈")
        }
        fg_col, bg_col, desc = status_map.get(overall_status, ("#64748b", "#f1f5f9", "就绪"))

        self.lbl_overall_score.config(
            text=f"★ 系统综合健康度评分: {overall_score:.1f} 分  [{desc}]",
            bg=bg_col, fg=fg_col
        )

        # 更新 5 大子系统卡片
        subs = eval_res.get("subsystems", {})
        for sid, widgets in self.sub_card_widgets.items():
            sub = subs.get(sid, {})
            score = sub.get("score", 0.0)
            st = sub.get("status", "yellow")
            s_fg, s_bg, s_desc = status_map.get(st, ("#64748b", "#f1f5f9", "未知"))

            widgets["score"].config(text=f"{score:.1f} 分", fg=s_fg)
            widgets["badge"].config(text=f"[{s_desc[:2]}]", fg=s_fg, bg=s_bg)

            # 根据不同子系统显示最关键指标
            m = sub.get("metrics", {})
            if sid == "swingup_catch":
                txt = f"耗时:{m.get('swing_duration_sec', '--')}s | 偏角:{m.get('min_abs_theta_deg', '--')}°"
            elif sid == "attitude_stiffness":
                txt = f"RMS:{m.get('th_rms_deg', '--')}° | 跨度:{m.get('th_span_deg', '--')}°"
            elif sid == "damping_chatter":
                txt = f"跳变:{m.get('pwm_diff_mean', '--')} | 换向:{m.get('sign_switch_rate_pct', '--')}%"
            elif sid == "arm_autorotation":
                txt = f"漂移:{m.get('omega_avg_deg_s', '--')}°/s | ZERO:{m.get('suggested_zero', '--')}"
            else:
                txt = f"裕量:{m.get('headroom_pct', '--')}% | 饱和:{m.get('pwm_sat_ratio_pct', '--')}%"
            widgets["metric"].config(text=txt)

        # 更新瓶颈归因剖析
        self.lbl_root_cause.config(text=eval_res.get("root_cause_summary", "无异常"))

        # 更新调参处方签表格
        for item in self.tree_prescription.get_children():
            self.tree_prescription.delete(item)

        pres = eval_res.get("prescription", [])
        if pres:
            for p in pres:
                pri = p.get("priority", "MEDIUM")
                delta_str = f"{p.get('delta', 0):+d}"
                self.tree_prescription.insert(
                    "", tk.END,
                    values=(
                        p.get("param"),
                        p.get("name"),
                        p.get("current"),
                        p.get("suggested"),
                        delta_str,
                        pri,
                        p.get("reason"),
                        p.get("expected_effect")
                    )
                )
            self.btn_apply_prescription.config(state=tk.NORMAL)
        else:
            self.tree_prescription.insert(
                "", tk.END,
                values=("ALL", "各项指标卓越", "--", "--", "0", "OPTIMAL", "各子系统指标健康", "无需调整参数")
            )
            self.btn_apply_prescription.config(state=tk.DISABLED)

    def on_toggle_log(self):
        if self.log_visible:
            self.log_container_frame.pack_forget()
            self.btn_toggle_log.config(text="▲ 展开原始串口流")
            self.log_visible = False
        else:
            self.log_container_frame.pack(side=tk.BOTTOM, fill=tk.X, pady=(2, 0))
            self.btn_toggle_log.config(text="▼ 折叠原始串口流")
            self.log_visible = True

    def on_apply_prescription(self):
        """一键采纳调参处方签：同步到界面控件并立即毫秒级原子下发至 FPGA"""
        if not hasattr(self, "latest_eval_result") or not self.latest_eval_result:
            return
        pres = self.latest_eval_result.get("prescription", [])
        if not pres:
            messagebox.showinfo("提示", "当前处方签中无需要调整的参数。")
            return

        updated_keys = []
        for p in pres:
            k = p.get("param")
            sug = p.get("suggested")
            if sug is None:
                continue
            sug = int(sug)
            self.current_params[k] = sug
            if hasattr(self, "param_controls") and k in self.param_controls:
                ctrl = self.param_controls[k]
                ctrl["var"].set(sug)
                ctrl["entry"].delete(0, tk.END)
                ctrl["entry"].insert(0, str(sug))
            if k == "ZERO" and self.engine.is_connected():
                self.engine.send_zero_offset(sug)
            updated_keys.append(f"{k}: {p.get('current')} -> {sug}")

        # 下发 24 字节 LQR 参数包
        if self.engine.is_connected():
            self.on_apply_params(show_msg=False)

        self.set_status(f"💡 成功采纳并下发处方参数: {', '.join(updated_keys)}")
        messagebox.showinfo(
            "处方参数已采纳",
            f"已成功将智能调参处方参数同步至界面并毫秒级下发至 FPGA 板卡:\n\n" + "\n".join(updated_keys) + "\n\n硬件参数已立即生效！"
        )

    def on_export_diagnostic_report(self):
        """导出自包含单文件交互式 HTML 诊断报告与 Markdown 报告"""
        if not hasattr(self, "latest_eval_result") or not self.latest_eval_result:
            messagebox.showinfo("提示", "请先点击【开始性能评测与深度诊断】获取评估结果后再导出报告。")
            return
        path = filedialog.asksaveasfilename(
            defaultextension=".html",
            filetypes=[("交互式 HTML 报告", "*.html")],
            title="导出闭环诊断分析报告"
        )
        if not path:
            return
        try:
            generate_html_report(self.latest_eval_result, path)
            md_path = os.path.splitext(path)[0] + ".md"
            generate_markdown_report(self.latest_eval_result, md_path)
            csv_path = os.path.splitext(path)[0] + "_telemetry.csv"
            export_telemetry_csv(self.latest_eval_result.get("points", []), csv_path)

            ans = messagebox.askyesno(
                "导出成功",
                f"诊断报告已生成:\n- HTML: {path}\n- Markdown: {md_path}\n- CSV: {csv_path}\n\n是否立即在默认浏览器中打开 HTML 报告？"
            )
            if ans:
                import webbrowser
                webbrowser.open(os.path.abspath(path))
        except Exception as ex:
            messagebox.showerror("导出失败", f"生成报告出错: {ex}")

    def on_export_csv(self):
        """导出全字段 12 列完整 1ms 硬件遥测 CSV"""
        frames = getattr(self, "latest_eval_points", None) or self.engine.get_recent_history()
        if not frames:
            messagebox.showinfo("提示", "当前暂无遥测历史数据可导出。")
            return
        path = filedialog.asksaveasfilename(
            defaultextension=".csv",
            filetypes=[("全字段 CSV 表格", "*.csv")],
            title="保存全字段遥测数据 (12列完整数据)"
        )
        if not path:
            return
        ok = export_telemetry_csv(frames, path)
        if ok:
            messagebox.showinfo("成功", f"全字段 12 列遥测数据已成功导出至:\n{path}\n共 {len(frames)} 帧。")
        else:
            messagebox.showerror("导出失败", "写入 CSV 失败！")

    def on_clear_log(self):
        self.raw_log_text.delete("1.0", tk.END)

    def on_run_auto_tune(self):
        """启动后台全自动闭环梯度寻优"""
        if not self.engine.is_connected():
            messagebox.showwarning("提示", "请先连接串口后再启动自动寻优！")
            return
        ans = messagebox.askyesno("自动寻优确认", "全自动闭环调参引擎将通过串口轮换微调 K1~K4 与起摆推力，\n并根据姿态抖动与静差打分定位最优参数。\n\n是否立即启动？(随时可按空格键急停)")
        if not ans:
            return

        def auto_tune_worker():
            self.set_status("🤖 正在后台运行全自动寻优...")
            tuner = HilSerialTuner(port=self.engine.port, baud=self.engine.baud)
            # 临时复用已经打开的端口 (或调用 CLI 脚本)
            cmd = [sys.executable, os.path.join(os.path.dirname(__file__), "hil_serial_tuner.py"), "--port", self.engine.port, "--auto"]
            # 先断开 GUI 的串口占用
            self.engine.disconnect()
            self.root.after(0, lambda: self.btn_connect.config(text="🔌 连接板卡"))
            try:
                proc = subprocess.run(cmd, capture_output=True, text=True, timeout=120)
                out = proc.stdout
                self.root.after(0, lambda: messagebox.showinfo("自动寻优完成", f"自动寻优输出报告:\n\n{out[-800:]}"))
            except Exception as e:
                self.root.after(0, lambda: messagebox.showerror("寻优异常", f"执行寻优失败: {e}"))
            finally:
                self.root.after(500, self.auto_detect_and_connect)

        threading.Thread(target=auto_tune_worker, daemon=True).start()

    def on_flash_to_fpga(self):
        """一键固化写回源码并重新烧录 FPGA"""
        zr_val = self.current_params.get("ZERO", 3194)
        k4_min = self.current_params.get("K4_min", self.current_params.get("K4", -800))
        k4_max = self.current_params.get("K4_max", self.current_params.get("K4", -3200))
        ans = messagebox.askyesno("固化烧录确认", f"准备将当前调参面板中的参数:\n\n"
                                               f"K1 = {self.current_params['K1']}\n"
                                               f"K2 = {self.current_params['K2']}\n"
                                               f"K3 = {self.current_params['K3']}\n"
                                               f"K4_min = {k4_min}\n"
                                               f"K4_max = {k4_max}\n"
                                               f"KICK = {self.current_params['KICK']}\n"
                                               f"ZERO = {zr_val} (零位基准)\n\n"
                                               f"自动写回 Verilog 源码并调用 Gowin EDA 进行综合与 SRAM 烧录？\n"
                                               f"(耗时约 50 秒)")
        if not ans:
            return

        def flash_worker():
            self.set_status("💾 正在自动更新源码并调用 Gowin EDA 综合与烧录...")
            cmd = [sys.executable, os.path.join(os.path.dirname(__file__), "hil_serial_tuner.py"),
                   "--set", str(self.current_params["K1"]), str(self.current_params["K2"]),
                   str(self.current_params["K3"]), str(k4_min), str(k4_max), str(self.current_params["KICK"]),
                   "--zero-offset", str(zr_val),
                   "--flash"]
            try:
                proc = subprocess.run(cmd, capture_output=True, text=True, timeout=180)
                if proc.returncode == 0:
                    self.root.after(0, lambda: messagebox.showinfo("固化烧录成功", "★ 参数已成功写回 Verilog 并烧录到 FPGA 板卡！"))
                else:
                    self.root.after(0, lambda: messagebox.showerror("烧录失败", f"构建或烧录输出:\n{proc.stderr}\n{proc.stdout}"))
            except Exception as e:
                self.root.after(0, lambda: messagebox.showerror("执行错误", f"调用构建异常: {e}"))
            finally:
                self.set_status("就绪。")

        threading.Thread(target=flash_worker, daemon=True).start()

    # -------------------------------------------------------------------------
    # 主界面定时刷新循环 (约 30 FPS)
    # -------------------------------------------------------------------------
    def _gui_update_loop(self):
        # 1. 消费 RX 队列中的全部帧
        last_frame = None
        n_frames = 0
        while True:
            try:
                item = self.rx_queue.get_nowait()
                if isinstance(item, tuple) and len(item) == 2 and item[0] == "PARAMS_QUERY_ECHO":
                    self._on_hardware_params_received(item[1])
                    continue
                f: ParsedFrame = item
                last_frame = f
                n_frames += 1
                self.scope.add_point(f.theta_deg, f.alpha_deg, f.pwm_duty, f.timestamp)
                if self.evaluating:
                    self.eval_frames.append(f)
            except queue.Empty:
                break

        # 2. 消费原始串口日志行
        log_lines = []
        while True:
            try:
                ts, line = self.raw_log_queue.get_nowait()
                log_lines.append(f"[{time.strftime('%H:%M:%S', time.localtime(ts))}] {line}\n")
            except queue.Empty:
                break

        if log_lines:
            self.raw_log_text.insert(tk.END, "".join(log_lines))
            # 保持文本长度在 2000 行以内
            line_cnt = int(self.raw_log_text.index('end-1c').split('.')[0])
            if line_cnt > 2000:
                self.raw_log_text.delete("1.0", f"{line_cnt - 1500}.0")
            if self.chk_auto_scroll.get():
                self.raw_log_text.see(tk.END)

        # 3. 更新仪表与徽章
        if last_frame:
            self.latest_frame = last_frame
            self._update_telemetry_ui(last_frame)

        # 4. 重绘示波器
        if n_frames > 0:
            self.scope.redraw()

        self.root.after(35, self._gui_update_loop)

    def on_query_hardware_params(self):
        """发送 'P' 触发 FPGA 硬件参数查询回显"""
        if not self.engine.is_connected():
            messagebox.showwarning("提示", "请先连接串口后再查询硬件参数！")
            return
        ok = self.engine.send_cmd('P')
        if ok:
            self.set_status("📡 已发送 'P' 查询指令，正在从 FPGA 物理寄存器回读参数...")
        else:
            messagebox.showerror("失败", "发送查询指令失败，请检查串口连接！")

    def _on_hardware_params_received(self, params: Dict[str, int]):
        """从 FPGA 硬件寄存器成功读取当前生效参数回显"""
        for k, v in params.items():
            self.current_params[k] = v
            if hasattr(self, "param_controls") and k in self.param_controls:
                ctrl = self.param_controls[k]
                ctrl["var"].set(v)
                ctrl["entry"].delete(0, tk.END)
                ctrl["entry"].insert(0, str(v))
        k1 = params.get("K1", "--")
        k2 = params.get("K2", "--")
        k3 = params.get("K3", "--")
        zr = params.get("ZERO", "--")
        self.set_status(f"✅ 成功从 FPGA 芯片读取硬件生效参数: K1={k1}, K2={k2}, K3={k3}, ZERO={zr}")

    def _update_telemetry_ui(self, f: ParsedFrame):
        # 状态机映射
        state_map = {
            0: ("待机挂起 (HANG)", "#64748b", "white"),
            1: ("起摆冲顶 (SWING)", "#f59e0b", "black"),
            2: ("倒立自平衡 (BAL)", "#10b981", "white"),
            3: ("软限位保护 (PROT)", "#ef4444", "white")
        }
        text, bg, fg = state_map.get(f.state, (f"状态 {f.state}", "#64748b", "white"))
        self.lbl_badge_fsm.config(text=f"[{text}]", bg=bg, fg=fg)

        # 电机状态
        if f.motor_en:
            self.lbl_badge_motor.config(text="[电机: 运行中]", bg="#10b981", fg="white")
        else:
            self.lbl_badge_motor.config(text="[电机: 已急停]", bg="#ef4444", fg="white")

        # 零位标定
        if f.calib_done:
            self.lbl_badge_calib.config(text=f"[零位: 已标定({f.zero_offset})]", bg="#0284c7", fg="white")
        else:
            self.lbl_badge_calib.config(text="[零位: 未标定]", bg="#f59e0b", fg="black")

        # 限位错误
        if f.soft_limit:
            self.lbl_badge_limit.config(text="[限位: 触发报警!]", bg="#ef4444", fg="white")
        else:
            self.lbl_badge_limit.config(text="[限位: 正常]", bg="#10b981", fg="white")

        # 仪表文字
        self.lbl_val_theta.config(text=f"摆杆偏角: {f.theta_deg:+04d}°")
        self.lbl_val_alpha.config(text=f"转臂偏角: {f.alpha_deg:+04d}°")
        self.lbl_val_pwm.config(text=f"电机 PWM: {f.pwm_duty:+05d}")
        self.lbl_val_adc.config(text=f"ADC采样: {f.raw_adc} (零位: {f.zero_offset})")
        self.lbl_val_pulse.config(text=f"编码器脉冲: {f.pulse_cnt:+06d}")
        self.lbl_val_fsm_text.config(text=f"状态机: {text}")

        if f.pk1 is not None and f.pk2 is not None and f.pk3 is not None and f.pk4 is not None:
            self.lbl_val_lqr_terms.config(
                text=f"LQR实测力矩分量: PK1(倾角刚度)={f.pk1:+05d}  PK2(速度阻尼)={f.pk2:+05d}  PK3(转臂位置)={f.pk3:+05d}  PK4(转臂阻尼)={f.pk4:+05d}"
            )
        else:
            self.lbl_val_lqr_terms.config(text="LQR各状态控制分量: 正在等待硬件扩展帧...")


# =============================================================================
# 5. 主程序入口
# =============================================================================
def main():
    root = tk.Tk()
    app = FurutaTunerApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
