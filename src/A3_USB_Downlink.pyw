#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
A3 H7 上位机（双击运行）

传输：USB CDC 或 ETH TCP 5001（载荷相同）。H7 地址由 DHCP 分配，ETH 模式点「扫描」在本机网段查找 5001。OTA 仅 USB（Boot 无以太网）。

当前：下行控制 + 自研单点 + 自研遥测 + 16/20mm 状态 + 五指触觉 + H7 本机 OTA + G431 电机 CAN IAP。

OTA 进 Boot（APP）：先发 AA55 FUN=0xF0 进入 OTA 会话，再 [len u16][cmd=0x01][55 AA 55 AA]。
升级前若正在批量下行，先停止。查询结束后 ABORT 退出会话，才能再发 0x20。

平时只解析 AA55 下行；OTA 会话中只解析长度前缀，不再进 0x20。

下行协议（与 tsensei_app_usb_downlink.c 一致）：
  AA 55 | len u16 LE=100 | DEV=3 | FUN=0x20 | payload 100B | CRC16(Modbus)

上行遥测（与 tsensei_app_canfd_uplink.c / A3_CANFD_上行协议.md 一致）：
  AA 55 | len u16 LE=484 | DEV=3 | FUN=0x02 | seq/mit_mask/tick/rx_mask + 18×24B + 2×20B MIT | CRC16
  每槽 24B：5×float32 + grav_iq_mA int16 + mcu_temp_centi int16（0x7FFF=无效）
  末 40B：CAN3 16/20mm 状态 0x706/0x70A 原样；mit_mask bit0/1
  AA 55 | len u16 LE=8   | DEV=3 | FUN=0x03 | seq + NTC_C/B + VIN24 | CRC16，2s

payload：
  seq u8
  self_pos[18] float32 LE   自研 → CAN 0x211
                            旋转槽 deg：CAN1/2 M7..M8
                            直线槽 mm ：CAN1/2 M1..M6、CAN3 M1..M2
  mit[2]  外置 16/20mm MIT 两台均为旋转：deg / rpm / A → 0x505 / 0x509
          界面为输出轴；USB 为电机端（×50 / ÷50，减速比 1:50）
  reserved[3]

整包 108 B。不要与 OTA（len 前缀）混在同一条流上发。

自研单点（立刻转 CAN，IAP 忙时 H7 丢弃）：
  0x21 → 0x221 使能/断电（drv=1/2/3=DRV1/DRV2/全部；node=0xFF 本总线，bus=node=0xFF 全手；
          本总线直线/旋转由上位机按类型逐台发）
  0x22 → 0x222 机械回零（当前电机，或本总线直线/旋转由上位机逐台发；H7 仍单台转发）
  0x23 → 0x223 位置 PID；0x24 → 0x224 电流 PID
  0x25 → 0x225 开环往复（仅单台；cmd=1 开始 / 2 停止）

电机 IAP（APP 内，不要进 0xF0）：
  0x40 begin bus+node → H7 发 BOOT/IAP，0x48 带回 HSW slot
  0x41 offset+chunk 灌对应 _A.bin / _B.bin
  0x42 size+crc32 后 H7 走 CAN 擦写；0x43 中止；0x48 进度

依赖: pip install pyserial（仅 USB；ETH 用标准库 socket）
"""

from __future__ import annotations

from a3_hold_experiment import decode_hold

import ctypes
import importlib.util
import ipaddress
import json
import math
import os
import queue
import re
import socket
import struct
import subprocess
import sys
import threading
import time
import zlib
from datetime import datetime
from collections import deque
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk
from typing import Optional, Union

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None
    list_ports = None

def _bundle_dir() -> Path:
    """源码运行用脚本目录；PyInstaller 单文件把附加文件解到 _MEIPASS。"""
    if getattr(sys, "frozen", False):
        meipass = getattr(sys, "_MEIPASS", None)
        if meipass:
            return Path(meipass)
        return Path(sys.executable).resolve().parent
    return Path(__file__).resolve().parent


APP_DIR = _bundle_dir()
_OTA_PATH = APP_DIR / "H7_USB_OTA.pyw"
DOWNLINK_INITIAL_CONFIG_PATH = (
    Path(sys.executable).resolve().parent.parent if getattr(sys, "frozen", False) else APP_DIR.parent
) / "config" / "downlink_initial_config.json"


def _load_ota_module():
    if not _OTA_PATH.is_file():
        raise FileNotFoundError(f"缺少 OTA 模块: {_OTA_PATH}")
    spec = importlib.util.spec_from_file_location("h7_usb_ota", _OTA_PATH)
    if spec is None or spec.loader is None:
        raise RuntimeError("无法加载 H7_USB_OTA.pyw")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


_ota_mod = _load_ota_module()
UsbOtaClient = _ota_mod.UsbOtaClient
run_upgrade = _ota_mod.run_upgrade
format_partition_info = _ota_mod.format_partition_info
OtaAbortedError = _ota_mod.OtaAbortedError
DEFAULT_FW_A = _ota_mod.DEFAULT_FW_A
DEFAULT_FW_B = _ota_mod.DEFAULT_FW_B

SELF_MOTOR_NUM = 18
MIT_MOTOR_NUM = 2
DEV_TELEM = 3
FUN_HAND_TELEM = 0x02
FUN_BOARD_TELEM = 0x03
FUN_TOUCH_DATA = 0x04
FUN_TOUCH_ACK = 0x05
FUN_PROTECT = 0x06
PROTECT_STALE_S = 5.0
FUN_TOUCH_CMD = 0x30
FUN_HAND_POS_BATCH = 0x20
FUN_SELF_PWR = 0x21
FUN_SELF_HOMING = 0x22
FUN_SELF_POS_PID = 0x23
FUN_SELF_CUR_PID = 0x24
FUN_SELF_OPEN_SPIN = 0x25
FUN_MOTOR_IAP_BEGIN = 0x40
FUN_MOTOR_IAP_DATA = 0x41
FUN_MOTOR_IAP_GO = 0x42
FUN_MOTOR_IAP_ABORT = 0x43
FUN_MOTOR_IAP_STATUS = 0x48
IAP_STATUS = struct.Struct("<BBBBBBHII")
IAP_STATUS_LEN = 16
IAP_MAX_SIZE = 0xD800  # 54 KiB; matches the paired H7 IAP receive buffer.
IAP_CHUNK = 240
IAP_PH_IDLE = 0
IAP_PH_BOOT = 1
IAP_PH_WAIT_IMG = 2
IAP_PH_RD = 3
IAP_PH_DATA = 4
IAP_PH_OK = 5
IAP_PH_ERR = 6
IAP_PHASE_NAME = {
    IAP_PH_IDLE: "空闲",
    IAP_PH_BOOT: "BOOT",
    IAP_PH_WAIT_IMG: "等待镜像",
    IAP_PH_RD: "擦写就绪",
    IAP_PH_DATA: "CAN 写入",
    IAP_PH_OK: "完成",
    IAP_PH_ERR: "失败",
}
IAP_ERR_NAME = {
    0x06: "超时/无 ACK",
    0x07: "镜像 CRC 或向量非法（请确认 A/B 与 HSW 槽一致）",
    0x0F: "已中止",
}
HAND_BATCH_PAYLOAD_LEN = 100
HAND_BATCH_WIRE_LEN = 108
HAND_TELEM_HDR_LEN = 12
HAND_TELEM_SLOT_BYTES = 24
HAND_TELEM_SELF_LEN = HAND_TELEM_HDR_LEN + SELF_MOTOR_NUM * HAND_TELEM_SLOT_BYTES  # 444
HAND_TELEM_PAYLOAD_LEN = HAND_TELEM_SELF_LEN + MIT_MOTOR_NUM * 20  # 484
HAND_TELEM_WIRE_LEN = HAND_TELEM_PAYLOAD_LEN + 8
HAND_TELEM_HDR = struct.Struct("<HHII")  # seq, mit_mask, tick_ms, rx_mask
SELF_TELEM_SLOT = struct.Struct("<5f2h")  # 5×float + grav_iq_mA + mcu_temp_centi
MCU_TEMP_INVALID = 0x7FFF
BOARD_TELEM_PAYLOAD_LEN = 8
BOARD_TELEM_WIRE_LEN = BOARD_TELEM_PAYLOAD_LEN + 8
BOARD_TELEM = struct.Struct("<HhhH")  # seq, ntc_c, ntc_b, vin24_mV
BOARD_TEMP_INVALID = 0x7FFF
BOARD_VIN_INVALID = 0xFFFF
BOARD_TELEM_STALE_S = 4.0  # 0x03 周期 2s，超时门限略大于 2 拍
MIT_STATUS_BYTES = 20
MIT_POS_COUNTS = 2097152.0
MIT_GEAR_RATIO = 50.0  # 输出轴 1 圈 = 电机端 50 圈；界面用输出轴，USB/CAN 仍是电机端
MIT_STATE_NAME = ("初始化", "电流校准", "编码器校准", "停止", "运行", "错误")
MIT_CALIB_NAME = ("空闲", "校准中", "完成", "错误")
MIT_MODE_NAME = {0x00: "MIT", 0x01: "速度", 0x02: "位置"}
MIT_TYPE_NAME = {0x01: "30mm", 0x02: "25mm", 0x03: "20mm", 0x04: "16mm"}
MIT_FAULT_BITS = (
    (0, "驱动"),
    (1, "过压"),
    (2, "欠压"),
    (3, "过流"),
    (4, "编码器"),
)
assert SELF_TELEM_SLOT.size == HAND_TELEM_SLOT_BYTES
assert BOARD_TELEM.size == BOARD_TELEM_PAYLOAD_LEN
assert HAND_TELEM_SELF_LEN == 444
assert HAND_TELEM_PAYLOAD_LEN == 484
ST_CDC_VID = 0x0483
ST_CDC_PID = 0x5740
ETH_DEFAULT_IP = ""
ETH_DEFAULT_PORT = 5001
ETH_SCAN_TIMEOUT_S = 0.3
ETH_SCAN_WORKERS = 48
ETH_CONNECT_TIMEOUT_S = 8.0
ETH_RECV_TIMEOUT_S = 0.05
ETH_SEND_TIMEOUT_S = 0.004  # 一帧发不出去就跳过，不堵 500Hz
ETH_TX_TIMEOUT_ABORT = 0  # 0=写超时不拆链，只记 fail
LINK_WRITE_TIMEOUT_S = 1.0
LINK_WATCH_MS = 500
LINK_WATCH_MISS = 2  # 连续 miss 后判定掉线，避开 USB 复位瞬间抖动


def _local_ipv4_prefixes() -> list[tuple[str, int]]:
    """本机已启用的 IPv4 与前缀长度。无 DHCP 服务器时扫不到。"""
    found: list[tuple[str, int]] = []
    if sys.platform == "win32":
        flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
        try:
            raw = subprocess.check_output(["ipconfig"], creationflags=flags)
        except OSError:
            raw = b""
        text = raw.decode("gbk", errors="replace")
        pairs = re.findall(
            r"IPv4[^\n:]*:\s*(\d+\.\d+\.\d+\.\d+)\s*"
            r"(?:子网掩码|Subnet Mask)[^\n:]*:\s*(\d+\.\d+\.\d+\.\d+)",
            text,
            flags=re.IGNORECASE,
        )
        for ip_s, mask_s in pairs:
            try:
                prefix = ipaddress.IPv4Network(f"{ip_s}/{mask_s}", strict=False).prefixlen
            except ValueError:
                continue
            found.append((ip_s, prefix))
        if found:
            return found
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            found.append((info[4][0], 24))
    except OSError:
        pass
    return found


def scan_eth_hosts(port: int = ETH_DEFAULT_PORT) -> list[str]:
    """在本机各网卡所在网段探测 TCP port。前缀宽于 /24 时只扫该地址所在的 /24。"""
    targets: list[str] = []
    seen: set[tuple[str, int]] = set()
    for ip_s, prefix in _local_ipv4_prefixes():
        try:
            addr = ipaddress.IPv4Address(ip_s)
        except ValueError:
            continue
        if addr.is_loopback or addr.is_link_local:
            continue
        use = prefix if prefix >= 24 else 24
        if use > 30:
            continue
        try:
            net = ipaddress.IPv4Network(f"{ip_s}/{use}", strict=False)
        except ValueError:
            continue
        key = (str(net.network_address), use)
        if key in seen:
            continue
        seen.add(key)
        hosts = [str(h) for h in net.hosts() if h != addr]
        if not hosts or len(hosts) > 512:
            continue
        targets.extend(hosts)

    found: list[str] = []
    lock = threading.Lock()

    def probe(host: str) -> None:
        try:
            sock = socket.create_connection((host, port), timeout=ETH_SCAN_TIMEOUT_S)
        except OSError:
            return
        sock.close()
        with lock:
            found.append(host)

    for i in range(0, len(targets), ETH_SCAN_WORKERS):
        batch = targets[i : i + ETH_SCAN_WORKERS]
        threads = [threading.Thread(target=probe, args=(h,), daemon=True) for h in batch]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
    found.sort(key=lambda s: tuple(int(p) for p in s.split(".")))
    return found

# 自研旋转：CAN1/2 仅 M7..M8。CAN3 自研两台均为直线。
SELF_ANGLE_SLOTS = frozenset({6, 7, 14, 15})

BG = "#EEF2F6"
CARD = "#FFFFFF"
INK = "#1F2933"
MUTED = "#6B7280"
ACCENT = "#2563EB"
OK = "#059669"
BAD = "#DC2626"
HEADER = "#0F172A"
TELEM_HEAD_BG = "#1E293B"
TELEM_HEAD_FG = "#F1F5F9"
TELEM_ROW_EVEN = "#FFFFFF"
TELEM_ROW_ODD = "#F1F5F9"
TELEM_ONLINE_FG = "#16A34A"
TELEM_STALE_FG = "#64748B"
TELEM_WAIT_FG = "#94A3B8"
TELEM_FONT = ("Segoe UI", 10)
TELEM_FONT_BOLD = ("Segoe UI", 10, "bold")
TELEM_FONT_HEAD = ("Segoe UI", 9, "bold")
TELEM_SEL_BG = "#DBEAFE"
CHIP = "#F1F5F9"
CHIP_NTC = "#F59E0B"
CHIP_VIN = "#2563EB"
BOARD_STATE_STYLE = {
    "wait": ("等待", "#E2E8F0", TELEM_WAIT_FG, "#94A3B8"),
    "online": ("在线", "#DCFCE7", "#15803D", "#16A34A"),
    "stale": ("超时", "#FEF3C7", "#B45309", "#D97706"),
}


def self_slot_unit(slot: int) -> str:
    return "deg" if slot in SELF_ANGLE_SLOTS else "mm"


def self_slot_kind(slot: int) -> str:
    return "旋转" if slot in SELF_ANGLE_SLOTS else "直线"


def self_slot_bus_name(slot: int) -> str:
    if slot < 8:
        return "CAN1"
    if slot < 16:
        return "CAN2"
    return "CAN3"


def self_slot_local_id(slot: int) -> int:
    if slot < 8:
        return slot + 1
    if slot < 16:
        return slot - 7
    return slot - 15


def slot_to_bus_node(slot: int) -> tuple[int, int]:
    """USB 槽 #00..#17 → (bus 0/1/2, 二进制 node_id)。node 不是 ASCII。"""
    if 0 <= slot <= 7:
        return 0, slot + 1
    if 8 <= slot <= 15:
        return 1, slot - 7
    if slot == 16:
        return 2, 1
    if slot == 17:
        return 2, 2
    raise ValueError(f"无效槽 #{slot}")


def bus_kind_nodes(bus: int, rotary: bool) -> tuple[int, ...]:
    """本总线指定类型的 USB 逻辑 node。
    CAN1/2：直线 1–6、旋转 7–8；CAN3：自研两台均为直线。"""
    if bus <= 1:
        return (7, 8) if rotary else (1, 2, 3, 4, 5, 6)
    if bus == 2:
        return () if rotary else (1, 2)
    return ()


SP_SCOPE_CUR = "当前电机"
SP_SCOPE_BUS = "本总线全部"
SP_SCOPE_BUS_LIN = "本总线直线电机"
SP_SCOPE_BUS_ROT = "本总线旋转电机"
SP_SCOPE_HAND = "全手 18 台"
SP_SCOPE_VALUES = (
    SP_SCOPE_CUR,
    SP_SCOPE_BUS,
    SP_SCOPE_BUS_LIN,
    SP_SCOPE_BUS_ROT,
    SP_SCOPE_HAND,
)


def iap_motor_label(slot: int) -> str:
    return (
        f"#{slot:02d}  {self_slot_bus_name(slot)} M{self_slot_local_id(slot)}  "
        f"{self_slot_kind(slot)}"
    )


def pack_aa55(fun: int, payload: bytes = b"") -> bytes:
    plen = len(payload)
    hdr = bytes([0xAA, 0x55]) + struct.pack("<HBB", plen, DEV_TELEM, fun)
    body = hdr + payload
    return body + struct.pack("<H", crc16_modbus(body))


PWR_DRV_LABELS = (("DRV1", 0x01), ("DRV2", 0x02), ("全部", 0x03))


def pack_self_pwr(bus: int, node: int, cmd: int, drv: int = 0x03) -> bytes:
    """0x21 使能/断电。drv: 1=DRV1 2=DRV2 3=全部。"""
    return pack_aa55(FUN_SELF_PWR, bytes((bus & 0xFF, node & 0xFF, cmd & 0xFF, drv & 0xFF)))


def pack_self_homing(bus: int, node: int, cmd: int, iq_seek: float) -> bytes:
    """0x22 回零。iq_seek 为 Iq 码值（float32），不是安培。"""
    return pack_aa55(FUN_SELF_HOMING, struct.pack("<BBBB f 4x", bus, node, cmd, 0, iq_seek))


def pack_self_pos_pid(bus: int, node: int, kp: float, ki: float, kd: float) -> bytes:
    return pack_aa55(FUN_SELF_POS_PID, struct.pack("<BBBB 3f", bus, node, 0, 0, kp, ki, kd))


def pack_self_cur_pid(
    bus: int,
    node: int,
    id_kp: float,
    id_ki: float,
    id_kd: float,
    iq_kp: float,
    iq_ki: float,
    iq_kd: float,
) -> bytes:
    return pack_aa55(
        FUN_SELF_CUR_PID,
        struct.pack("<BBBB 6f", bus, node, 0, 0, id_kp, id_ki, id_kd, iq_kp, iq_ki, iq_kd),
    )


def pack_self_open_spin(bus: int, node: int, cmd: int, freq_hz: float, half_s: float) -> bytes:
    """0x25 开环往复。cmd: 1=开始 2=停止。"""
    return pack_aa55(
        FUN_SELF_OPEN_SPIN,
        struct.pack("<BBBB 2f", bus, node, cmd, 0, freq_hz, half_s),
    )


TOUCH_FINGER_NUM = 5
TOUCH_THUMB_SRC = 4
TOUCH_PALM_SRC = 5
TOUCH_SLOT_NUM = 6
TOUCH_SRC_ALL = 0xFF
TOUCH_CMD_INFO = 0x02
TOUCH_CMD_MODE = 0x11
TOUCH_CMD_FREQ = 0x14
TOUCH_CMD_ADC = 0x20
TOUCH_CMD_FORCE = 0x21
TOUCH_CMD_COMBINED = 0x22
TOUCH_CMD_MULTI = 0x25
TOUCH_STALE_S = 1.0
TOUCH_FINGER_NAME = (
    "手指1 · CAN1",
    "手指2 · CAN1",
    "手指3 · CAN2",
    "手指4 · CAN2",
    "拇指 · CAN3",
)
TOUCH_PALM_NAME = "手掌 · UART"
TOUCH_SLOT_NAME = TOUCH_FINGER_NAME + (TOUCH_PALM_NAME,)
TOUCH_PART_NAME = ("指尖", "指腹", "指根")
# 协议槽：0指尖 1指腹 2指根。拇指无指腹。手掌单阵列。
TOUCH_PART_SLOTS = (
    (0, 1, 2),
    (0, 1, 2),
    (0, 1, 2),
    (0, 1, 2),
    (0, 2),
    (0,),
)
TOUCH_MODE_NAME = {0: "ADC", 1: "法向力", 2: "法向+切向"}
TOUCH_CMD_NAME = {
    TOUCH_CMD_ADC: "ADC",
    TOUCH_CMD_FORCE: "法向力",
    TOUCH_CMD_COMBINED: "联合",
    TOUCH_CMD_MULTI: "三部位",
}
TOUCH_ACK_NAME = {0: "成功", 1: "失败", 2: "超时", 3: "未知 src"}
INVALID_U16 = 0xFFFF
TOUCH_CURVE_S = 8.0
TOUCH_CURVE_MAXN = 1600
TOUCH_HEAT_PX = 72
TOUCH_HEAT_PALM_PX = 140
TOUCH_PART_COLOR = ("#F97316", "#22C55E", "#38BDF8")


def pack_touch_cmd(src: int, cmd: int, data: bytes = b"") -> bytes:
    return pack_aa55(
        FUN_TOUCH_CMD,
        bytes((src & 0xFF, cmd & 0xFF)) + struct.pack("<H", len(data)) + data,
    )


def _u16_le(buf: bytes, off: int) -> int:
    return int.from_bytes(buf[off : off + 2], "little")


def _matrix_fn_stats(raw: bytes, n: int, stride: int) -> tuple[int, float, float, list[Optional[float]]]:
    """解析矩阵第一分量（ADC/Fn）。返回有效点数、均值、最大、逐点列表（无效为 None）。"""
    vals: list[Optional[float]] = []
    s = 0.0
    mx = 0.0
    ok = 0
    need = n * stride
    if n <= 0 or len(raw) < need:
        return 0, 0.0, 0.0, vals
    for i in range(n):
        v = _u16_le(raw, i * stride)
        if v == INVALID_U16:
            vals.append(None)
            continue
        fv = float(v)
        vals.append(fv)
        s += fv
        if fv > mx:
            mx = fv
        ok += 1
    mean = (s / ok) if ok else 0.0
    return ok, mean, mx, vals


def parse_touch_data(cmd: int, data: bytes) -> dict:
    if cmd == TOUCH_CMD_MULTI:
        if len(data) < 8:
            return {}
        ts = int.from_bytes(data[0:4], "little")
        mode = data[4]
        seq = _u16_le(data, 5)
        flags = data[7]
        stride = 6 if mode == 2 else 2
        off = 8
        parts = []
        for i in range(3):
            if off + 2 > len(data):
                parts.append({"valid": False, "rows": 0, "cols": 0, "ok": 0, "mean": 0.0, "mx": 0.0, "vals": []})
                continue
            rows = data[off]
            cols = data[off + 1]
            off += 2
            n = int(rows) * int(cols)
            nbytes = n * stride
            mat = data[off : off + nbytes]
            off += len(mat)
            ok, mean, mx, vals = _matrix_fn_stats(mat, n, stride)
            parts.append(
                {
                    "valid": ((flags >> i) & 1) != 0,
                    "rows": rows,
                    "cols": cols,
                    "ok": ok,
                    "mean": mean,
                    "mx": mx,
                    "vals": vals,
                }
            )
        return {"kind": "multi", "ts": ts, "mode": mode, "seq": seq, "flags": flags, "parts": parts}
    if cmd in (TOUCH_CMD_ADC, TOUCH_CMD_FORCE, TOUCH_CMD_COMBINED):
        if len(data) < 8:
            return {}
        ts = int.from_bytes(data[0:4], "little")
        rows = data[4]
        cols = data[5]
        seq = _u16_le(data, 6)
        stride = 6 if cmd == TOUCH_CMD_COMBINED else 2
        n = int(rows) * int(cols)
        ok, mean, mx, vals = _matrix_fn_stats(data[8:], n, stride)
        return {
            "kind": "single",
            "ts": ts,
            "mode": 0 if cmd == TOUCH_CMD_ADC else (1 if cmd == TOUCH_CMD_FORCE else 2),
            "seq": seq,
            "rows": rows,
            "cols": cols,
            "ok": ok,
            "mean": mean,
            "mx": mx,
            "vals": vals,
        }
    return {}


def iap_err_text(err: int) -> str:
    if err == 0:
        return ""
    return IAP_ERR_NAME.get(err, f"err=0x{err:02X}")


def sine_scale(t: float, period_s: float, cyclic: bool) -> tuple[float, float]:
    """半余弦位置系数：0→1 两端速度为 0。返回 (s, 归一化后的 t)。"""
    if period_s < 0.05:
        period_s = 0.05
    if t < 0.0:
        t = 0.0
    if cyclic:
        t = t % period_s
        s = 0.5 * (1.0 - math.cos(2.0 * math.pi * t / period_s))
        return s, t
    if t >= period_s:
        return 1.0, period_s
    s = 0.5 * (1.0 - math.cos(math.pi * t / period_s))
    return s, t


class DownlinkPositionSine:
    """Position-only interpolation for the downlink page, in its displayed units.

    A one-way move uses a half cosine in position (a positive half sine in
    velocity). Full reciprocation uses a cosine between feedback start and goal.
    Default peak command limits: linear 10 mm/s; rotary 10 deg/s, including MIT output.
    """

    def __init__(self, start, target, minimum_s=2.0, cyclic=False,
                 linear_speed_mm_s=10.0, rotary_speed_deg_s=10.0):
        self.start, self.target = tuple(start), tuple(target)
        if len(self.start) != 20 or len(self.target) != 20:
            raise ValueError("下行位置必须包含 18 个自研槽和 2 个 MIT 输出轴")
        if not all(math.isfinite(p) for p in self.start + self.target) or not math.isfinite(minimum_s):
            raise ValueError("下行位置及运动时间必须为有限数字")
        if not all(math.isfinite(v) and v > 0 for v in (linear_speed_mm_s, rotary_speed_deg_s)):
            raise ValueError("直线和旋转峰值速度上限必须为大于零的有限数字")
        self.linear_speed_mm_s, self.rotary_speed_deg_s = linear_speed_mm_s, rotary_speed_deg_s
        self.peak_speeds = tuple(rotary_speed_deg_s if i in (6, 7, 14, 15, 18, 19)
                                 else linear_speed_mm_s for i in range(20))
        self.cyclic = bool(cyclic)
        factor = math.pi if self.cyclic else math.pi / 2
        self.duration = max(0.05, minimum_s,
            *(factor * abs(b - a) / speed for a, b, speed in zip(self.start, self.target, self.peak_speeds)))

    def sample(self, elapsed):
        scale, phase = sine_scale(elapsed, self.duration, self.cyclic)
        positions = tuple(a + (b - a) * scale for a, b in zip(self.start, self.target))
        return positions, phase, not self.cyclic and phase >= self.duration


def validate_downlink_initial_config(document):
    """Validate the whole file before changing any widget or starting any move."""
    if not isinstance(document, dict) or document.get("schema") != "a3_downlink_initial_v1":
        raise ValueError("启动配置格式不匹配")
    result = {"schema": "a3_downlink_initial_v1"}
    for key, label in (("linear_peak_mm_s", "直线速度"), ("rotary_peak_deg_s", "旋转速度"),
                       ("minimum_move_s", "运动时间")):
        value = float(document[key])
        if isinstance(document[key], bool) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"{label}必须为大于零的有限数字")
        result[key] = value
    rate = float(document["rate_hz"])
    if isinstance(document["rate_hz"], bool) or not math.isfinite(rate) or rate not in (10, 50, 100, 200, 500, 1000):
        raise ValueError("发送频率须选择 10 / 50 / 100 / 200 / 500 / 1000 Hz")
    result["rate_hz"] = int(rate)
    for key, choices in (("wave", ("保持", "正弦")), ("sine_mode", ("单次", "循环往复"))):
        if document[key] not in choices:
            raise ValueError("波形或运动模式无效")
        result[key] = document[key]
    for key, length in (("self_pos", 18), ("mit_position_output_deg", 2),
                        ("mit_velocity_output_rpm", 2), ("mit_iq_a", 2)):
        raw = document[key]
        if not isinstance(raw, (list, tuple)) or len(raw) != length:
            raise ValueError(f"{key} 必须包含 {length} 项")
        values = [float(v) for v in raw]
        if any(isinstance(v, bool) for v in raw) or not all(math.isfinite(v) for v in values):
            raise ValueError(f"{key} 包含无效数字")
        result[key] = values
    return result


def _crc16_modbus_table() -> tuple[int, ...]:
    tab = []
    for i in range(256):
        crc = i
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
        tab.append(crc)
    return tuple(tab)


CRC16_MODBUS_TAB = _crc16_modbus_table()
HAND_BATCH_HDR = bytes([0xAA, 0x55]) + struct.pack(
    "<HBB", HAND_BATCH_PAYLOAD_LEN, DEV_TELEM, FUN_HAND_POS_BATCH
)


def crc16_modbus(data: bytes | bytearray | memoryview) -> int:
    """Modbus CRC16，初值 0xFFFF，与 H7 tsensei_app_usb_crc16_modbus 一致。"""
    crc = 0xFFFF
    tab = CRC16_MODBUS_TAB
    for b in data:
        crc = (crc >> 8) ^ tab[(crc ^ b) & 0xFF]
    return crc & 0xFFFF


def pack_hand_batch_into(
    buf: bytearray,
    seq: int,
    self_pos: tuple[float, ...] | list[float],
    mit_pos_deg: tuple[float, ...] | list[float],
    mit_vel_rpm: tuple[float, ...] | list[float],
    mit_iq_ff_a: tuple[float, ...] | list[float],
) -> None:
    """组 USB 0x20 整包到 108 字节缓冲，避免每帧新分配。"""
    if len(buf) < HAND_BATCH_WIRE_LEN:
        raise ValueError("buf 需要 108 字节")
    if len(self_pos) != SELF_MOTOR_NUM:
        raise ValueError(f"self_pos 需要 {SELF_MOTOR_NUM} 个")
    if len(mit_pos_deg) != MIT_MOTOR_NUM:
        raise ValueError("mit_pos_deg 需要 2 个")
    buf[0:6] = HAND_BATCH_HDR
    struct.pack_into(
        "<B18f2f2f2f3x",
        buf,
        6,
        seq & 0xFF,
        *self_pos,
        *mit_pos_deg,
        *mit_vel_rpm,
        *mit_iq_ff_a,
    )
    struct.pack_into("<H", buf, 106, crc16_modbus(memoryview(buf)[:106]))


def pack_hand_batch(
    seq: int,
    self_pos: list[float],
    mit_pos_deg: list[float],
    mit_vel_rpm: list[float],
    mit_iq_ff_a: list[float],
) -> bytes:
    """组 USB 0x20 整包，返回 108 字节。"""
    buf = bytearray(HAND_BATCH_WIRE_LEN)
    pack_hand_batch_into(buf, seq, self_pos, mit_pos_deg, mit_vel_rpm, mit_iq_ff_a)
    return bytes(buf)


def _win_timer_resolution(enable: bool) -> None:
    """Windows 默认 ~15.6ms 节拍，连续 500Hz 必须提到 1ms。"""
    if sys.platform != "win32":
        return
    try:
        winmm = ctypes.WinDLL("winmm")
        if enable:
            winmm.timeBeginPeriod(1)
        else:
            winmm.timeEndPeriod(1)
    except Exception:
        pass


def _hwid_has_st_cdc(hwid: str) -> bool:
    text = (hwid or "").upper().replace(" ", "")
    if "VID_0483" in text and "PID_5740" in text:
        return True
    return "VID:PID=0483:5740" in text


def _port_text(port) -> str:
    desc = getattr(port, "description", None) or ""
    hwid = getattr(port, "hwid", None) or ""
    return f"{desc} {hwid}".lower()


def _port_is_stlink(port) -> bool:
    text = _port_text(port)
    return "stlink" in text or "st-link" in text or "st link" in text


def _port_is_h7(port) -> bool:
    if not getattr(port, "device", None) or _port_is_stlink(port):
        return False
    if getattr(port, "vid", None) == ST_CDC_VID and getattr(port, "pid", None) == ST_CDC_PID:
        return True
    if _hwid_has_st_cdc(getattr(port, "hwid", "") or ""):
        return True
    desc = (getattr(port, "description", None) or "").lower()
    if "usb 串行设备" in desc or "usb serial device" in desc:
        return True
    return "stm32 virtual comport" in desc or "stm32 virtual com port" in desc


def list_com_ports() -> list[str]:
    if list_ports is None:
        return []
    h7_items: list[str] = []
    other_items: list[str] = []
    for p in list_ports.comports():
        if not p.device:
            continue
        desc = (p.description or "").strip()
        if _port_is_h7(p):
            label = f"{p.device}  {desc}  [H7]".strip() if desc else f"{p.device}  [H7]"
            h7_items.append(label)
        else:
            other_items.append(f"{p.device}  {desc}".strip())
    return h7_items + other_items


def port_from_combo(text: str) -> str:
    parts = (text or "").split()
    return parts[0].strip() if parts else ""


def _parse_float(text: str, default: float = 0.0) -> float:
    try:
        return float((text or "").strip() or "0")
    except ValueError:
        return default


OPEN_SPIN_ST = ("IDLE", "FWD", "REV", "DONE", "ERR")


def decode_homing_or_theta(value: float) -> str:
    hold = decode_hold(struct.pack("<f", value))
    if hold: return hold["hold_state"]
    raw = struct.pack("<f", value)
    if slot_is_open_spin(raw):
        remain = int.from_bytes(raw[1:3], "little")
        return f"{OPEN_SPIN_ST[raw[0]]} {remain} ms"
    if raw[0] == 0 and raw[1] == 0 and raw[2] == 0:
        st = raw[3]
        names = ("WAIT", "SEEK", "DONE", "ERR")
        return names[st] if st < 4 else f"home={st}"
    return f"θ={value:.3f} rad"


def slot_is_open_spin(raw24: bytes) -> bool:
    if decode_hold(raw24): return False
    # Status occupies the low 24 bits; the fourth byte is reserved zero.
    # A normal float angle may also have 1..4 in its least significant byte.
    return len(raw24) >= 4 and 1 <= raw24[0] <= 4 and raw24[3] == 0


def decode_grav_iq_mA(ma: int) -> str:
    return f"{ma / 1000.0:.3f} A"


def decode_mcu_temp(centi: int) -> str:
    if centi == MCU_TEMP_INVALID:
        return "—"
    return f"{centi / 100.0:.2f} ℃"


def decode_board_temp(centi: int) -> str:
    if centi == BOARD_TEMP_INVALID:
        return "—"
    return f"{centi / 100.0:.2f} ℃"


def decode_vin24_mv(mv: int) -> str:
    if mv == BOARD_VIN_INVALID:
        return "—"
    return f"{mv / 1000.0:.2f} V"


def mit_ident_ok(raw: bytes, idx: int) -> bool:
    """Data0=0x01+4N，Data1=0x05。N=1→05 05，N=2→09 05。"""
    if len(raw) < 2 or idx < 0:
        return False
    n = idx + 1
    return raw[0] == (0x01 + 4 * n) and raw[1] == 0x05


def mit_out_to_motor(out_val: float) -> float:
    """界面输出轴 → USB 电机端（deg 或 rpm）。"""
    return out_val * MIT_GEAR_RATIO


def mit_motor_to_out(motor_val: float) -> float:
    """电机端 → 界面输出轴（deg 或 rpm）。"""
    return motor_val / MIT_GEAR_RATIO


def parse_mit_status20(raw: bytes) -> Optional[dict]:
    """解析 16/20mm 状态 20B（CAN 0x702+4N，小端偏置）。"""
    if len(raw) < MIT_STATUS_BYTES:
        return None
    pos_code = int.from_bytes(raw[2:6], "little") - 0x80000000
    vel_code = int.from_bytes(raw[6:8], "little") - 0x8000
    iq_code = int.from_bytes(raw[8:10], "little") - 0x8000
    volt_u16 = int.from_bytes(raw[10:12], "little")
    fault = int.from_bytes(raw[12:16], "little")
    state = raw[16]
    calib = raw[17]
    mode = raw[18]
    mtype = raw[19]
    faults = [name for bit, name in MIT_FAULT_BITS if (fault >> bit) & 1]
    return {
        "ident0": raw[0],
        "ident1": raw[1],
        "pos_code": pos_code,
        "pos_deg": pos_code / MIT_POS_COUNTS * 360.0,
        "vel_rpm": vel_code / 10.0,
        "iq_a": iq_code * 11.0 / 4096.0,
        "vbus_v": volt_u16 / 10.0,
        "fault": fault,
        "faults": faults,
        "state": state,
        "calib": calib,
        "mode": mode,
        "mtype": mtype,
    }


def fmt_mit_state(st: int) -> str:
    if 0 <= st < len(MIT_STATE_NAME):
        return MIT_STATE_NAME[st]
    return f"st={st}"


def fmt_mit_calib(st: int) -> str:
    if 0 <= st < len(MIT_CALIB_NAME):
        return MIT_CALIB_NAME[st]
    return f"cal={st}"


def fmt_mit_mode(mode: int) -> str:
    return MIT_MODE_NAME.get(mode, f"mode=0x{mode:02X}")


def fmt_mit_type(mtype: int) -> str:
    return MIT_TYPE_NAME.get(mtype, f"type=0x{mtype:02X}")


def fmt_mit_faults(faults: list[str], fault: int) -> str:
    if faults:
        return "/".join(faults)
    if fault:
        return f"fault=0x{fault:08X}"
    return ""


def pop_aa55_frames(buf: bytearray, max_total: int = 2048) -> list[bytes]:
    frames: list[bytes] = []
    while True:
        idx = buf.find(b"\xaa\x55")
        if idx < 0:
            if buf and buf[-1] == 0xAA:
                del buf[:-1]
            else:
                buf.clear()
            break
        if idx:
            del buf[:idx]
        if len(buf) < 8:
            break
        plen = int.from_bytes(buf[2:4], "little")
        total = plen + 8
        if plen == 0 or total > max_total:
            del buf[0]
            continue
        if len(buf) < total:
            break
        raw = bytes(buf[:total])
        del buf[:total]
        if crc16_modbus(raw[:-2]) == int.from_bytes(raw[-2:], "little"):
            frames.append(raw)
    return frames


def _is_tx_fatal(exc: BaseException, client: object | None = None) -> bool:
    """断连/口没了才停连续；USB/ETH 写超时只记 fail，不拆链。"""
    if isinstance(exc, (ConnectionError, BrokenPipeError)):
        return True
    if isinstance(exc, RuntimeError):
        text = str(exc)
        return ("未连接" in text) or ("升级进行中" in text)
    if serial is not None:
        timeout_cls = getattr(serial, "SerialTimeoutException", None)
        if timeout_cls is not None and isinstance(exc, timeout_cls):
            return False
        if isinstance(exc, serial.SerialException):
            return True
    if isinstance(exc, (socket.timeout, TimeoutError)):
        return False
    return False


class UsbLinkClient:
    def __init__(self, port: str) -> None:
        if serial is None:
            raise RuntimeError("未安装 pyserial，请执行: pip install pyserial")
        self.port = port
        self.ser: Optional[serial.Serial] = None
        self._io_lock = threading.Lock()

    def open(self) -> None:
        self.close()
        self.ser = serial.Serial(
            self.port,
            baudrate=115200,
            timeout=0.05,
            write_timeout=LINK_WRITE_TIMEOUT_S,
        )
        try:
            self.ser.set_buffer_size(rx_size=65536, tx_size=65536)
        except Exception:
            pass
        try:
            self.ser.dtr = True
            self.ser.rts = False
        except Exception:
            pass
        time.sleep(0.15)
        try:
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
        except Exception:
            pass

    def close(self) -> None:
        with self._io_lock:
            if self.ser is not None:
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None

    def send(self, frame: bytes) -> None:
        with self._io_lock:
            if self.ser is None:
                raise RuntimeError("未连接")
            n = self.ser.write(frame)
            if n != len(frame):
                raise RuntimeError(f"只写出 {n}/{len(frame)}")

    def is_alive(self) -> bool:
        ser = self.ser
        if ser is None:
            return False
        try:
            if not ser.is_open:
                return False
            _ = ser.in_waiting
            return True
        except Exception:
            return False

    def recv(self, max_n: int = 4096) -> bytes:
        if self.ser is None:
            raise ConnectionError("未连接")
        try:
            waiting = self.ser.in_waiting
            if waiting <= 0:
                return self.ser.read(1) or b""
            return self.ser.read(min(waiting, max_n)) or b""
        except Exception as exc:
            raise ConnectionError(str(exc) or "USB 已断开") from exc


class EthLinkClient:
    """TCP 5001，帧格式与 USB CDC 相同。"""

    def __init__(self, host: str, tcp_port: int = ETH_DEFAULT_PORT) -> None:
        self.host = host.strip()
        self.tcp_port = int(tcp_port)
        self.sock: Optional[socket.socket] = None
        self.port = f"{self.host}:{self.tcp_port}"
        self.ser = None
        self._io_lock = threading.Lock()

    def open(self) -> None:
        self.close()
        sock = socket.create_connection(
            (self.host, self.tcp_port), timeout=ETH_CONNECT_TIMEOUT_S
        )
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        sock.setblocking(False)
        self.sock = sock

    def close(self) -> None:
        with self._io_lock:
            if self.sock is not None:
                try:
                    self.sock.shutdown(socket.SHUT_RDWR)
                except Exception:
                    pass
                try:
                    self.sock.close()
                except Exception:
                    pass
                self.sock = None

    def send(self, frame: bytes) -> None:
        with self._io_lock:
            if self.sock is None:
                raise RuntimeError("未连接")
            view = memoryview(frame)
            off = 0
            deadline = time.perf_counter() + ETH_SEND_TIMEOUT_S
            while off < len(frame):
                try:
                    n = self.sock.send(view[off:])
                    if n:
                        off += n
                        continue
                except BlockingIOError:
                    if off == 0:
                        raise TimeoutError("timed out")
                except OSError as exc:
                    raise ConnectionError(str(exc) or "ETH 已断开") from exc
                if time.perf_counter() >= deadline:
                    if off == 0:
                        raise TimeoutError("timed out")
                    raise ConnectionError("ETH 发送半包")
                time.sleep(0.0004)

    def is_alive(self) -> bool:
        sock = self.sock
        if sock is None:
            return False
        try:
            sock.getpeername()
            return True
        except Exception:
            return False

    def recv(self, max_n: int = 4096) -> bytes:
        if self.sock is None:
            raise ConnectionError("未连接")
        try:
            data = self.sock.recv(max_n)
        except BlockingIOError:
            return b""
        except OSError as exc:
            raise ConnectionError(str(exc) or "ETH 已断开") from exc
        if not data:
            raise ConnectionError("ETH 对端已关闭")
        return data


CAPTURE_SCHEMA = "dexhand_state_capture_v1"
CAPTURE_QUEUE_MAX = 8192
CAPTURE_FINGERS = ("ring", "pinky", "index", "middle", "thumb")


def _scrub(obj):
    """JSON 不允许 NaN/Infinity。测量值无法表示时改为 null。"""
    if isinstance(obj, float):
        return obj if math.isfinite(obj) else None
    if isinstance(obj, dict):
        return {str(k): _scrub(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [_scrub(v) for v in obj]
    if isinstance(obj, (bytes, bytearray)):
        return bytes(obj).hex()
    return obj


def _capture_motor_id(slot: int) -> str:
    return f"S{slot:02d}"


def _capture_targets(bus: int, node: int) -> list[str]:
    ids = []
    for slot in range(SELF_MOTOR_NUM):
        b, n = slot_to_bus_node(slot)
        if bus != 0xFF and b != bus:
            continue
        if node != 0xFF and n != node:
            continue
        ids.append(_capture_motor_id(slot))
    return ids


def _capture_mapping() -> dict:
    mapping = {}
    for slot in range(SELF_MOTOR_NUM):
        kind = "rotary" if slot in SELF_ANGLE_SLOTS else "linear"
        mapping[_capture_motor_id(slot)] = {
            "finger": None,
            "joint": None,
            "bus": self_slot_bus_name(slot),
            "local_id": self_slot_local_id(slot),
            "kind": kind,
            "unit": self_slot_unit(slot),
            "note": "本上位机无 L0–L13/R0–R6 手指映射，按 USB 槽记录",
        }
    for idx, can_id in ((0, "0x706"), (1, "0x70A")):
        mapping[f"MIT{idx}"] = {
            "finger": None,
            "joint": None,
            "bus": "CAN3",
            "local_id": None,
            "kind": "rotary",
            "unit": "deg",
            "can_id": can_id,
            "gear_ratio": MIT_GEAR_RATIO,
            "position_frame": "motor",
            "note": "USB 位置为电机端 deg；输出轴 = 电机端 / 50",
        }
    return mapping


def _capture_units() -> dict:
    current = {}
    for slot in range(SELF_MOTOR_NUM):
        mid = _capture_motor_id(slot)
        current[mid] = {
            "iq_meas": {"raw_unit": "unknown_raw", "a_per_raw_unit": None, "source": "h7_fun02"},
            "iq_ref": {"raw_unit": "unknown_raw", "a_per_raw_unit": None, "source": "h7_fun02"},
            "gravity_iq": {"raw_unit": "mA", "a_per_raw_unit": 0.001, "source": "h7_fun02_grav_iq_mA"},
        }
    for idx in range(MIT_MOTOR_NUM):
        current[f"MIT{idx}"] = {
            "iq_meas": {"raw_unit": "A", "a_per_raw_unit": 1.0, "source": "mit_status_11_per_4096"},
            "iq_ref": {"raw_unit": "A", "a_per_raw_unit": 1.0, "source": "host_batch_0x20"},
        }
    return {
        "linear_position": "mm",
        "rotary_position": "deg",
        "linear_velocity": "mm/s",
        "rotary_velocity": "deg/s",
        "temperature": "degC",
        "current_by_motor": current,
    }


def _blank_motor_state() -> dict:
    return {
        "previous_target": None,
        "target": None,
        "command_direction": None,
        "last_command_direction": None,
        "actual_direction": None,
        "command_hold_start_s": None,
        "hold_elapsed_s": None,
        "settled": None,
        "settled_since_s": None,
        "enabled": None,
        "fault_status": None,
    }


def _self_motor_record(raw: bytes, alive: bool, cmd_id: Optional[str]) -> dict:
    homing, pos, iq, iq_ref, pref, grav_mA, temp_centi = struct.unpack_from("<5fhh", raw)
    open_spin = slot_is_open_spin(raw)
    hold = decode_hold(raw)
    home_state = None
    elec = None
    if hold:
        pass
    elif open_spin:
        home_state = int(raw[0])
    elif raw[0] == 0 and raw[1] == 0 and raw[2] == 0:
        home_state = int(raw[3])
    elif math.isfinite(homing):
        elec = homing
    temp_c = None
    grav = None
    freq = None
    if open_spin:
        freq = struct.unpack_from("<f", raw, 20)[0]
    else:
        grav = int(grav_mA)
        if temp_centi != MCU_TEMP_INVALID:
            temp_c = temp_centi / 100.0
    pos_ok = math.isfinite(pos)
    pref_ok = math.isfinite(pref)
    iq_ok = math.isfinite(iq) and (hold is None or hold["iq_observable"])
    iqref_ok = math.isfinite(iq_ref)
    temp_ok = temp_c is not None
    reasons = {
        "pos_error": "not_in_frame",
        "velocity_actual": "no_source_time",
        "velocity_ref": "no_source_time",
    }
    if not pos_ok:
        reasons["pos_actual"] = "non_finite"
    if not pref_ok:
        reasons["pos_ref"] = "non_finite"
    if not iq_ok:
        reasons["iq_meas"] = "short_loop_unobservable" if hold and not hold["iq_observable"] else "non_finite"
    if not iqref_ok:
        reasons["iq_ref"] = "non_finite"
    if not temp_ok:
        reasons["temperature_c"] = "open_spin" if open_spin else "invalid_sentinel"
    return {
        "pos_actual": pos if pos_ok else None,
        "pos_ref": pref if pref_ok else None,
        "pos_error": None,
        "velocity_actual": None,
        "velocity_ref": None,
        "iq_meas": iq if math.isfinite(iq) else None,
        "iq_ref": iq_ref if iqref_ok else None,
        "temperature_c": temp_c,
        "valid": bool(alive),
        "field_validity": {
            "pos_actual": pos_ok,
            "pos_ref": pref_ok,
            "pos_error": False,
            "iq_meas": iq_ok,
            "iq_ref": iqref_ok,
            "temperature_c": temp_ok,
            "velocity_actual": False,
            "velocity_ref": False,
        },
        "invalid_reasons": reasons,
        "source_age_s": None,
        "latest_sent_command_id": cmd_id,
        "state": _blank_motor_state(),
        "extra": {
            "telemetry": {
                **(hold or {}),
                "gravity_iq": grav,
                "home_state": home_state,
                "open_spin_freq_hz": freq if freq is not None and math.isfinite(freq) else None,
                "status_b_u32": None,
                "driver_auto_recover": None,
                "can_rx_error_count": None,
                "can_tx_error_count": None,
                "id_meas": None,
                "id_ref": None,
                "vd": None,
                "vq_cmd": None,
                "elec_angle_rad": elec,
                "force_n": None,
                "slot_identity": None,
            },
            "derived": {},
        },
    }


def _null_motor(cmd_id: Optional[str]) -> dict:
    reasons = {
        "pos_actual": "not_in_frame",
        "pos_ref": "not_in_frame",
        "pos_error": "not_in_frame",
        "iq_meas": "not_in_frame",
        "iq_ref": "not_in_frame",
        "temperature_c": "not_in_frame",
        "velocity_actual": "not_in_frame",
        "velocity_ref": "not_in_frame",
    }
    return {
        "pos_actual": None,
        "pos_ref": None,
        "pos_error": None,
        "velocity_actual": None,
        "velocity_ref": None,
        "iq_meas": None,
        "iq_ref": None,
        "temperature_c": None,
        "valid": False,
        "field_validity": {k: False for k in reasons},
        "invalid_reasons": reasons,
        "source_age_s": None,
        "latest_sent_command_id": cmd_id,
        "state": _blank_motor_state(),
        "extra": {"telemetry": {}, "derived": {}},
    }


def _mit_motor_record(raw: bytes, alive: bool, cmd_id: Optional[str], idx: int) -> dict:
    parsed = parse_mit_status20(raw) if len(raw) >= MIT_STATUS_BYTES else None
    if parsed is None:
        return _null_motor(cmd_id)
    pos = parsed["pos_deg"]
    vel_deg_s = parsed["vel_rpm"] * 6.0
    iq = parsed["iq_a"]
    pos_ok = math.isfinite(pos)
    vel_ok = math.isfinite(vel_deg_s)
    iq_ok = math.isfinite(iq)
    state = _blank_motor_state()
    state["enabled"] = parsed["state"] == 4
    state["fault_status"] = int(parsed["fault"])
    return {
        "pos_actual": pos if pos_ok else None,
        "pos_ref": None,
        "pos_error": None,
        "velocity_actual": vel_deg_s if vel_ok else None,
        "velocity_ref": None,
        "iq_meas": iq if iq_ok else None,
        "iq_ref": None,
        "temperature_c": None,
        "valid": bool(alive or mit_ident_ok(raw, idx)),
        "field_validity": {
            "pos_actual": pos_ok,
            "pos_ref": False,
            "pos_error": False,
            "iq_meas": iq_ok,
            "iq_ref": False,
            "temperature_c": False,
            "velocity_actual": vel_ok,
            "velocity_ref": False,
        },
        "invalid_reasons": {
            "pos_ref": "not_in_frame",
            "pos_error": "not_in_frame",
            "iq_ref": "not_in_frame",
            "temperature_c": "not_in_frame",
            "velocity_ref": "not_in_frame",
        },
        "source_age_s": None,
        "latest_sent_command_id": cmd_id,
        "state": state,
        "extra": {
            "telemetry": {
                "gravity_iq": None,
                "home_state": parsed["state"],
                "calib": parsed["calib"],
                "mode": parsed["mode"],
                "mtype": parsed["mtype"],
                "fault": parsed["fault"],
                "vel_rpm_motor": parsed["vel_rpm"],
                "vbus_v": parsed["vbus_v"],
                "pos_code": parsed["pos_code"],
            },
            "derived": {},
        },
    }


class MotionCapture:
    """把已有遥测和真实下发写入 dexhand_state_capture_v1。不控制电机。"""

    def __init__(self) -> None:
        self._q: queue.Queue = queue.Queue(CAPTURE_QUEUE_MAX)
        self._lock = threading.Lock()
        self._stop_evt = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._running = False
        self.dropped = 0
        self.drop_mono = 0.0
        self.drop_unix = 0.0
        self._drop_noted = 0
        self.origin = 0.0
        self.status = "空闲"
        self.error: Optional[str] = None
        self.final_path: Optional[Path] = None
        self.jsonl: Optional[Path] = None
        self.session: dict = {}
        self.segment_id = "seg001"
        self.param_id: Optional[str] = None
        self.last_cmd: dict[str, str] = {}
        self._seg_n = 1
        self._id_n = 0
        self._last_tick: Optional[int] = None
        self.sample_n = 0
        self.command_n = 0
        self.event_n = 0
        self.param_n = 0
        self.stream_n = {"board": 0, "protect": 0, "tactile": 0}
        self.stop_reason = ""
        self._first_t: Optional[float] = None
        self._last_t: Optional[float] = None
        self._max_gap: Optional[float] = None
        self._axis_valid = {**{_capture_motor_id(i): 0 for i in range(SELF_MOTOR_NUM)}, **{f"MIT{i}": 0 for i in range(MIT_MOTOR_NUM)}}

    def active(self) -> bool:
        return self._running

    def stats(self) -> dict:
        with self._lock:
            return {
                "running": self._running,
                "samples": self.sample_n,
                "dropped": self.dropped,
                "status": self.status,
                "path": self.final_path,
                "origin": self.origin,
                "error": self.error,
            }

    def start(self, directory: Path, name: str, parameters: dict, device_id: Optional[str]) -> None:
        safe = re.sub(r'[<>:"/\\|?*\x00-\x1f]', "_", (name or "capture").strip() or "capture")[:80]
        stamp = datetime.now().strftime("%Y%m%dT%H%M%S")
        capture_id = f"{stamp}_{time.time_ns() & 0xFFFFFF:06x}"
        final = directory / f"{safe}_{capture_id}.json"
        if final.exists():
            final = directory / f"{safe}_{capture_id}_{time.time_ns() & 0xFFF:03x}.json"
        jsonl = final.with_suffix(".jsonl")
        origin = time.perf_counter()
        with self._lock:
            self._q = queue.Queue(CAPTURE_QUEUE_MAX)
            self.dropped = 0
            self._drop_noted = 0
            self.error = None
            self.origin = origin
            self.final_path = final
            self.jsonl = jsonl
            self.segment_id = "seg001"
            self._seg_n = 1
            self.param_id = None
            self.last_cmd = {}
            self._id_n = 0
            self._last_tick = None
            self.sample_n = 0
            self.command_n = 0
            self.event_n = 0
            self.param_n = 0
            self.stream_n = {"board": 0, "protect": 0, "tactile": 0}
            self._first_t = None
            self._last_t = None
            self._max_gap = None
            self._axis_valid = {k: 0 for k in self._axis_valid}
            self.stop_reason = ""
            self.status = "录制中"
            self.session = {
                "capture_id": capture_id,
                "device_id": device_id,
                "hand_type": None,
                "power_cycle_id": None,
                "firmware_version": None,
                "app_version": None,
                "calibration_id": None,
                "started_at": datetime.now().astimezone().isoformat(timespec="seconds"),
                "host_monotonic_origin_s": origin,
            }
            self._running = True
        self._stop_evt.clear()
        self._thread = threading.Thread(target=self._writer, name="a3-capture", daemon=True)
        self._thread.start()
        self.note_parameter(parameters, "host_ui")
        self.note_event("capture_start", {"path": str(final)})

    def stop(self, reason: str) -> tuple[Optional[Path], Optional[str]]:
        if self._running:
            self.note_event("capture_stop", {"stop_reason": reason})
        with self._lock:
            self._running = False
            self.stop_reason = reason
        self._stop_evt.set()
        th = self._thread
        if th is not None and th.is_alive() and th is not threading.current_thread():
            th.join(timeout=60.0)
        if self.jsonl is not None and self.final_path is not None and self.error is None:
            self._finalize()
        with self._lock:
            return self.final_path, self.error

    def note_event(self, typ: str, details: object) -> None:
        mono = time.perf_counter()
        unix = time.time()
        self._offer("event", {"id": self._next_id("e"), **self._stamp(mono, unix), "type": typ, "source": "host", "details": details})

    def note_link(self, typ: str, detail: str) -> None:
        if not self._running:
            return
        with self._lock:
            self._seg_n += 1
            self.segment_id = f"seg{self._seg_n:03d}"
            seg = self.segment_id
        self.note_event(typ, {"detail": detail, "segment_id": seg})

    def note_parameter(self, values: dict, source: str) -> None:
        if not self._running and source != "host_ui":
            return
        mono = time.perf_counter()
        unix = time.time()
        pid = self._next_id("p")
        with self._lock:
            self.param_id = pid
        body = {
            "id": pid,
            **self._stamp(mono, unix),
            "source": source,
            "requested_t_s": None,
            "effective_t_s": None,
            "confirmed_fields": [],
            "values": values,
            "requested_values": {},
        }
        self._offer("parameter", body)

    def note_batch(
        self,
        source: str,
        seq: int,
        self_pos,
        mit_pos,
        mit_vel,
        mit_iq,
        send_ok: bool,
        error: Optional[str],
    ) -> None:
        if not self._running:
            return
        mono = time.perf_counter()
        unix = time.time()
        def _num(v):
            try:
                x = float(v)
            except (TypeError, ValueError):
                return None
            return x if math.isfinite(x) else None

        values = {_capture_motor_id(i): _num(self_pos[i]) for i in range(min(len(self_pos), SELF_MOTOR_NUM))}
        mit = {}
        for i in range(MIT_MOTOR_NUM):
            mit[f"MIT{i}"] = {
                "pos_deg_motor": _num(mit_pos[i]) if i < len(mit_pos) else None,
                "vel_rpm_motor": _num(mit_vel[i]) if i < len(mit_vel) else None,
                "iq_a": _num(mit_iq[i]) if i < len(mit_iq) else None,
            }
        mask = list(values) + list(mit)
        self._note_command(mono, unix, source, "position", seq, {"self_pos": values, "mit": mit}, mask, send_ok, error)

    def note_wire(self, frame: bytes, send_ok: bool, error: Optional[str], source: str) -> None:
        if not self._running or len(frame) < 8:
            return
        fun = frame[5]
        payload = bytes(frame[6:-2])
        mono = time.perf_counter()
        unix = time.time()
        values: dict = {"fun": fun, "payload_hex": payload.hex()}
        mask: list[str] = []
        kind = "config"
        if fun == FUN_HAND_POS_BATCH:
            kind = "position"
        elif fun == FUN_SELF_PWR:
            kind = "enable"
        elif fun == FUN_SELF_CUR_PID:
            kind = "current"
        elif fun == FUN_TOUCH_CMD:
            kind = "touch"
        if fun in (FUN_SELF_PWR, FUN_SELF_HOMING, FUN_SELF_POS_PID, FUN_SELF_CUR_PID, FUN_SELF_OPEN_SPIN) and len(payload) >= 2:
            mask = _capture_targets(payload[0], payload[1])
            values["bus"] = payload[0]
            values["node"] = payload[1]
        self._note_command(mono, unix, source, kind, None, values, mask, send_ok, error)

    def on_hand_telem(self, payload: bytes, mono: float, unix: float) -> None:
        if not self._running or len(payload) < HAND_TELEM_SELF_LEN:
            return
        seq, mit_mask, tick, mask = struct.unpack_from("<HHII", payload, 0)
        if self._last_tick is not None and tick < self._last_tick:
            wrap = self._last_tick > 0xF0000000 and tick < 0x00100000
            if not wrap:
                self.note_link("tick_rollback", f"{self._last_tick}->{tick}")
        self._last_tick = tick
        with self._lock:
            seg = self.segment_id
            param = self.param_id
            cmds = dict(self.last_cmd)
        motors = {}
        off = HAND_TELEM_HDR_LEN
        for slot in range(SELF_MOTOR_NUM):
            raw = payload[off : off + HAND_TELEM_SLOT_BYTES]
            off += HAND_TELEM_SLOT_BYTES
            mid = _capture_motor_id(slot)
            motors[mid] = _self_motor_record(raw, ((mask >> slot) & 1) != 0, cmds.get(mid))
        if len(payload) >= HAND_TELEM_PAYLOAD_LEN:
            base = HAND_TELEM_SELF_LEN
            for idx in range(MIT_MOTOR_NUM):
                raw = payload[base + idx * MIT_STATUS_BYTES : base + (idx + 1) * MIT_STATUS_BYTES]
                mid = f"MIT{idx}"
                motors[mid] = _mit_motor_record(raw, ((mit_mask >> idx) & 1) != 0, cmds.get(mid), idx)
        else:
            for idx in range(MIT_MOTOR_NUM):
                mid = f"MIT{idx}"
                motors[mid] = _mit_motor_record(b"", False, cmds.get(mid), idx)
        contact = {name: {"state": "unknown", "source": None, "confidence": None, "time_uncertainty_ms": None} for name in CAPTURE_FINGERS}
        sample = {
            "id": self._next_id("s"),
            **self._stamp(mono, unix),
            "segment_id": seg,
            "parameter_id": param,
            "seq": int(seq),
            "tick_ms": int(tick),
            "frame_format": "h7_fun02",
            "hand_type": None,
            "rx_mask": int(mask),
            "mit_mask": int(mit_mask),
            "imu": {
                "imu_roll_deg": None,
                "imu_pitch_deg": None,
                "imu_yaw_deg": None,
                "imu_valid": False,
                "imu_flag": None,
                "imu_ok_cnt": None,
                "imu_hdr_cnt": None,
                "source_age_s": None,
            },
            "attitude": {
                "yaw_deg": 0.0,
                "pitch_deg": 0.0,
                "roll_deg": 0.0,
                "source": "default",
                "source_stream": None,
                "source_t_s": None,
                "age_s": None,
            },
            "motors": motors,
            "contact": contact,
            "stream_refs": [],
        }
        self._offer("sample", sample)

    def note_board(self, payload: bytes, mono: float, unix: float) -> None:
        if not self._running or len(payload) < BOARD_TELEM_PAYLOAD_LEN:
            return
        seq, ntc_c, ntc_b, vin = struct.unpack_from("<HhhH", payload, 0)
        data = {
            "seq": int(seq),
            "ntc_c_centi": None if ntc_c == BOARD_TEMP_INVALID else int(ntc_c),
            "ntc_b_centi": None if ntc_b == BOARD_TEMP_INVALID else int(ntc_b),
            "vin24_mV": None if vin == BOARD_VIN_INVALID else int(vin),
        }
        self._note_stream("board", data, mono, unix, {"seq": int(seq), "unit": "count"}, True)

    def note_protect(self, bus: int, motor_id: int, ot: int, oc: int, slot: int, mono: float, unix: float) -> None:
        if not self._running:
            return
        self._note_stream(
            "protect",
            {"bus": bus, "motor_id": motor_id, "over_temp": ot, "over_current": oc, "slot": slot},
            mono,
            unix,
            None,
            True,
        )

    def note_touch(self, src: int, parsed: dict, mono: float, unix: float) -> None:
        if not self._running:
            return
        data = {"src": src}
        data.update(parsed)
        self._note_stream("tactile", data, mono, unix, {"seq": parsed.get("seq"), "unit": "count"}, True)

    def _note_stream(self, stream_id: str, data: dict, mono: float, unix: float, source_time, valid: bool) -> None:
        rec = {
            "id": self._next_id(stream_id[0]),
            "stream_id": stream_id,
            **self._stamp(mono, unix),
            "source_time": source_time,
            "valid": valid,
            "age_s": None,
            "data": data,
        }
        self._offer("stream", rec)

    def _note_command(self, mono, unix, source, kind, seq, values, mask, send_ok, error) -> None:
        cid = self._next_id("c")
        if send_ok and mask:
            with self._lock:
                for mid in mask:
                    self.last_cmd[mid] = cid
        self._offer(
            "command",
            {
                "id": cid,
                **self._stamp(mono, unix),
                "source": source,
                "type": kind,
                "protocol_seq": seq,
                "values": values,
                "target_mask": mask,
                "send_ok": bool(send_ok),
                "execution_confirmed": None,
                "ack_t_s": None,
                "error": error,
            },
        )

    def _stamp(self, mono: float, unix: float) -> dict:
        return {
            "t_s": mono - self.origin,
            "host_monotonic_s": mono,
            "host_unix_s": unix,
        }

    def _next_id(self, prefix: str) -> str:
        with self._lock:
            self._id_n += 1
            n = self._id_n
        return f"{prefix}{n:06d}"

    def _offer(self, kind: str, obj: dict) -> None:
        with self._lock:
            if not self._running:
                return
            try:
                self._q.put_nowait((kind, obj))
            except queue.Full:
                self.dropped += 1
                self.drop_mono = time.perf_counter()
                self.drop_unix = time.time()

    def _writer(self) -> None:
        path = self.jsonl
        if path is None:
            self.error = "未建立临时文件"
            self.status = "写盘失败"
            return
        try:
            with path.open("w", encoding="utf-8", newline="\n") as fh:
                pending = 0
                while True:
                    self._write_drop_event(fh)
                    try:
                        kind, obj = self._q.get(timeout=0.2)
                    except queue.Empty:
                        if self._stop_evt.is_set():
                            fh.flush()
                            break
                        continue
                    clean = _scrub(obj)
                    fh.write(json.dumps({"t": kind, "d": clean}, ensure_ascii=False, allow_nan=False, separators=(",", ":")) + "\n")
                    self._account(kind, clean)
                    pending += 1
                    if pending >= 32:
                        fh.flush()
                        pending = 0
                    if self._stop_evt.is_set() and self._q.empty():
                        fh.flush()
                        break
        except Exception as exc:
            self.error = str(exc)
            self.status = "写盘失败"
            self._running = False

    def _write_drop_event(self, fh) -> None:
        with self._lock:
            n = self.dropped
            if n == self._drop_noted:
                return
            self._drop_noted = n
            mono = self.drop_mono or time.perf_counter()
            unix = self.drop_unix or time.time()
            self._id_n += 1
            eid = f"e{self._id_n:06d}"
        ev = {"id": eid, **self._stamp(mono, unix), "type": "queue_drop", "source": "host", "details": {"dropped": n}}
        fh.write(json.dumps({"t": "event", "d": ev}, ensure_ascii=False, allow_nan=False, separators=(",", ":")) + "\n")
        with self._lock:
            self.event_n += 1

    def _account(self, kind: str, obj: dict) -> None:
        with self._lock:
            if kind == "sample":
                self.sample_n += 1
                t_s = obj.get("t_s")
                if isinstance(t_s, (int, float)):
                    if self._last_t is not None:
                        gap = float(t_s) - self._last_t
                        if self._max_gap is None or gap > self._max_gap:
                            self._max_gap = gap
                    if self._first_t is None:
                        self._first_t = float(t_s)
                    self._last_t = float(t_s)
                motors = obj.get("motors") or {}
                for mid, motor in motors.items():
                    if isinstance(motor, dict) and motor.get("valid") and mid in self._axis_valid:
                        self._axis_valid[mid] += 1
            elif kind == "command":
                self.command_n += 1
            elif kind == "event":
                self.event_n += 1
            elif kind == "parameter":
                self.param_n += 1
            elif kind == "stream":
                sid = obj.get("stream_id")
                if sid in self.stream_n:
                    self.stream_n[sid] += 1

    def _finalize(self) -> None:
        final = self.final_path
        jsonl = self.jsonl
        if final is None or jsonl is None or not jsonl.is_file():
            self.error = self.error or "没有临时日志"
            self.status = "写盘失败"
            return
        tmp = final.with_suffix(".json.tmp")
        try:
            with tmp.open("w", encoding="utf-8", newline="\n") as out:
                out.write("{")
                self._write_pair(out, "schema", CAPTURE_SCHEMA, first=True)
                self._write_pair(out, "session", self.session)
                self._write_pair(out, "motor_mapping", _capture_mapping())
                self._write_pair(out, "units", _capture_units())
                self._write_pair(out, "capabilities", {
                    "telemetry": True,
                    "command_logging": True,
                    "imu": False,
                    "gravity": False,
                    "driver": False,
                    "franka": False,
                    "runtime": False,
                    "force": False,
                    "video": False,
                    "tactile": self.stream_n["tactile"] > 0,
                    "board": self.stream_n["board"] > 0,
                    "protect": self.stream_n["protect"] > 0,
                })
                out.write(',"parameter_sets":')
                self._write_kind(out, "parameter")
                out.write(',"commands":')
                self._write_kind(out, "command")
                out.write(',"samples":')
                self._write_kind(out, "sample")
                out.write(',"external_streams":')
                self._write_streams(out)
                out.write(',"events":')
                self._write_kind(out, "event")
                self._write_pair(out, "summary", self._summary())
                out.write("}")
            tmp.replace(final)
        except Exception as exc:
            self.error = str(exc)
            self.status = "写盘失败"
            return
        try:
            jsonl.unlink()
        except OSError:
            pass
        self.status = "已保存"

    def _summary(self) -> dict:
        n = self.sample_n
        dur = max(0.0, time.perf_counter() - self.origin) if self.origin else None
        hz = None
        if n >= 2 and self._first_t is not None and self._last_t is not None:
            span = self._last_t - self._first_t
            if span > 0:
                hz = (n - 1) / span
        rates = {}
        for mid, count in self._axis_valid.items():
            rates[mid] = (count / n) if n else None
        return {
            "completed": self.error is None,
            "stop_reason": self.stop_reason,
            "duration_s": dur,
            "sample_count": n,
            "command_count": self.command_n,
            "event_count": self.event_n,
            "parameter_count": self.param_n,
            "queue_dropped_count": self.dropped,
            "actual_sample_hz": hz,
            "max_gap_s": self._max_gap if n >= 2 else None,
            "axis_valid_rate": rates,
            "unavailable": ["imu", "gravity_0x31", "driver_0x33", "franka", "runtime", "force", "video", "L0-R6 finger map"],
        }

    def _write_pair(self, out, key: str, value, first: bool = False) -> None:
        if not first:
            out.write(",")
        out.write(json.dumps(key, ensure_ascii=False))
        out.write(":")
        out.write(json.dumps(_scrub(value), ensure_ascii=False, allow_nan=False, separators=(",", ":")))

    def _write_kind(self, out, kind: str) -> None:
        out.write("[")
        first = True
        with self.jsonl.open("r", encoding="utf-8") as fh:
            for line in fh:
                if not line.strip():
                    continue
                rec = json.loads(line)
                if rec.get("t") != kind:
                    continue
                if not first:
                    out.write(",")
                first = False
                out.write(json.dumps(rec.get("d"), ensure_ascii=False, allow_nan=False, separators=(",", ":")))
        out.write("]")

    def _write_streams(self, out) -> None:
        catalog = (
            ("gravity", "h7_0x31", "GCV1", False, None),
            ("driver", "h7_0x33", None, False, None),
            ("runtime", "controller", None, False, None),
            ("franka", "robot", None, False, None),
            ("force", "none", None, False, None),
            ("video", "none", None, False, None),
            ("board", "h7_fun03", "h7_fun03", True, "board"),
            ("protect", "h7_fun06", "h7_fun06", True, "protect"),
            ("tactile", "h7_fun04", "h7_fun04", True, "tactile"),
        )
        out.write("[")
        for i, (sid, source, schema, wired, key) in enumerate(catalog):
            if i:
                out.write(",")
            has = bool(key) and self.stream_n.get(key, 0) > 0
            out.write("{")
            self._write_pair(out, "stream_id", sid, first=True)
            self._write_pair(out, "source", source)
            self._write_pair(out, "schema_version", schema)
            self._write_pair(out, "available", bool(has) if wired else False)
            self._write_pair(out, "units", {})
            self._write_pair(out, "coordinate_frame", None)
            out.write(',"records":')
            if has:
                self._write_stream_records(out, key)
            else:
                out.write("[]")
            out.write("}")
        out.write("]")

    def _write_stream_records(self, out, stream_id: str) -> None:
        out.write("[")
        first = True
        with self.jsonl.open("r", encoding="utf-8") as fh:
            for line in fh:
                if not line.strip():
                    continue
                rec = json.loads(line)
                if rec.get("t") != "stream":
                    continue
                data = rec.get("d") or {}
                if data.get("stream_id") != stream_id:
                    continue
                body = dict(data)
                body.pop("stream_id", None)
                if not first:
                    out.write(",")
                first = False
                out.write(json.dumps(body, ensure_ascii=False, allow_nan=False, separators=(",", ":")))
        out.write("]")


class A3UsbApp(tk.Tk):
    def __init__(self) -> None:
        super().__init__()
        self.title("A3 H7 USB / ETH")
        sw = max(self.winfo_screenwidth(), 1024)
        sh = max(self.winfo_screenheight(), 720)
        w = min(1440, max(1100, sw - 80))
        h = min(920, max(700, sh - 100))
        self.minsize(960, 640)
        self.geometry(f"{w}x{h}+20+20")
        self.configure(bg=BG)

        self._client: Optional[Union[UsbLinkClient, EthLinkClient]] = None
        self._ota_client: Optional[UsbOtaClient] = None
        self._stream_thread: Optional[threading.Thread] = None
        self._stream_stop = threading.Event()
        self._rx_thread: Optional[threading.Thread] = None
        self._rx_stop = threading.Event()
        self._telem_latest: Optional[bytes] = None
        self._protect_latest: list[Optional[tuple[int, int, float]]] = [None] * SELF_MOTOR_NUM
        self._board_latest: Optional[bytes] = None
        self._board_last_t = 0.0
        self._touch_latest: list[Optional[dict]] = [None] * TOUCH_SLOT_NUM
        self._touch_ack: list[str] = ["—"] * TOUCH_SLOT_NUM
        self._touch_info: list[str] = ["—"] * TOUCH_SLOT_NUM
        self._touch_last_t: list[float] = [0.0] * TOUCH_SLOT_NUM
        self._touch_hist: list[list[deque]] = [
            [deque(maxlen=TOUCH_CURVE_MAXN) for _ in range(3)]
            for _ in range(TOUCH_SLOT_NUM)
        ]
        self._uplink_iids: list[str] = []
        self._ota_stop = threading.Event()
        self._ota_queue: queue.Queue[tuple[str, object]] = queue.Queue()
        self._ota_worker: Optional[threading.Thread] = None
        self._ota_busy = False
        self._iap_stop = threading.Event()
        self._iap_ui_q: queue.Queue[tuple[str, object]] = queue.Queue()
        self._iap_status_q: queue.Queue[bytes] = queue.Queue(maxsize=64)
        self._iap_worker: Optional[threading.Thread] = None
        self._iap_busy = False
        self._seq = 0
        self._tx_ok = 0
        self._tx_fail = 0
        self._rx_ok = 0
        self._tx_hz = 0.0
        self._rx_hz = 0.0
        self._rx_hz_n = 0
        self._rx_hz_t0 = 0.0
        self._rx_last_t = 0.0
        self._tx_run_accum_s = 0.0
        self._tx_run_t0: Optional[float] = None
        self._lock = threading.Lock()
        self._win_timer_on = False
        self._snap_self: tuple[float, ...] = tuple(0.0 for _ in range(SELF_MOTOR_NUM))
        self._snap_mit_pos: tuple[float, ...] = tuple(0.0 for _ in range(MIT_MOTOR_NUM))
        self._snap_mit_vel: tuple[float, ...] = tuple(0.0 for _ in range(MIT_MOTOR_NUM))
        self._snap_mit_iq: tuple[float, ...] = tuple(0.0 for _ in range(MIT_MOTOR_NUM))
        self._sine_latched = False
        self._sine_t = 0.0
        self._sine_period = 2.0
        self._sine_cyclic = False
        self._downlink_plan: Optional[DownlinkPositionSine] = None
        self._downlink_phase_started = False
        self._downlink_once = False
        self._downlink_use_sine = False
        self._downlink_last_sent: Optional[tuple[float, ...]] = None
        self._downlink_command_lock = threading.RLock()
        self._link_lost_handling = False
        self._link_watch_miss = 0
        self._port_scan_pending = False
        self._port_list_requested = False
        self._link_errors = queue.SimpleQueue()

        self.var_self: list[tk.StringVar] = [
            tk.StringVar(value="0.0") for _ in range(SELF_MOTOR_NUM)
        ]
        self.var_mit_pos: list[tk.StringVar] = [
            tk.StringVar(value="0.0") for _ in range(MIT_MOTOR_NUM)
        ]
        self.var_mit_vel: list[tk.StringVar] = [
            tk.StringVar(value="0.0") for _ in range(MIT_MOTOR_NUM)
        ]
        self.var_mit_iq: list[tk.StringVar] = [
            tk.StringVar(value="0.0") for _ in range(MIT_MOTOR_NUM)
        ]

        self._cap = MotionCapture()
        self._setup_style()
        self._build_ui()
        self._on_iap_motor()
        self._on_link_mode()
        self._refresh_ports()
        self._sync_action_buttons()
        self.after(80, self._poll_ota_ui)
        self.after(LINK_WATCH_MS, self._watch_link)
        self.protocol("WM_DELETE_WINDOW", self._on_close)

        if serial is None:
            pass

    def _setup_style(self) -> None:
        style = ttk.Style(self)
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        font_ui = ("Segoe UI", 10)
        font_title = ("Segoe UI", 13, "bold")
        style.configure(".", background=BG, foreground=INK, font=font_ui)
        style.configure("TFrame", background=BG)
        style.configure("Card.TFrame", background=CARD)
        style.configure("Header.TFrame", background=HEADER)
        style.configure("Header.TLabel", background=HEADER, foreground="#F8FAFC", font=font_title)
        style.configure("Sub.TLabel", background=HEADER, foreground="#94A3B8", font=("Segoe UI", 9))
        style.configure("TLabel", background=BG, foreground=INK)
        style.configure("Muted.TLabel", background=CARD, foreground=MUTED, font=("Segoe UI", 9))
        style.configure("Card.TLabel", background=CARD, foreground=INK)
        style.configure("Card.TLabelframe", background=CARD, foreground=INK, relief="flat")
        style.configure("Card.TLabelframe.Label", background=CARD, foreground=ACCENT, font=("Segoe UI", 10, "bold"))
        style.configure("TNotebook", background=BG, borderwidth=0)
        style.configure("TNotebook.Tab", padding=(16, 8), font=("Segoe UI", 10, "bold"))
        style.map("TNotebook.Tab", background=[("selected", CARD)], foreground=[("selected", ACCENT)])
        style.configure("TButton", padding=(10, 5), font=font_ui)
        style.configure("Accent.TButton", background=ACCENT, foreground="#FFFFFF")
        style.map("Accent.TButton", background=[("active", "#1D4ED8"), ("disabled", "#93C5FD")])
        style.configure("TEntry", fieldbackground="#F8FAFC", padding=3)
        style.configure("TCombobox", padding=3)
        style.configure("Status.TFrame", background="#E2E8F0")
        style.configure("Status.TLabel", background="#E2E8F0", foreground=INK, font=("Segoe UI", 9))
        style.configure(
            "Green.Horizontal.TProgressbar",
            troughcolor="#E2E8F0",
            background="#22C55E",
            lightcolor="#22C55E",
            darkcolor="#16A34A",
            bordercolor="#E2E8F0",
        )
        style.configure(
            "Telem.Treeview",
            background=TELEM_ROW_EVEN,
            foreground=INK,
            fieldbackground=TELEM_ROW_EVEN,
            rowheight=30,
            font=TELEM_FONT,
            borderwidth=0,
            relief="flat",
        )
        style.configure(
            "Telem.Treeview.Heading",
            background=TELEM_HEAD_BG,
            foreground=TELEM_HEAD_FG,
            font=TELEM_FONT_HEAD,
            relief="flat",
            padding=(10, 8),
        )
        style.map(
            "Telem.Treeview",
            background=[("selected", TELEM_SEL_BG)],
            foreground=[("selected", INK)],
        )
        style.map(
            "Telem.Treeview.Heading",
            background=[("active", "#334155")],
            foreground=[("active", TELEM_HEAD_FG)],
        )
        style.configure(
            "RxHz.TLabel",
            background=CARD,
            foreground=OK,
            font=("Segoe UI", 12, "bold"),
        )
        style.configure("BoardChip.TFrame", background=CHIP)
        style.configure(
            "BoardCap.TLabel",
            background=CHIP,
            foreground=MUTED,
            font=("Segoe UI", 9),
        )
        style.configure(
            "BoardVal.TLabel",
            background=CHIP,
            foreground=INK,
            font=("Segoe UI", 10, "bold"),
        )
        style.configure(
            "BoardValMuted.TLabel",
            background=CHIP,
            foreground=TELEM_WAIT_FG,
            font=("Segoe UI", 10, "bold"),
        )

    def _build_ui(self) -> None:
        header = ttk.Frame(self, style="Header.TFrame")
        header.pack(fill=tk.X)
        inner = ttk.Frame(header, style="Header.TFrame")
        inner.pack(fill=tk.X, padx=16, pady=12)
        ttk.Label(inner, text="A3 灵巧手  ·  USB / ETH", style="Header.TLabel").pack(side=tk.LEFT)
        ttk.Label(
            inner,
            text="下行 AA55    单点 0x21~0x25    ETH TCP 5001 与 USB 同协议    H7 OTA 仅 USB    电机 IAP 走 APP",
            style="Sub.TLabel",
        ).pack(side=tk.LEFT, padx=16)
        self.var_led = tk.StringVar(value="●  未连接")
        self.lbl_led = tk.Label(
            inner,
            textvariable=self.var_led,
            bg=HEADER,
            fg="#F87171",
            font=("Segoe UI", 10, "bold"),
        )
        self.lbl_led.pack(side=tk.RIGHT)

        bar = ttk.Frame(self, style="Card.TFrame")
        bar.pack(fill=tk.X, padx=12, pady=(12, 0))
        row = ttk.Frame(bar, style="Card.TFrame")
        row.pack(fill=tk.X, padx=12, pady=10)
        ttk.Label(row, text="传输", style="Card.TLabel").pack(side=tk.LEFT)
        self.var_link = tk.StringVar(value="USB")
        self.cmb_link = ttk.Combobox(
            row,
            textvariable=self.var_link,
            values=("USB", "ETH"),
            width=6,
            state="readonly",
        )
        self.cmb_link.pack(side=tk.LEFT, padx=(8, 4))
        self.cmb_link.bind("<<ComboboxSelected>>", lambda _e: self._on_link_mode())
        ttk.Label(row, text="端口", style="Card.TLabel").pack(side=tk.LEFT, padx=(8, 0))
        self.var_port = tk.StringVar()
        self.cmb_port = ttk.Combobox(row, textvariable=self.var_port, width=36)
        self.cmb_port.pack(side=tk.LEFT, padx=8, fill=tk.X, expand=True)
        self.var_eth_ip = tk.StringVar(value=ETH_DEFAULT_IP)
        self.ent_eth_ip = ttk.Entry(row, textvariable=self.var_eth_ip, width=22)
        self.btn_refresh = ttk.Button(row, text="刷新", command=self._on_refresh_clicked)
        self.btn_refresh.pack(side=tk.LEFT, padx=4)
        self.btn_connect = ttk.Button(row, text="连接", style="Accent.TButton", command=self._on_connect)
        self.btn_connect.pack(side=tk.LEFT, padx=4)
        self.btn_disconnect = ttk.Button(row, text="断开", command=self._on_disconnect, state=tk.DISABLED)
        self.btn_disconnect.pack(side=tk.LEFT)

        self.nb = ttk.Notebook(self)
        self.nb.pack(fill=tk.BOTH, expand=True, padx=12, pady=12)
        self.tab_down = ttk.Frame(self.nb, style="TFrame")
        self.tab_sp = ttk.Frame(self.nb, style="TFrame")
        self.tab_up = ttk.Frame(self.nb, style="TFrame")
        self.tab_touch = ttk.Frame(self.nb, style="TFrame")
        self.tab_ota = ttk.Frame(self.nb, style="TFrame")
        self.tab_iap = ttk.Frame(self.nb, style="TFrame")
        self.nb.add(self.tab_down, text="  下行控制  ")
        self.nb.add(self.tab_sp, text="  单点命令  ")
        self.nb.add(self.tab_up, text="  上行遥测  ")
        self.nb.add(self.tab_touch, text="  五指触觉  ")
        self.nb.add(self.tab_ota, text="  固件升级  ")
        self.nb.add(self.tab_iap, text="  电机升级  ")

        self._build_downlink_tab(self._scrollable_tab(self.tab_down))
        self._sp_action_buttons = ()
        self.var_sp_pos_kp = tk.StringVar(value="0")
        self.var_sp_pos_ki = tk.StringVar(value="0")
        self.var_sp_pos_kd = tk.StringVar(value="0")
        self.var_sp_id_kp = tk.StringVar(value="0")
        self.var_sp_id_ki = tk.StringVar(value="0")
        self.var_sp_id_kd = tk.StringVar(value="0")
        self.var_sp_iq_kp = tk.StringVar(value="0")
        self.var_sp_iq_ki = tk.StringVar(value="0")
        self.var_sp_iq_kd = tk.StringVar(value="0")
        self._build_when_shown(self.tab_sp, lambda: self._build_spcmd_tab(self._scrollable_tab(self.tab_sp)))
        self._build_uplink_tab(self.tab_up)
        self._build_when_shown(self.tab_touch, lambda: self._build_touch_tab(self._scrollable_tab(self.tab_touch)))
        self._build_ota_tab(self.tab_ota)
        self._build_iap_tab(self.tab_iap)

        status = ttk.Frame(self, style="Status.TFrame")
        status.pack(fill=tk.X, side=tk.BOTTOM)
        self.var_status = tk.StringVar(
            value="就绪    seq=0    TX=0    RX=0  — Hz    运行 00:00:00    下行 108B"
        )
        ttk.Label(status, textvariable=self.var_status, style="Status.TLabel").pack(
            side=tk.LEFT, padx=12, pady=6
        )

    def _build_when_shown(self, tab, build):
        if not getattr(type(self), "defer_secondary_pages", False):
            build()
            return

        def shown(event):
            if event.widget is tab:
                tab.unbind("<Map>", binding)
                build()
        binding = tab.bind("<Map>", shown, add="+")

    def _scrollable_tab(self, parent) -> ttk.Frame:
        holder = ttk.Frame(parent)
        holder.pack(fill=tk.BOTH, expand=True)
        canvas = tk.Canvas(holder, bg=BG, highlightthickness=0, bd=0)
        vsb = ttk.Scrollbar(holder, orient=tk.VERTICAL, command=canvas.yview)
        inner = ttk.Frame(canvas, style="TFrame")
        win = canvas.create_window((0, 0), window=inner, anchor="nw")

        def _inner_cfg(_event=None) -> None:
            canvas.configure(scrollregion=canvas.bbox("all") or (0, 0, 0, 0))

        def _canvas_cfg(event) -> None:
            canvas.itemconfigure(win, width=max(event.width, 1))

        inner.bind("<Configure>", _inner_cfg)
        canvas.bind("<Configure>", _canvas_cfg)
        canvas.configure(yscrollcommand=vsb.set)
        canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        vsb.pack(side=tk.RIGHT, fill=tk.Y)

        def _wheel(event) -> Optional[str]:
            try:
                if not canvas.winfo_ismapped():
                    return None
                x, y = canvas.winfo_pointerxy()
                wx, wy = canvas.winfo_rootx(), canvas.winfo_rooty()
                if wx <= x < wx + canvas.winfo_width() and wy <= y < wy + canvas.winfo_height():
                    canvas.yview_scroll(int(-event.delta / 120), "units")
                    return "break"
            except tk.TclError:
                return None
            return None

        canvas.bind_all("<MouseWheel>", _wheel, add="+")
        return inner

    def _build_downlink_tab(self, parent) -> None:
        motors = ttk.Frame(parent)
        motors.pack(fill=tk.X, padx=4, pady=4)
        def motor_cards():
            self._build_can12_card(motors, "CAN1  ·  自研", base=0)
            self._build_can12_card(motors, "CAN2  ·  自研", base=8)
            self._build_can3_card(motors)
        self._build_when_shown(self.tab_down, motor_cards)

        ops = ttk.Frame(parent, style="Card.TFrame")
        ops.pack(fill=tk.X, padx=4, pady=(8, 4))
        row = ttk.Frame(ops, style="Card.TFrame")
        row.pack(fill=tk.X, padx=12, pady=10)
        ttk.Label(row, text="发送频率", style="Card.TLabel").pack(side=tk.LEFT)
        self.var_rate = tk.StringVar(value="500")
        ttk.Combobox(
            row,
            textvariable=self.var_rate,
            values=("10", "50", "100", "200", "500", "1000"),
            width=8,
            state="readonly",
        ).pack(side=tk.LEFT, padx=8)
        ttk.Label(row, text="Hz", style="Muted.TLabel").pack(side=tk.LEFT)
        self.var_tx_hz = tk.StringVar(value="实际 — Hz")
        ttk.Label(row, textvariable=self.var_tx_hz, style="Muted.TLabel").pack(side=tk.LEFT, padx=12)
        self.btn_once = ttk.Button(row, text="单次到达", style="Accent.TButton", command=self._on_send_once)
        self.btn_once.pack(side=tk.LEFT, padx=12)
        self.btn_stream = ttk.Button(row, text="开始连续", command=self._on_stream_toggle)
        self.btn_stream.pack(side=tk.LEFT, padx=4)
        ttk.Button(row, text="全部置零", command=self._on_zero).pack(side=tk.LEFT, padx=8)
        ttk.Button(row, text="清空日志", command=self._clear_log).pack(side=tk.RIGHT)

        row2 = ttk.Frame(ops, style="Card.TFrame")
        row2.pack(fill=tk.X, padx=12, pady=(0, 10))
        ttk.Label(row2, text="波形", style="Card.TLabel").pack(side=tk.LEFT)
        self.var_wave = tk.StringVar(value="正弦")
        ttk.Combobox(
            row2,
            textvariable=self.var_wave,
            values=("保持", "正弦"),
            width=6,
            state="readonly",
        ).pack(side=tk.LEFT, padx=8)
        ttk.Label(row2, text="模式", style="Card.TLabel").pack(side=tk.LEFT, padx=(12, 0))
        self.var_sine_mode = tk.StringVar(value="单次")
        ttk.Combobox(
            row2,
            textvariable=self.var_sine_mode,
            values=("单次", "循环往复"),
            width=10,
            state="readonly",
        ).pack(side=tk.LEFT, padx=8)
        ttk.Label(row2, text="运动周期", style="Card.TLabel").pack(side=tk.LEFT, padx=(12, 0))
        self.var_sine_period = tk.StringVar(value="2.0")
        ttk.Entry(row2, textvariable=self.var_sine_period, width=7).pack(side=tk.LEFT, padx=8)
        ttk.Label(
            row2,
            text="s（单次：单程时间；循环往复：往返周期。速度限制可能延长时间）",
            style="Muted.TLabel",
        ).pack(side=tk.LEFT)

        row3 = ttk.Frame(ops, style="Card.TFrame")
        row3.pack(fill=tk.X, padx=12, pady=(0, 8))
        self.var_downlink_linear_speed = tk.StringVar(value="10")
        self.var_downlink_rotary_speed = tk.StringVar(value="10")
        ttk.Label(row3, text="直线峰值上限 mm/s", style="Card.TLabel").pack(side=tk.LEFT)
        ttk.Entry(row3, textvariable=self.var_downlink_linear_speed, width=8).pack(side=tk.LEFT, padx=8)
        ttk.Label(row3, text="旋转峰值上限 °/s（输出轴）", style="Card.TLabel").pack(side=tk.LEFT, padx=(12, 0))
        ttk.Entry(row3, textvariable=self.var_downlink_rotary_speed, width=8).pack(side=tk.LEFT, padx=8)
        ttk.Button(row3, text="保存为启动配置", command=self._save_downlink_initial_config).pack(side=tk.LEFT, padx=12)
        self.var_downlink_config_status = tk.StringVar(value="默认速度：10 mm/s、10°/s")
        ttk.Label(row3, textvariable=self.var_downlink_config_status, style="Muted.TLabel").pack(side=tk.LEFT, padx=8)
        ttk.Label(ops, text="新速度在下一次位置过渡时生效；运动时间不足时自动延长。启动配置保存本页参数，下次打开恢复，不自动发送。",
                  style="Muted.TLabel").pack(anchor="w", padx=12, pady=(0, 10))
        ttk.Label(ops, text="正弦＋单次：半余弦到达目标，“开始连续”到达后持续保持；正弦＋循环往复：“开始连续”在当前位置与目标间往返。“单次到达”按钮始终只走一程后停止发包。保持模式到达后持续发目标，修改目标将重新过渡；转速和前馈保持框值。",
                  wraplength=1150, style="Muted.TLabel").pack(anchor="w", padx=12, pady=(0, 10))

        log_f = ttk.LabelFrame(parent, text="日志", style="Card.TLabelframe", padding=8)
        log_f.pack(fill=tk.BOTH, expand=True, padx=4, pady=(0, 4))
        self.log = tk.Text(
            log_f,
            height=7,
            wrap=tk.WORD,
            state=tk.DISABLED,
            bg="#F8FAFC",
            fg=INK,
            relief=tk.FLAT,
            font=("Consolas", 9),
        )
        sb = ttk.Scrollbar(log_f, command=self.log.yview)
        self.log.configure(yscrollcommand=sb.set)
        self.log.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        sb.pack(side=tk.RIGHT, fill=tk.Y)
        self._load_downlink_initial_config()

    def _sp_add_float_row(self, parent, items: list[tuple[str, tk.StringVar, str]]) -> None:
        row = ttk.Frame(parent, style="Card.TFrame")
        row.pack(fill=tk.X, pady=3)
        for label, var, unit in items:
            ttk.Label(row, text=label, style="Muted.TLabel").pack(side=tk.LEFT, padx=(0, 4))
            ttk.Entry(row, textvariable=var, width=9).pack(side=tk.LEFT)
            ttk.Label(row, text=unit, style="Muted.TLabel").pack(side=tk.LEFT, padx=(2, 14))

    def _build_spcmd_tab(self, parent) -> None:
        hint = ttk.Frame(parent, style="Card.TFrame")
        hint.pack(fill=tk.X, padx=4, pady=4)
        sp_hint = ttk.Label(
            hint,
            text="自研电机单点：0x21 使能/断电（可本总线、本总线直线/旋转或全手）、0x22 回零（单台或本总线直线/旋转）、"
            "0x23 位置 PID、0x24 电流 PID、0x25 开环往复。"
            " 无 USB 应答，看「上行遥测」。立刻转 CAN，不进 1 kHz 批量。IAP 期间 H7 丢弃。16/20mm MIT 不走本页。",
            style="Muted.TLabel",
            wraplength=760,
        )
        sp_hint.pack(anchor=tk.W, padx=12, pady=10)
        hint.bind(
            "<Configure>",
            lambda e: sp_hint.configure(wraplength=max(320, e.width - 32)),
        )

        tgt = ttk.LabelFrame(parent, text="目标", style="Card.TLabelframe", padding=8)
        tgt.pack(fill=tk.X, padx=4, pady=4)
        row = ttk.Frame(tgt, style="Card.TFrame")
        row.pack(fill=tk.X)
        ttk.Label(row, text="槽位", style="Card.TLabel").pack(side=tk.LEFT)
        self._sp_slot_labels = [iap_motor_label(i) for i in range(SELF_MOTOR_NUM)]
        self.var_sp_motor = tk.StringVar(value=self._sp_slot_labels[0])
        self.cmb_sp_motor = ttk.Combobox(
            row,
            textvariable=self.var_sp_motor,
            values=self._sp_slot_labels,
            width=36,
            state="readonly",
        )
        self.cmb_sp_motor.pack(side=tk.LEFT, padx=8)
        ttk.Label(row, text="范围", style="Card.TLabel").pack(side=tk.LEFT, padx=(12, 0))
        self.var_sp_scope = tk.StringVar(value=SP_SCOPE_CUR)
        ttk.Combobox(
            row,
            textvariable=self.var_sp_scope,
            values=SP_SCOPE_VALUES,
            width=16,
            state="readonly",
        ).pack(side=tk.LEFT, padx=8)
        self.var_sp_map = tk.StringVar(value="")
        ttk.Label(row, textvariable=self.var_sp_map, style="Muted.TLabel").pack(side=tk.LEFT, padx=8)
        self.cmb_sp_motor.bind("<<ComboboxSelected>>", lambda _e: self._on_sp_motor())
        self._on_sp_motor()

        pwr = ttk.LabelFrame(parent, text="使能 / 断电  ·  0x21 → CAN 0x221", style="Card.TLabelframe", padding=8)
        pwr.pack(fill=tk.X, padx=4, pady=4)
        row = ttk.Frame(pwr, style="Card.TFrame")
        row.pack(fill=tk.X)
        ttk.Label(row, text="驱动", style="Card.TLabel").pack(side=tk.LEFT)
        self.var_sp_drv = tk.StringVar(value="全部")
        ttk.Combobox(
            row,
            textvariable=self.var_sp_drv,
            values=tuple(n for n, _ in PWR_DRV_LABELS),
            width=8,
            state="readonly",
        ).pack(side=tk.LEFT, padx=8)
        self.btn_sp_en = ttk.Button(row, text="使能", style="Accent.TButton", command=lambda: self._sp_pwr(1))
        self.btn_sp_en.pack(side=tk.LEFT, padx=(12, 0))
        self.btn_sp_dis = ttk.Button(row, text="断电", command=lambda: self._sp_pwr(2))
        self.btn_sp_dis.pack(side=tk.LEFT, padx=8)
        ttk.Label(
            row,
            text="范围对本命令有效：当前电机 / 本总线 / 本总线直线 / 本总线旋转 / 全手",
            style="Muted.TLabel",
        ).pack(side=tk.LEFT, padx=12)

        home = ttk.LabelFrame(
            parent,
            text="机械回零  ·  0x22 → CAN 0x222（单台或本总线直线/旋转）",
            style="Card.TLabelframe",
            padding=8,
        )
        home.pack(fill=tk.X, padx=4, pady=4)
        row = ttk.Frame(home, style="Card.TFrame")
        row.pack(fill=tk.X)
        ttk.Label(row, text="iq_seek", style="Card.TLabel").pack(side=tk.LEFT)
        self.var_sp_iq_seek = tk.StringVar(value="700")
        ttk.Entry(row, textvariable=self.var_sp_iq_seek, width=9).pack(side=tk.LEFT, padx=8)
        ttk.Label(row, text="码值", style="Muted.TLabel").pack(side=tk.LEFT)
        self.btn_sp_home = ttk.Button(row, text="开始寻零", command=lambda: self._sp_homing(1))
        self.btn_sp_home.pack(side=tk.LEFT, padx=12)
        self.btn_sp_home_rst = ttk.Button(row, text="复位回零态", command=lambda: self._sp_homing(2))
        self.btn_sp_home_rst.pack(side=tk.LEFT, padx=4)
        ttk.Label(
            row,
            text="范围：当前电机 / 本总线直线 / 本总线旋转（同类型共用 iq_seek）",
            style="Muted.TLabel",
        ).pack(side=tk.LEFT, padx=12)

        pos = ttk.LabelFrame(parent, text="位置环 PID  ·  0x23 → CAN 0x223（仅单台）", style="Card.TLabelframe", padding=8)
        pos.pack(fill=tk.X, padx=4, pady=4)
        self._sp_add_float_row(
            pos,
            [("Kp", self.var_sp_pos_kp, ""), ("Ki", self.var_sp_pos_ki, ""), ("Kd", self.var_sp_pos_kd, "")],
        )
        row = ttk.Frame(pos, style="Card.TFrame")
        row.pack(fill=tk.X, pady=(4, 0))
        self.btn_sp_pos = ttk.Button(row, text="下发位置 PID", command=self._sp_pos_pid)
        self.btn_sp_pos.pack(side=tk.LEFT)

        cur = ttk.LabelFrame(parent, text="电流环 Id/Iq PID  ·  0x24 → CAN 0x224（仅单台）", style="Card.TLabelframe", padding=8)
        cur.pack(fill=tk.X, padx=4, pady=4)
        self._sp_add_float_row(
            cur,
            [("Id Kp", self.var_sp_id_kp, ""), ("Id Ki", self.var_sp_id_ki, ""), ("Id Kd", self.var_sp_id_kd, "")],
        )
        self._sp_add_float_row(
            cur,
            [("Iq Kp", self.var_sp_iq_kp, ""), ("Iq Ki", self.var_sp_iq_ki, ""), ("Iq Kd", self.var_sp_iq_kd, "")],
        )
        row = ttk.Frame(cur, style="Card.TFrame")
        row.pack(fill=tk.X, pady=(4, 0))
        self.btn_sp_cur = ttk.Button(row, text="下发电流 PID", command=self._sp_cur_pid)
        self.btn_sp_cur.pack(side=tk.LEFT)

        spin = ttk.LabelFrame(parent, text="开环往复  ·  0x25 → CAN 0x225（仅单台）", style="Card.TLabelframe", padding=8)
        spin.pack(fill=tk.X, padx=4, pady=4)
        self.var_sp_spin_freq = tk.StringVar(value="5")
        self.var_sp_spin_half = tk.StringVar(value="1")
        self._sp_add_float_row(
            spin,
            [("电频率", self.var_sp_spin_freq, "Hz"), ("单向时间", self.var_sp_spin_half, "s")],
        )
        row = ttk.Frame(spin, style="Card.TFrame")
        row.pack(fill=tk.X, pady=(4, 0))
        self.btn_sp_spin_start = ttk.Button(
            row, text="开始往复", style="Accent.TButton", command=lambda: self._sp_open_spin(1)
        )
        self.btn_sp_spin_start.pack(side=tk.LEFT)
        self.btn_sp_spin_stop = ttk.Button(row, text="停止", command=lambda: self._sp_open_spin(2))
        self.btn_sp_spin_stop.pack(side=tk.LEFT, padx=8)
        self._sp_action_buttons = (self.btn_sp_en, self.btn_sp_dis, self.btn_sp_home,
                                   self.btn_sp_home_rst, self.btn_sp_pos, self.btn_sp_cur,
                                   self.btn_sp_spin_start, self.btn_sp_spin_stop)
        if getattr(self, "_ext_ready", False):
            self._sync_action_buttons()
        ttk.Label(
            row,
            text="+|f| Hz 转 half_s，再 −|f| Hz 转 half_s，循环。状态看遥测「回零/θ」。",
            style="Muted.TLabel",
        ).pack(side=tk.LEFT, padx=12)

    def _telem_row_tags(self, index: int, status: str) -> tuple[str, str]:
        zebra = "odd" if (index % 2) else "even"
        return (zebra, status)

    def _add_board_metric(
        self, parent, caption: str, accent: str
    ) -> tuple[tk.StringVar, ttk.Label]:
        cell = ttk.Frame(parent, style="BoardChip.TFrame")
        cell.pack(side=tk.LEFT, padx=(0, 20))
        tk.Label(
            cell, text="●", fg=accent, bg=CHIP, font=("Segoe UI", 8), bd=0
        ).pack(side=tk.LEFT)
        ttk.Label(cell, text=caption, style="BoardCap.TLabel").pack(side=tk.LEFT, padx=(4, 6))
        var = tk.StringVar(value="—")
        lbl = ttk.Label(cell, textvariable=var, style="BoardValMuted.TLabel")
        lbl.pack(side=tk.LEFT)
        return var, lbl

    def _add_board_state_chip(self, parent) -> None:
        self.lbl_board_badge = tk.Label(
            parent,
            textvariable=self.var_board_state,
            bg="#E2E8F0",
            fg=TELEM_WAIT_FG,
            font=("Segoe UI", 9, "bold"),
            padx=8,
            pady=1,
        )
        self.lbl_board_badge.pack(side=tk.RIGHT)

    def _set_board_metric(self, var: tk.StringVar, lbl: ttk.Label, text: str) -> None:
        var.set(text)
        empty = text == "—"
        lbl.configure(style="BoardValMuted.TLabel" if empty else "BoardVal.TLabel")

    def _set_board_link_state(self, kind: str) -> None:
        text, bg, fg, _accent = BOARD_STATE_STYLE.get(kind, BOARD_STATE_STYLE["wait"])
        self.var_board_state.set(text)
        if hasattr(self, "lbl_board_badge"):
            self.lbl_board_badge.configure(bg=bg, fg=fg)

    def _build_uplink_tab(self, parent) -> None:
        hint = ttk.Frame(parent, style="Card.TFrame")
        hint.pack(fill=tk.X, padx=4, pady=(4, 0))
        self.lbl_telem_hint = ttk.Label(
            hint,
            text="FUN=0x02 · 自研 18 槽 + CAN3 外置状态 0x706/0x70A（同包末 40B，位置/转速为输出轴÷50）。"
            "FUN=0x03 · H7 板级 NTC_C / NTC_B / VIN24。超时仍显示最后一拍。",
            style="Muted.TLabel",
            wraplength=760,
        )
        self.lbl_telem_hint.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=16, pady=12)
        self.var_rx_hz = tk.StringVar(value="接收 — Hz")
        self.lbl_rx_hz = ttk.Label(hint, textvariable=self.var_rx_hz, style="RxHz.TLabel")
        self.lbl_rx_hz.pack(side=tk.RIGHT, padx=16, pady=12)
        hint.bind(
            "<Configure>",
            lambda e: self.lbl_telem_hint.configure(wraplength=max(320, e.width - 220)),
        )

        board = ttk.Frame(parent, style="BoardChip.TFrame")
        board.pack(fill=tk.X, padx=4, pady=(2, 0))
        chips = ttk.Frame(board, style="BoardChip.TFrame")
        chips.pack(fill=tk.X, padx=12, pady=6)
        ttk.Label(chips, text="H7  0x03", style="BoardCap.TLabel").pack(side=tk.LEFT, padx=(0, 16))
        self.var_board_state = tk.StringVar(value="等待")
        self._add_board_state_chip(chips)
        self.var_board_ntc_c, self.lbl_board_ntc_c = self._add_board_metric(
            chips, "NTC_C", CHIP_NTC
        )
        self.var_board_ntc_b, self.lbl_board_ntc_b = self._add_board_metric(
            chips, "NTC_B", CHIP_NTC
        )
        self.var_board_vin24, self.lbl_board_vin24 = self._add_board_metric(
            chips, "VIN24", CHIP_VIN
        )
        self._set_board_link_state("wait")

        cap = ttk.LabelFrame(parent, text="运动轨迹采集", style="Card.TLabelframe", padding=8)
        cap.pack(fill=tk.X, padx=4, pady=(4, 0))
        cap_row = ttk.Frame(cap, style="Card.TFrame")
        cap_row.pack(fill=tk.X)
        ttk.Label(cap_row, text="目录", style="Card.TLabel").pack(side=tk.LEFT)
        self.var_cap_dir = tk.StringVar(value=str(Path.home() / "A3_captures"))
        ttk.Entry(cap_row, textvariable=self.var_cap_dir, width=42).pack(side=tk.LEFT, padx=6)
        ttk.Button(cap_row, text="浏览", command=self._on_cap_browse).pack(side=tk.LEFT)
        ttk.Label(cap_row, text="名称", style="Card.TLabel").pack(side=tk.LEFT, padx=(12, 0))
        self.var_cap_name = tk.StringVar(value="capture")
        ttk.Entry(cap_row, textvariable=self.var_cap_name, width=16).pack(side=tk.LEFT, padx=6)
        self.btn_cap_start = ttk.Button(cap_row, text="开始录制", command=self._on_cap_start)
        self.btn_cap_start.pack(side=tk.LEFT, padx=(8, 0))
        self.btn_cap_stop = ttk.Button(cap_row, text="停止并保存", command=self._on_cap_stop, state=tk.DISABLED)
        self.btn_cap_stop.pack(side=tk.LEFT, padx=6)
        self.var_cap_status = tk.StringVar(value="空闲  ·  不改变运动和下发")
        ttk.Label(cap, textvariable=self.var_cap_status, style="Muted.TLabel").pack(anchor=tk.W, pady=(6, 0))

        cols = ("bus", "slot", "kind", "id", "home", "pos", "pref", "iq", "iqref", "grav", "temp", "prot", "state")
        wrap = ttk.Frame(parent, style="Card.TFrame")
        wrap.pack(fill=tk.BOTH, expand=True, padx=4, pady=4)
        tree = ttk.Treeview(wrap, columns=cols, show="headings", height=20, style="Telem.Treeview")
        headings = (
            ("bus", "总线"),
            ("slot", "槽位"),
            ("kind", "类型"),
            ("id", "对象"),
            ("home", "回零 / θ"),
            ("pos", "位置"),
            ("pref", "位置参考"),
            ("iq", "Iq"),
            ("iqref", "Iq 参考"),
            ("grav", "重力 Iq"),
            ("temp", "MCU ℃"),
            ("prot", "保护"),
            ("state", "状态"),
        )
        for key, title in headings:
            tree.heading(key, text=title, anchor=tk.CENTER)
        ident = (("bus", 88), ("slot", 72), ("kind", 72), ("prot", 96), ("state", 88))
        for key, w in ident:
            tree.column(key, width=w, minwidth=64, stretch=False, anchor=tk.CENTER)
        tree.column("id", width=140, minwidth=110, stretch=True, anchor=tk.CENTER)
        for key in ("home", "pos", "pref", "iq", "iqref", "grav", "temp"):
            tree.column(key, width=120, minwidth=96, stretch=True, anchor=tk.CENTER)
        sb_y = ttk.Scrollbar(wrap, orient=tk.VERTICAL, command=tree.yview)
        sb_x = ttk.Scrollbar(wrap, orient=tk.HORIZONTAL, command=tree.xview)
        tree.configure(yscrollcommand=sb_y.set, xscrollcommand=sb_x.set)
        tree.grid(row=0, column=0, sticky="nsew", padx=(8, 0), pady=(8, 0))
        sb_y.grid(row=0, column=1, sticky="ns", pady=(8, 0), padx=(0, 8))
        sb_x.grid(row=1, column=0, sticky="ew", padx=(8, 0), pady=(0, 8))
        wrap.grid_rowconfigure(0, weight=1)
        wrap.grid_columnconfigure(0, weight=1)

        tree.tag_configure("even", background=TELEM_ROW_EVEN)
        tree.tag_configure("odd", background=TELEM_ROW_ODD)
        tree.tag_configure("online", foreground=TELEM_ONLINE_FG, font=TELEM_FONT_BOLD)
        tree.tag_configure("stale", foreground=TELEM_STALE_FG, font=TELEM_FONT)
        tree.tag_configure("wait", foreground=TELEM_WAIT_FG, font=TELEM_FONT)

        dash = ("—", "—", "—", "—", "—", "—", "—", "—", "等待")
        rows = []
        for base, bus in ((0, "CAN1"), (8, "CAN2")):
            for i in range(8):
                slot = base + i
                rows.append(
                    (bus, f"#{slot:02d}", self_slot_kind(slot), f"自研 M{i + 1}") + dash
                )
        rows.append(("CAN3", "#16", self_slot_kind(16), "自研 M1") + dash)
        rows.append(("CAN3", "#17", self_slot_kind(17), "自研 M2") + dash)
        rows.append(("CAN3", "MIT", "旋转", "外置 16/20mm M1  0x706") + dash)
        rows.append(("CAN3", "MIT", "旋转", "外置 16/20mm M2  0x70A") + dash)
        self._uplink_iids = []
        for i, row in enumerate(rows):
            status = "wait"
            iid = tree.insert("", tk.END, values=row, tags=self._telem_row_tags(i, status))
            self._uplink_iids.append(iid)
        self.uplink_tree = tree

    def _build_touch_tab(self, parent) -> None:
        ops = ttk.LabelFrame(parent, text="命令  ·  FUN 0x30", style="Card.TLabelframe", padding=8)
        ops.pack(fill=tk.X, padx=4, pady=4)
        row = ttk.Frame(ops, style="Card.TFrame")
        row.pack(fill=tk.X)
        ttk.Label(row, text="目标", style="Card.TLabel").pack(side=tk.LEFT)
        self.var_touch_src = tk.StringVar(value=TOUCH_FINGER_NAME[0])
        ttk.Combobox(
            row,
            textvariable=self.var_touch_src,
            values=TOUCH_SLOT_NAME + ("全部手指",),
            width=18,
            state="readonly",
        ).pack(side=tk.LEFT, padx=8)
        ttk.Label(row, text="模式", style="Card.TLabel").pack(side=tk.LEFT, padx=(16, 0))
        self.var_touch_mode = tk.StringVar(value="法向力")
        ttk.Combobox(
            row,
            textvariable=self.var_touch_mode,
            values=("ADC", "法向力", "法向+切向"),
            width=10,
            state="readonly",
        ).pack(side=tk.LEFT, padx=8)
        ttk.Label(row, text="频率", style="Card.TLabel").pack(side=tk.LEFT, padx=(16, 0))
        self.var_touch_freq = tk.StringVar(value="50")
        ttk.Combobox(
            row,
            textvariable=self.var_touch_freq,
            values=("50", "60", "80", "100"),
            width=6,
            state="readonly",
        ).pack(side=tk.LEFT, padx=8)
        ttk.Label(row, text="Hz", style="Muted.TLabel").pack(side=tk.LEFT)
        ttk.Button(row, text="查询信息", command=self._touch_query).pack(side=tk.LEFT, padx=(16, 4))
        ttk.Button(row, text="设模式", style="Accent.TButton", command=self._touch_set_mode).pack(
            side=tk.LEFT, padx=4
        )
        ttk.Button(row, text="设频率", command=self._touch_set_freq).pack(side=tk.LEFT, padx=4)

        row_fingers = ttk.Frame(parent)
        row_fingers.pack(fill=tk.X, padx=4, pady=(0, 4))
        self._touch_state: list[tk.StringVar] = []
        self._touch_meta: list[tk.StringVar] = []
        self._touch_ack_var: list[tk.StringVar] = []
        self._touch_part: list[list[tk.StringVar]] = []
        self._touch_cv: list[list[tk.Canvas]] = []
        for i in range(TOUCH_FINGER_NUM):
            card = ttk.LabelFrame(
                row_fingers, text=TOUCH_FINGER_NAME[i], style="Card.TLabelframe", padding=6
            )
            card.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=3)
            st = tk.StringVar(value="等待")
            meta = tk.StringVar(value="seq=—")
            ack = tk.StringVar(value="应答 —")
            self._touch_state.append(st)
            self._touch_meta.append(meta)
            self._touch_ack_var.append(ack)
            ttk.Label(card, textvariable=st, style="Card.TLabel").pack(anchor=tk.W)
            ttk.Label(card, textvariable=meta, style="Muted.TLabel").pack(anchor=tk.W)
            ttk.Label(card, textvariable=ack, style="Muted.TLabel").pack(anchor=tk.W, pady=(0, 4))
            part_vars: list[tk.StringVar] = []
            part_cv: list[tk.Canvas] = []
            for p in TOUCH_PART_SLOTS[i]:
                pv = tk.StringVar(value=f"{TOUCH_PART_NAME[p]}  —")
                part_vars.append(pv)
                ttk.Label(card, textvariable=pv, style="Muted.TLabel").pack(anchor=tk.W)
                cv = tk.Canvas(
                    card,
                    width=TOUCH_HEAT_PX,
                    height=TOUCH_HEAT_PX,
                    bg="#E2E8F0",
                    highlightthickness=0,
                )
                cv.pack(anchor=tk.W, pady=(1, 4))
                part_cv.append(cv)
            self._touch_part.append(part_vars)
            self._touch_cv.append(part_cv)

        row_bottom = ttk.Frame(parent)
        row_bottom.pack(fill=tk.BOTH, expand=True, padx=4, pady=(0, 4))
        palm = ttk.LabelFrame(
            row_bottom, text=TOUCH_PALM_NAME, style="Card.TLabelframe", padding=6
        )
        palm.pack(side=tk.LEFT, fill=tk.Y, padx=(3, 6))
        st = tk.StringVar(value="等待")
        meta = tk.StringVar(value="seq=—")
        ack = tk.StringVar(value="应答 —")
        self._touch_state.append(st)
        self._touch_meta.append(meta)
        self._touch_ack_var.append(ack)
        ttk.Label(palm, textvariable=st, style="Card.TLabel").pack(anchor=tk.W)
        ttk.Label(palm, textvariable=meta, style="Muted.TLabel").pack(anchor=tk.W)
        ttk.Label(palm, textvariable=ack, style="Muted.TLabel").pack(anchor=tk.W, pady=(0, 4))
        pv = tk.StringVar(value="阵列  —")
        self._touch_part.append([pv])
        ttk.Label(palm, textvariable=pv, style="Muted.TLabel").pack(anchor=tk.W)
        cv = tk.Canvas(
            palm,
            width=TOUCH_HEAT_PALM_PX,
            height=TOUCH_HEAT_PALM_PX,
            bg="#E2E8F0",
            highlightthickness=0,
        )
        cv.pack(anchor=tk.W, pady=(1, 4))
        self._touch_cv.append([cv])

        curve = ttk.LabelFrame(
            row_bottom, text="力曲线  ·  最近 8 s（左旧右新）", style="Card.TLabelframe", padding=8
        )
        curve.pack(fill=tk.BOTH, expand=True, padx=4, pady=(0, 4))
        head = ttk.Frame(curve, style="Card.TFrame")
        head.pack(fill=tk.X, pady=(0, 6))
        ttk.Label(head, text="曲线", style="Card.TLabel").pack(side=tk.LEFT)
        self.var_touch_curve = tk.StringVar(value=TOUCH_FINGER_NAME[0])
        cmb_curve = ttk.Combobox(
            head,
            textvariable=self.var_touch_curve,
            values=TOUCH_SLOT_NAME,
            width=18,
            state="readonly",
        )
        cmb_curve.pack(side=tk.LEFT, padx=8)
        cmb_curve.bind("<<ComboboxSelected>>", lambda _e: self._touch_draw_curve())
        self._touch_curve_leg: list[tk.StringVar] = []
        for i, name in enumerate(TOUCH_PART_NAME):
            sw = tk.Canvas(head, width=18, height=8, bg=CARD, highlightthickness=0)
            sw.pack(side=tk.LEFT, padx=(12, 4))
            sw.create_rectangle(0, 2, 18, 6, fill=TOUCH_PART_COLOR[i], outline="")
            lv = tk.StringVar(value=f"{name}  —")
            self._touch_curve_leg.append(lv)
            ttk.Label(head, textvariable=lv, style="Card.TLabel").pack(side=tk.LEFT)
        self._touch_curve_cv = tk.Canvas(curve, bg="#0F172A", highlightthickness=0, height=220)
        self._touch_curve_cv.pack(fill=tk.BOTH, expand=True)
        self._touch_curve_cv.bind("<Configure>", lambda _e: self._touch_draw_curve())

    def _touch_src_code(self) -> int:
        name = self.var_touch_src.get()
        if name == "全部手指":
            return TOUCH_SRC_ALL
        try:
            return TOUCH_SLOT_NAME.index(name)
        except ValueError:
            return 0

    def _touch_mode_code(self) -> int:
        return {"ADC": 0, "法向力": 1, "法向+切向": 2}.get(self.var_touch_mode.get(), 1)

    def _touch_send(self, src: int, cmd: int, data: bytes = b"") -> None:
        if self._client is None:
            messagebox.showwarning("提示", "未连接")
            return
        frame = pack_touch_cmd(src, cmd, data)
        try:
            self._client.send(frame)
            try:
                self._cap.note_wire(frame, True, None, "touch")
            except Exception:
                pass
            if src == TOUCH_SRC_ALL:
                who = "全部手指"
            elif 0 <= src < len(TOUCH_SLOT_NAME):
                who = TOUCH_SLOT_NAME[src]
            else:
                who = f"src={src}"
            self._log(f"触觉 TX  {who}  cmd=0x{cmd:02X}  {data.hex(' ') if data else '空'}")
        except Exception as exc:
            try:
                self._cap.note_wire(frame, False, str(exc), "touch")
            except Exception:
                pass
            self._log(f"触觉发送失败: {exc}")

    def _touch_query(self) -> None:
        self._touch_send(self._touch_src_code(), TOUCH_CMD_INFO)

    def _touch_set_mode(self) -> None:
        self._touch_send(self._touch_src_code(), TOUCH_CMD_MODE, bytes((self._touch_mode_code(),)))

    def _touch_set_freq(self) -> None:
        try:
            hz = int(self.var_touch_freq.get())
        except ValueError:
            hz = 100
        hz = max(50, min(100, hz))
        self._touch_send(self._touch_src_code(), TOUCH_CMD_FREQ, struct.pack("<H", hz))

    def _touch_draw_heat(self, canvas: tk.Canvas, rows: int, cols: int, vals: list) -> None:
        w = max(int(canvas.winfo_width()), int(canvas.cget("width")), 1)
        h = max(int(canvas.winfo_height()), int(canvas.cget("height")), 1)
        n = 0 if rows <= 0 or cols <= 0 or not vals else min(len(vals), rows * cols)
        key = (rows, cols, n > 0, w, h)
        items = getattr(canvas, "_heat_ids", None)
        if getattr(canvas, "_heat_key", None) != key or not items:
            canvas.delete("all")
            ids: list[int] = []
            if n <= 0:
                ids.append(canvas.create_rectangle(0, 0, w, h, fill="#E2E8F0", outline=""))
            else:
                cw = w / float(cols)
                ch = h / float(rows)
                for r in range(rows):
                    for c in range(cols):
                        ids.append(
                            canvas.create_rectangle(
                                c * cw, r * ch, (c + 1) * cw, (r + 1) * ch,
                                fill="#E2E8F0", outline="",
                            )
                        )
            canvas._heat_ids = ids
            canvas._heat_key = key
            items = ids
        if n <= 0:
            return
        mx = 0.0
        for v in vals[:n]:
            if v is not None and v > mx:
                mx = v
        idx = 0
        for r in range(rows):
            for c in range(cols):
                i = r * cols + c
                v = vals[i] if i < n else None
                if v is None:
                    color = "#CBD5E1"
                elif mx <= 0.0:
                    color = "#94A3B8"
                else:
                    t = min(1.0, float(v) / mx)
                    g = int(230 * (1.0 - t))
                    color = f"#E8{g:02X}40"
                if items[idx] is not None:
                    canvas.itemconfig(items[idx], fill=color)
                idx += 1

    def _touch_curve_src(self) -> int:
        name = self.var_touch_curve.get() if hasattr(self, "var_touch_curve") else ""
        try:
            return TOUCH_SLOT_NAME.index(name)
        except ValueError:
            return 0

    def _touch_draw_curve(self) -> None:
        if not hasattr(self, "_touch_curve_cv"):
            return
        cv = self._touch_curve_cv
        cv.delete("all")
        w = max(int(cv.winfo_width()), 40)
        h = max(int(cv.winfo_height()), 40)
        pad_l, pad_r, pad_t, pad_b = 52, 16, 10, 32
        x0, y0 = pad_l, pad_t
        x1, y1 = w - pad_r, h - pad_b
        if x1 <= x0 + 8 or y1 <= y0 + 8:
            return
        cv.create_rectangle(0, 0, w, h, fill="#0F172A", outline="")
        src = self._touch_curve_src()
        slots = TOUCH_PART_SLOTS[src]
        series: list[list[tuple[float, float]]] = []
        t_hi = 0.0
        ymax = 1.0
        t_first = None
        with self._lock:
            for slot in range(3):
                pts = list(self._touch_hist[src][slot])
                series.append(pts)
                if pts:
                    t_hi = max(t_hi, pts[-1][0])
                    t_first = pts[0][0] if t_first is None else min(t_first, pts[0][0])
                    for _t, v in pts:
                        if v > ymax:
                            ymax = v
        if t_hi <= 0.0:
            t_hi = time.perf_counter()
        if t_first is not None and (t_hi - t_first) < TOUCH_CURVE_S:
            t_lo = t_first
        else:
            t_lo = t_hi - TOUCH_CURVE_S
        ymax = max(1.0, ymax * 1.15)
        span = TOUCH_CURVE_S
        for gy in (0.0, 0.25, 0.5, 0.75, 1.0):
            y = y1 - gy * (y1 - y0)
            cv.create_line(x0, y, x1, y, fill="#1E293B")
            if gy > 0.0:
                cv.create_text(
                    x0 - 6,
                    y,
                    text=f"{ymax * gy:.0f}",
                    fill="#94A3B8",
                    font=("Segoe UI", 8),
                    anchor=tk.E,
                )
        cv.create_text(
            x0 - 6,
            y1,
            text="0",
            fill="#94A3B8",
            font=("Segoe UI", 8),
            anchor=tk.SE,
        )
        for gx in range(5):
            frac = gx / 4.0
            x = x0 + frac * (x1 - x0)
            cv.create_line(x, y0, x, y1, fill="#1E293B")
            anchor = tk.NW if gx == 0 else (tk.NE if gx == 4 else tk.N)
            cv.create_text(
                x,
                y1 + 6,
                text=f"{frac * span:.0f}s",
                fill="#94A3B8",
                font=("Segoe UI", 8),
                anchor=anchor,
            )
        cv.create_rectangle(x0, y0, x1, y1, outline="#334155")
        last_vals = [0.0, 0.0, 0.0]
        for slot in range(3):
            raw = series[slot]
            if slot not in slots or len(raw) < 2:
                continue
            coords: list[float] = []
            for t, v in raw:
                if t < t_lo:
                    continue
                x = x0 + (t - t_lo) / span * (x1 - x0)
                y = y1 - (v / ymax) * (y1 - y0)
                coords.extend((x, y))
            if len(coords) >= 4:
                cv.create_line(*coords, fill=TOUCH_PART_COLOR[slot], width=2)
            last_vals[slot] = raw[-1][1]
        if hasattr(self, "_touch_curve_leg"):
            for slot, name in enumerate(TOUCH_PART_NAME):
                if src == TOUCH_PALM_SRC:
                    name = "阵列" if slot == 0 else name
                if slot in slots:
                    self._touch_curve_leg[slot].set(f"{name}  {last_vals[slot]:.0f}")
                else:
                    self._touch_curve_leg[slot].set(f"{name}  —")

    def _build_ota_tab(self, parent) -> None:
        hint = ttk.Frame(parent, style="Card.TFrame")
        hint.pack(fill=tk.X, padx=4, pady=4)
        ttk.Label(
            hint,
            text="只有 Boot 时直接按长度前缀升级，不必发 0xF0。已有 APP 时会先进入 OTA 会话再 ENTER_BOOT。",
            style="Muted.TLabel",
            wraplength=980,
        ).pack(anchor=tk.W, padx=12, pady=10)

        fw = ttk.LabelFrame(parent, text="固件", style="Card.TLabelframe", padding=8)
        fw.pack(fill=tk.X, padx=4, pady=4)
        self.var_firmware_a = tk.StringVar(value=str(DEFAULT_FW_A))
        self.var_firmware_b = tk.StringVar(value=str(DEFAULT_FW_B))
        for label, var, key in (
            ("Slot A", self.var_firmware_a, "a"),
            ("Slot B", self.var_firmware_b, "b"),
        ):
            r = ttk.Frame(fw, style="Card.TFrame")
            r.pack(fill=tk.X, pady=3)
            ttk.Label(r, text=label, style="Card.TLabel", width=8).pack(side=tk.LEFT)
            ttk.Entry(r, textvariable=var).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=6)
            ttk.Button(r, text="浏览...", command=lambda k=key: self._browse_fw(k)).pack(side=tk.LEFT)

        opt = ttk.Frame(parent, style="Card.TFrame")
        opt.pack(fill=tk.X, padx=4, pady=4)
        self.var_skip_enter = tk.BooleanVar(value=False)
        ttk.Checkbutton(
            opt,
            text="已在 BootLoader（跳过 ENTER_BOOT）",
            variable=self.var_skip_enter,
        ).pack(anchor=tk.W, padx=12, pady=8)

        ops = ttk.Frame(parent, style="Card.TFrame")
        ops.pack(fill=tk.X, padx=4, pady=4)
        row = ttk.Frame(ops, style="Card.TFrame")
        row.pack(fill=tk.X, padx=12, pady=10)
        self.btn_ota_query = ttk.Button(
            row, text="查询分区", command=lambda: self._ota_start("query"), state=tk.DISABLED
        )
        self.btn_ota_query.pack(side=tk.LEFT)
        self.btn_ota_boot = ttk.Button(
            row, text="进入 Boot", command=lambda: self._ota_start("enter_boot"), state=tk.DISABLED
        )
        self.btn_ota_boot.pack(side=tk.LEFT, padx=8)
        self.btn_ota_upgrade = ttk.Button(
            row, text="开始升级", style="Accent.TButton", command=self._on_ota_upgrade, state=tk.DISABLED
        )
        self.btn_ota_upgrade.pack(side=tk.LEFT, padx=8)
        self.btn_ota_abort = ttk.Button(row, text="中止", command=self._on_ota_abort, state=tk.DISABLED)
        self.btn_ota_abort.pack(side=tk.LEFT, padx=8)

        info = ttk.LabelFrame(parent, text="设备信息", style="Card.TLabelframe", padding=8)
        info.pack(fill=tk.X, padx=4, pady=4)
        self.var_ota_info = tk.StringVar(value="尚未查询")
        ttk.Label(info, textvariable=self.var_ota_info, wraplength=980, style="Card.TLabel").pack(
            anchor=tk.W
        )
        self.var_ota_hint = tk.StringVar(value="")
        ttk.Label(info, textvariable=self.var_ota_hint, style="Muted.TLabel").pack(anchor=tk.W, pady=(4, 0))

        prog = ttk.LabelFrame(parent, text="进度", style="Card.TLabelframe", padding=8)
        prog.pack(fill=tk.X, padx=4, pady=4)
        self.var_ota_status = tk.StringVar(value="就绪")
        ttk.Label(prog, textvariable=self.var_ota_status, style="Card.TLabel").pack(anchor=tk.W)
        self.ota_progress = ttk.Progressbar(
            prog, maximum=100, style="Green.Horizontal.TProgressbar"
        )
        self.ota_progress.pack(fill=tk.X, pady=(6, 0))

        log_f = ttk.LabelFrame(parent, text="OTA 日志", style="Card.TLabelframe", padding=8)
        log_f.pack(fill=tk.BOTH, expand=True, padx=4, pady=(0, 4))
        self.ota_log = tk.Text(
            log_f,
            height=10,
            wrap=tk.WORD,
            state=tk.DISABLED,
            bg="#F8FAFC",
            fg=INK,
            relief=tk.FLAT,
            font=("Consolas", 9),
        )
        sb = ttk.Scrollbar(log_f, command=self.ota_log.yview)
        self.ota_log.configure(yscrollcommand=sb.set)
        self.ota_log.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        sb.pack(side=tk.RIGHT, fill=tk.Y)

    def _build_iap_tab(self, parent) -> None:
        hint = ttk.Frame(parent, style="Card.TFrame")
        hint.pack(fill=tk.X, padx=4, pady=4)
        ttk.Label(
            hint,
            text="G431 自研电机 CAN IAP（旋转/直线同一套）。H7 留在 APP，不进 0xF0 本机 OTA。"
            "一次只升一台；升级时自动停止 0x20。16/20mm MIT 不走本页。",
            style="Muted.TLabel",
            wraplength=980,
        ).pack(anchor=tk.W, padx=12, pady=10)

        motor = ttk.LabelFrame(parent, text="目标电机", style="Card.TLabelframe", padding=8)
        motor.pack(fill=tk.X, padx=4, pady=4)
        row = ttk.Frame(motor, style="Card.TFrame")
        row.pack(fill=tk.X)
        ttk.Label(row, text="槽位", style="Card.TLabel").pack(side=tk.LEFT)
        self._iap_slot_labels = [iap_motor_label(i) for i in range(SELF_MOTOR_NUM)]
        self.var_iap_motor = tk.StringVar(value=self._iap_slot_labels[0])
        self.cmb_iap_motor = ttk.Combobox(
            row,
            textvariable=self.var_iap_motor,
            values=self._iap_slot_labels,
            width=36,
            state="readonly",
        )
        self.cmb_iap_motor.pack(side=tk.LEFT, padx=8)
        self.var_iap_map = tk.StringVar(value="CAN1  node=1（二进制，不是 ASCII '1'）")
        ttk.Label(row, textvariable=self.var_iap_map, style="Muted.TLabel").pack(side=tk.LEFT, padx=8)
        self.cmb_iap_motor.bind("<<ComboboxSelected>>", lambda _e: self._on_iap_motor())

        fw = ttk.LabelFrame(parent, text="G431 固件（按 HSW 槽选 A 或 B）", style="Card.TLabelframe", padding=8)
        fw.pack(fill=tk.X, padx=4, pady=4)
        self.var_iap_fw_a = tk.StringVar(value="")
        self.var_iap_fw_b = tk.StringVar(value="")
        for label, var, key in (
            ("Slot A 对应固件", self.var_iap_fw_a, "a"),
            ("Slot B 对应固件", self.var_iap_fw_b, "b"),
        ):
            r = ttk.Frame(fw, style="Card.TFrame")
            r.pack(fill=tk.X, pady=3)
            ttk.Label(r, text=label, style="Card.TLabel", width=32).pack(side=tk.LEFT)
            ttk.Entry(r, textvariable=var).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=6)
            ttk.Button(r, text="浏览...", command=lambda k=key: self._browse_iap_fw(k)).pack(side=tk.LEFT)

        ops = ttk.Frame(parent, style="Card.TFrame")
        ops.pack(fill=tk.X, padx=4, pady=4)
        row = ttk.Frame(ops, style="Card.TFrame")
        row.pack(fill=tk.X, padx=12, pady=10)
        self.btn_iap_start = ttk.Button(
            row, text="开始升级", style="Accent.TButton", command=self._on_iap_start, state=tk.DISABLED
        )
        self.btn_iap_start.pack(side=tk.LEFT)
        self.btn_iap_abort = ttk.Button(row, text="中止", command=self._on_iap_abort, state=tk.DISABLED)
        self.btn_iap_abort.pack(side=tk.LEFT, padx=8)
        self.var_iap_slot_hint = tk.StringVar(value="握手后按 HSW 自动选用 A 或 B 文件")
        ttk.Label(row, textvariable=self.var_iap_slot_hint, style="Muted.TLabel").pack(side=tk.LEFT, padx=12)

        prog = ttk.LabelFrame(parent, text="进度", style="Card.TLabelframe", padding=8)
        prog.pack(fill=tk.X, padx=4, pady=4)
        self.var_iap_status = tk.StringVar(value="就绪")
        ttk.Label(prog, textvariable=self.var_iap_status, style="Card.TLabel").pack(anchor=tk.W)
        self.iap_progress = ttk.Progressbar(prog, maximum=100, style="Green.Horizontal.TProgressbar")
        self.iap_progress.pack(fill=tk.X, pady=(6, 0))

        log_f = ttk.LabelFrame(parent, text="电机 IAP 日志", style="Card.TLabelframe", padding=8)
        log_f.pack(fill=tk.BOTH, expand=True, padx=4, pady=(0, 4))
        self.iap_log = tk.Text(
            log_f,
            height=10,
            wrap=tk.WORD,
            state=tk.DISABLED,
            bg="#F8FAFC",
            fg=INK,
            relief=tk.FLAT,
            font=("Consolas", 9),
        )
        sb = ttk.Scrollbar(log_f, command=self.iap_log.yview)
        self.iap_log.configure(yscrollcommand=sb.set)
        self.iap_log.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        sb.pack(side=tk.RIGHT, fill=tk.Y)

    def _add_self_cell(self, parent, slot: int, local_id: int) -> None:
        unit = self_slot_unit(slot)
        cell = ttk.Frame(parent, style="Card.TFrame")
        cell.pack(side=tk.LEFT, padx=8, pady=4)
        ttk.Label(cell, text=f"M{local_id}", style="Card.TLabel", font=("Segoe UI", 10, "bold")).pack(anchor=tk.W)
        ttk.Label(cell, text=f"槽 #{slot:02d}", style="Muted.TLabel").pack(anchor=tk.W)
        row = ttk.Frame(cell, style="Card.TFrame")
        row.pack(anchor=tk.W, pady=(4, 0))
        ttk.Entry(row, textvariable=self.var_self[slot], width=9).pack(side=tk.LEFT)
        ttk.Label(row, text=unit, style="Muted.TLabel").pack(side=tk.LEFT, padx=4)

    def _add_self_cells_row(self, parent, base: int, local_from: int, count: int) -> None:
        row = ttk.Frame(parent, style="Card.TFrame")
        row.pack(fill=tk.X)
        for i in range(count):
            self._add_self_cell(row, base + i, local_from + i)

    def _build_can12_card(self, parent, title: str, base: int) -> None:
        bus = ttk.LabelFrame(parent, text=title, style="Card.TLabelframe", padding=8)
        bus.pack(fill=tk.X, pady=4)
        lin = ttk.LabelFrame(bus, text="自研直线  ·  M1–M6  行程 mm", style="Card.TLabelframe", padding=6)
        lin.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 8))
        self._add_self_cells_row(lin, base, 1, 6)
        rot = ttk.LabelFrame(bus, text="自研旋转  ·  M7–M8  角度 deg", style="Card.TLabelframe", padding=6)
        rot.pack(side=tk.LEFT, fill=tk.Y)
        self._add_self_cells_row(rot, base + 6, 7, 2)

    def _build_can3_card(self, parent) -> None:
        bus = ttk.LabelFrame(parent, text="CAN3", style="Card.TLabelframe", padding=8)
        bus.pack(fill=tk.X, pady=4)

        lin = ttk.LabelFrame(bus, text="自研直线  ·  M1–M2  行程 mm", style="Card.TLabelframe", padding=6)
        lin.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 8))
        self._add_self_cell(lin, 16, 1)
        self._add_self_cell(lin, 17, 2)

        mit = ttk.LabelFrame(
            bus, text="外置 16/20mm  ·  MIT  ·  输出轴 1:50", style="Card.TLabelframe", padding=6
        )
        mit.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self._add_mit_row(
            mit, 0, "M1  旋转  0x505",
            ("角度", "deg"), ("转速", "rpm"),
        )
        self._add_mit_row(
            mit, 1, "M2  旋转  0x509",
            ("角度", "deg"), ("转速", "rpm"),
        )

    def _add_mit_row(
        self,
        parent,
        idx: int,
        title: str,
        pos_label: tuple[str, str],
        vel_label: tuple[str, str],
    ) -> None:
        r = ttk.Frame(parent, style="Card.TFrame")
        r.pack(fill=tk.X, pady=4)
        ttk.Label(r, text=title, style="Card.TLabel", width=18).pack(side=tk.LEFT)
        ttk.Label(r, text=pos_label[0], style="Muted.TLabel").pack(side=tk.LEFT, padx=(8, 2))
        ttk.Entry(r, textvariable=self.var_mit_pos[idx], width=8).pack(side=tk.LEFT)
        ttk.Label(r, text=pos_label[1], style="Muted.TLabel").pack(side=tk.LEFT, padx=(2, 12))
        ttk.Label(r, text=vel_label[0], style="Muted.TLabel").pack(side=tk.LEFT, padx=(0, 2))
        ttk.Entry(r, textvariable=self.var_mit_vel[idx], width=8).pack(side=tk.LEFT)
        ttk.Label(r, text=vel_label[1], style="Muted.TLabel").pack(side=tk.LEFT, padx=(2, 12))
        ttk.Label(r, text="前馈", style="Muted.TLabel").pack(side=tk.LEFT, padx=(0, 2))
        ttk.Entry(r, textvariable=self.var_mit_iq[idx], width=8).pack(side=tk.LEFT)
        ttk.Label(r, text="A", style="Muted.TLabel").pack(side=tk.LEFT, padx=2)

    def _browse_fw(self, slot: str) -> None:
        path = filedialog.askopenfilename(
            title="选择固件",
            filetypes=[("BIN 固件", "*.bin"), ("全部文件", "*.*")],
        )
        if path:
            (self.var_firmware_a if slot == "a" else self.var_firmware_b).set(path)

    def _browse_iap_fw(self, slot: str) -> None:
        path = filedialog.askopenfilename(
            title="选择 G431 电机固件",
            filetypes=[("BIN 固件", "*.bin"), ("全部文件", "*.*")],
        )
        if path:
            (self.var_iap_fw_a if slot == "a" else self.var_iap_fw_b).set(path)

    def _on_iap_motor(self) -> None:
        slot = self._iap_selected_slot()
        bus, node = slot_to_bus_node(slot)
        self.var_iap_map.set(f"{self_slot_bus_name(slot)}  node={node}（二进制）")

    def _iap_selected_slot(self) -> int:
        label = self.var_iap_motor.get()
        try:
            return self._iap_slot_labels.index(label)
        except ValueError:
            return 0

    def _ota_log_append(self, text: str) -> None:
        self.ota_log.configure(state=tk.NORMAL)
        self.ota_log.insert(tk.END, text + "\n")
        self.ota_log.see(tk.END)
        self.ota_log.configure(state=tk.DISABLED)

    def _poll_ota_ui(self) -> None:
        while True:
            try:
                client, reason = self._link_errors.get_nowait()
            except queue.Empty:
                break
            if client is not None and client is self._client:
                self._handle_link_lost(reason)
        try:
            while True:
                kind, payload = self._ota_queue.get_nowait()
                if kind == "progress":
                    done, total = payload
                    pct = int(done * 100 / total) if total else 0
                    self.ota_progress["value"] = pct
                    self.var_ota_status.set(f"写入 {done}/{total} B")
                elif kind == "log":
                    self._ota_log_append(str(payload))
                    if self._ota_client is not None:
                        port = self._ota_client.port
                        current = port_from_combo(self.var_port.get())
                        if current.upper() != port.upper():
                            self._refresh_ports()
                elif kind == "info":
                    text, boot = payload
                    self._apply_ota_mode(boot, str(text))
                elif kind == "finished":
                    ok, msg = payload
                    self._ota_busy = False
                    self._restore_control_client()
                    self._sync_action_buttons()
                    self.var_ota_status.set(msg)
                    if ok and msg == "升级完成":
                        messagebox.showinfo("OTA", msg)
                    elif not ok and msg not in ("已中止",):
                        messagebox.showerror("OTA", msg)
        except queue.Empty:
            pass
        try:
            while True:
                kind, payload = self._iap_ui_q.get_nowait()
                if kind == "log":
                    self._iap_log_append(str(payload))
                elif kind == "status":
                    self._apply_iap_status(payload)
                elif kind == "progress":
                    pct, text = payload
                    self.iap_progress["value"] = pct
                    self.var_iap_status.set(str(text))
                elif kind == "finished":
                    ok, msg = payload
                    self._iap_busy = False
                    self._sync_action_buttons()
                    self.var_iap_status.set(msg)
                    if ok:
                        messagebox.showinfo("电机升级", msg)
                    elif msg not in ("已中止",):
                        messagebox.showerror("电机升级", msg)
        except queue.Empty:
            pass
        self._flush_telem_ui()
        self._capture_tick()
        self.after(80, self._poll_ota_ui)

    def _apply_ota_mode(self, in_boot: Optional[bool], info_text: str = "") -> None:
        if info_text:
            self.var_ota_info.set(info_text)
        if in_boot is None:
            self.var_ota_hint.set("")
            return
        if in_boot:
            self.var_skip_enter.set(True)
            self.var_ota_hint.set("当前为 BootLoader，可直接升级（跳过 ENTER_BOOT）。")
            prefix = "【BootLoader】 "
        else:
            self.var_skip_enter.set(False)
            self.var_ota_hint.set("当前为 APP。开始升级会先停止批量下行，再发送 ENTER_BOOT。")
            prefix = "【APP】 "
        if info_text:
            self.var_ota_info.set(prefix + info_text)

    def _on_link_mode(self) -> None:
        eth = self.var_link.get() == "ETH"
        if eth:
            self.cmb_port.pack_forget()
            self.ent_eth_ip.pack(side=tk.LEFT, padx=8, fill=tk.X, expand=True, before=self.btn_refresh)
            self.btn_refresh.configure(text="扫描")
        else:
            self.ent_eth_ip.pack_forget()
            self.cmb_port.pack(side=tk.LEFT, padx=8, fill=tk.X, expand=True, before=self.btn_refresh)
            self.btn_refresh.configure(text="刷新")

    def _on_refresh_clicked(self) -> None:
        if self.var_link.get() == "ETH":
            self._scan_eth_hosts()
        else:
            self._refresh_ports()

    def _scan_eth_hosts(self) -> None:
        if getattr(self, "_eth_scan_busy", False):
            return
        self._eth_scan_busy = True
        self.btn_refresh.configure(state=tk.DISABLED, text="扫描中")

        def work() -> None:
            hosts: list[str] = []
            err: Optional[BaseException] = None
            try:
                hosts = scan_eth_hosts(ETH_DEFAULT_PORT)
            except Exception as exc:
                err = exc
            self.after(0, lambda h=hosts, e=err: self._scan_eth_done(h, e))

        threading.Thread(target=work, daemon=True).start()

    def _scan_eth_done(self, hosts: list[str], err: Optional[BaseException]) -> None:
        self._eth_scan_busy = False
        scanning = self.var_link.get() == "ETH"
        self.btn_refresh.configure(state=tk.NORMAL, text="扫描" if scanning else "刷新")
        if err is not None:
            messagebox.showerror("扫描失败", str(err))
            self._log(f"ETH 扫描失败: {err}")
            return
        if not hosts:
            messagebox.showinfo(
                "扫描",
                "本机网段未找到监听 5001 的设备。\n确认 H7 已连上路由器并拿到地址。",
            )
            self._log("ETH 扫描 :5001 未找到")
            return
        self.var_eth_ip.set(hosts[0])
        self._log("ETH 扫描找到 " + ", ".join(hosts))
        if len(hosts) > 1:
            messagebox.showinfo(
                "扫描",
                "找到 %d 台，已填第一台：\n%s" % (len(hosts), "\n".join(hosts)),
            )

    def _on_sp_motor(self) -> None:
        slot = self._sp_selected_slot()
        bus, node = slot_to_bus_node(slot)
        self.var_sp_map.set(f"{self_slot_bus_name(slot)}  node={node}（二进制）")

    def _sp_selected_slot(self) -> int:
        label = self.var_sp_motor.get()
        try:
            return self._sp_slot_labels.index(label)
        except ValueError:
            return 0

    def _sp_parse_float(self, var: tk.StringVar, name: str) -> float:
        try:
            return float(var.get().strip() or "0")
        except ValueError as exc:
            raise ValueError(f"{name} 不是数字") from exc

    def _sp_ready(self) -> bool:
        if self._ota_busy or self._iap_busy:
            messagebox.showinfo("提示", "升级进行中，不能发单点命令")
            return False
        if self._client is None:
            messagebox.showwarning("提示", "请先连接 USB 或 ETH")
            return False
        return True

    def _sp_send(self, frame: bytes, note: str) -> None:
        self._sp_send_frames([frame], note)

    def _sp_send_frames(self, frames: list[bytes], note: str) -> None:
        if not frames or not self._sp_ready():
            return
        client = self._client
        if client is None:
            return
        sent = 0
        try:
            for fr in frames:
                try:
                    client.send(fr)
                except Exception as exc:
                    try:
                        self._cap.note_wire(fr, False, str(exc), "single_point")
                    except Exception:
                        pass
                    raise
                sent += 1
                self._tx_ok += 1
                try:
                    self._cap.note_wire(fr, True, None, "single_point")
                    if len(fr) > 5 and fr[5] in (FUN_SELF_POS_PID, FUN_SELF_CUR_PID):
                        self._cap.note_parameter(self._capture_param_values(), "host_command")
                except Exception:
                    pass
        except Exception as exc:
            messagebox.showerror("单点命令", str(exc))
            self._log(f"单点失败: {exc}（已发 {sent}/{len(frames)}）")
            self._update_status()
            return
        suffix = f"（{sent} 帧）" if sent > 1 else ""
        self._log(note + suffix)
        self._update_status()

    def _sp_bus_kind_targets(self, rotary: bool) -> tuple[list[tuple[int, int]], str]:
        slot = self._sp_selected_slot()
        bus, _ = slot_to_bus_node(slot)
        nodes = bus_kind_nodes(bus, rotary)
        kind = "旋转" if rotary else "直线"
        if not nodes:
            messagebox.showinfo("提示", f"{self_slot_bus_name(slot)} 没有{kind}电机")
            return [], ""
        who = f"{self_slot_bus_name(slot)} {kind}电机 {len(nodes)} 台"
        return [(bus, n) for n in nodes], who

    def _sp_pwr_targets(self) -> tuple[list[tuple[int, int]], str]:
        slot = self._sp_selected_slot()
        bus, node = slot_to_bus_node(slot)
        scope = self.var_sp_scope.get()
        if scope == SP_SCOPE_BUS:
            return [(bus, 0xFF)], f"{self_slot_bus_name(slot)} 全部"
        if scope == SP_SCOPE_HAND:
            return [(0xFF, 0xFF)], "全手 18 台"
        if scope == SP_SCOPE_BUS_LIN:
            return self._sp_bus_kind_targets(rotary=False)
        if scope == SP_SCOPE_BUS_ROT:
            return self._sp_bus_kind_targets(rotary=True)
        return [(bus, node)], iap_motor_label(slot)

    def _sp_homing_targets(self) -> tuple[list[tuple[int, int]], str] | None:
        scope = self.var_sp_scope.get()
        slot = self._sp_selected_slot()
        bus, node = slot_to_bus_node(slot)
        if scope == SP_SCOPE_CUR:
            return [(bus, node)], iap_motor_label(slot)
        if scope == SP_SCOPE_BUS_LIN:
            return self._sp_bus_kind_targets(rotary=False)
        if scope == SP_SCOPE_BUS_ROT:
            return self._sp_bus_kind_targets(rotary=True)
        messagebox.showwarning(
            "提示",
            "机械回零支持：当前电机 / 本总线直线电机 / 本总线旋转电机"
            "（直线与旋转 iq_seek 不同，不混发本总线全部或全手）",
        )
        return None

    def _sp_unicast_addr(self) -> tuple[int, int, str] | None:
        if self.var_sp_scope.get() != SP_SCOPE_CUR:
            messagebox.showwarning("提示", "PID 和开环往复只允许单台，请把范围设为「当前电机」")
            return None
        slot = self._sp_selected_slot()
        bus, node = slot_to_bus_node(slot)
        return bus, node, iap_motor_label(slot)

    def _sp_drv_code(self) -> int:
        name = self.var_sp_drv.get()
        for label, code in PWR_DRV_LABELS:
            if label == name:
                return code
        return 0x03

    def _sp_pwr(self, cmd: int) -> None:
        targets, who = self._sp_pwr_targets()
        if not targets:
            return
        drv = self._sp_drv_code()
        drv_name = self.var_sp_drv.get()
        act = "使能" if cmd == 1 else "断电"
        frames = [pack_self_pwr(bus, node, cmd, drv) for bus, node in targets]
        node_note = targets[0][1] if len(targets) == 1 else "逐台"
        self._sp_send_frames(
            frames,
            f"0x21 {act} {drv_name}  {who}  bus={targets[0][0]} node={node_note} drv={drv}",
        )

    def _sp_homing(self, cmd: int) -> None:
        addr = self._sp_homing_targets()
        if addr is None:
            return
        targets, who = addr
        if not targets:
            return
        try:
            iq = self._sp_parse_float(self.var_sp_iq_seek, "iq_seek")
        except ValueError as exc:
            messagebox.showwarning("提示", str(exc))
            return
        act = f"寻零 iq_seek={iq:g}（码值）" if cmd == 1 else "复位回零态"
        frames = [pack_self_homing(bus, node, cmd, iq) for bus, node in targets]
        self._sp_send_frames(frames, f"0x22 {act}  {who}")

    def _sp_pos_pid(self) -> None:
        addr = self._sp_unicast_addr()
        if addr is None:
            return
        try:
            kp = self._sp_parse_float(self.var_sp_pos_kp, "位置 Kp")
            ki = self._sp_parse_float(self.var_sp_pos_ki, "位置 Ki")
            kd = self._sp_parse_float(self.var_sp_pos_kd, "位置 Kd")
        except ValueError as exc:
            messagebox.showwarning("提示", str(exc))
            return
        bus, node, who = addr
        self._sp_send(
            pack_self_pos_pid(bus, node, kp, ki, kd),
            f"0x23 位置 PID  {who}  kp={kp:g} ki={ki:g} kd={kd:g}",
        )

    def _sp_cur_pid(self) -> None:
        addr = self._sp_unicast_addr()
        if addr is None:
            return
        try:
            id_kp = self._sp_parse_float(self.var_sp_id_kp, "Id Kp")
            id_ki = self._sp_parse_float(self.var_sp_id_ki, "Id Ki")
            id_kd = self._sp_parse_float(self.var_sp_id_kd, "Id Kd")
            iq_kp = self._sp_parse_float(self.var_sp_iq_kp, "Iq Kp")
            iq_ki = self._sp_parse_float(self.var_sp_iq_ki, "Iq Ki")
            iq_kd = self._sp_parse_float(self.var_sp_iq_kd, "Iq Kd")
        except ValueError as exc:
            messagebox.showwarning("提示", str(exc))
            return
        bus, node, who = addr
        self._sp_send(
            pack_self_cur_pid(bus, node, id_kp, id_ki, id_kd, iq_kp, iq_ki, iq_kd),
            f"0x24 电流 PID  {who}",
        )

    def _sp_open_spin(self, cmd: int) -> None:
        addr = self._sp_unicast_addr()
        if addr is None:
            return
        try:
            freq = self._sp_parse_float(self.var_sp_spin_freq, "电频率")
            half = self._sp_parse_float(self.var_sp_spin_half, "单向时间")
        except ValueError as exc:
            messagebox.showwarning("提示", str(exc))
            return
        if cmd == 1:
            if freq <= 0.0:
                messagebox.showwarning("提示", "电频率须 > 0")
                return
            if half <= 0.0:
                messagebox.showwarning("提示", "单向时间须 > 0")
                return
        bus, node, who = addr
        act = f"开始 f={freq:g} Hz half={half:g} s" if cmd == 1 else "停止"
        self._sp_send(
            pack_self_open_spin(bus, node, cmd, freq, half),
            f"0x25 开环往复 {act}  {who}",
        )

    def _sync_action_buttons(self) -> None:
        busy = self._ota_busy or self._iap_busy
        usb_ota = isinstance(self._client, UsbLinkClient) or self._ota_client is not None
        ota_idle = tk.NORMAL if usb_ota and not busy else tk.DISABLED
        self.btn_ota_query.configure(state=ota_idle)
        self.btn_ota_boot.configure(state=ota_idle)
        self.btn_ota_upgrade.configure(state=ota_idle)
        self.btn_ota_abort.configure(state=tk.NORMAL if self._ota_busy else tk.DISABLED)
        iap_idle = tk.NORMAL if (self._client is not None and not busy) else tk.DISABLED
        self.btn_iap_start.configure(state=iap_idle)
        self.btn_iap_abort.configure(state=tk.NORMAL if self._iap_busy else tk.DISABLED)
        for btn in self._sp_action_buttons:
            btn.configure(state=iap_idle)
        dl = tk.NORMAL if (self._client is not None and not busy) else tk.DISABLED
        self.btn_once.configure(state=dl)
        streaming = self._stream_thread is not None and self._stream_thread.is_alive()
        if busy:
            self.btn_stream.configure(state=tk.DISABLED)
        elif self._client is not None:
            self.btn_stream.configure(state=tk.NORMAL)
            self.btn_stream.configure(text="停止连续" if streaming else "开始连续")
        else:
            self.btn_stream.configure(state=tk.DISABLED, text="开始连续")

    def _handoff_to_ota(self) -> UsbOtaClient:
        if self._ota_client is not None and self._ota_client.ser is not None:
            return self._ota_client
        if not isinstance(self._client, UsbLinkClient) or self._client.ser is None:
            raise RuntimeError("OTA 请用 USB 连接（Boot 无 ETH）")
        ser = self._client.ser
        port = self._client.port
        self._client.ser = None
        self._client = None
        ota = UsbOtaClient(port)
        ota.attach_serial(ser, port)
        self._ota_client = ota
        return ota

    def _restore_control_client(self) -> None:
        ota = self._ota_client
        self._ota_client = None
        if ota is None:
            return
        port = ota.port
        ser = ota.detach_serial()
        if ser is None or not getattr(ser, "is_open", False):
            if self._client is None:
                self._set_connected(False)
            return
        client = UsbLinkClient(port)
        client.ser = ser
        try:
            ser.timeout = 0.05
            ser.write_timeout = LINK_WRITE_TIMEOUT_S
        except Exception:
            pass
        self._client = client
        self._link_watch_miss = 0
        self._set_connected(True, port)
        self._refresh_ports()
        self._start_rx()

    def _on_ota_upgrade(self) -> None:
        path_a = Path(self.var_firmware_a.get().strip())
        path_b = Path(self.var_firmware_b.get().strip())
        if not path_a.is_file():
            messagebox.showwarning("提示", f"请指定 Slot A 固件\n{path_a}")
            return
        if not path_b.is_file():
            messagebox.showwarning("提示", f"请指定 Slot B 固件\n{path_b}")
            return
        if not messagebox.askyesno(
            "确认升级",
            "升级将停止批量下行，并向 H7 发送 ENTER_BOOT。设备会复位进入 BootLoader。\n是否继续？",
        ):
            return
        self._ota_start("upgrade")

    def _on_ota_abort(self) -> None:
        if not self._ota_busy:
            return
        self._ota_stop.set()
        self.var_ota_status.set("正在中止...")
        self._ota_log_append("请求中止...")

    def _ota_start(self, action: str) -> None:
        if self._ota_busy:
            messagebox.showinfo("提示", "OTA 任务进行中")
            return
        if self._iap_busy:
            messagebox.showinfo("提示", "电机升级进行中")
            return
        if self._client is None and self._ota_client is None:
            messagebox.showerror("OTA", "请先连接 USB")
            return
        was_streaming = self._stream_thread is not None and self._stream_thread.is_alive()
        self._stop_stream()
        self._stop_rx()
        if was_streaming:
            time.sleep(0.05)
            self._log("已停止批量下行，准备 OTA")
            self._ota_log_append("已停止批量下行")
        try:
            self._handoff_to_ota()
        except Exception as exc:
            messagebox.showerror("OTA", str(exc))
            return
        self._ota_busy = True
        self._ota_stop.clear()
        skip_enter = bool(self.var_skip_enter.get())
        fw_a = Path(self.var_firmware_a.get().strip())
        fw_b = Path(self.var_firmware_b.get().strip())
        self._sync_action_buttons()
        self.ota_progress["value"] = 0
        self.var_ota_status.set("准备中...")
        self._ota_log_append(f"--- {action} ---")
        self._ota_worker = threading.Thread(
            target=self._ota_worker_run,
            args=(action, skip_enter, fw_a, fw_b),
            daemon=True,
        )
        self._ota_worker.start()

    def _ota_worker_run(self, action: str, skip_enter: bool, fw_a: Path, fw_b: Path) -> None:
        ok = False
        msg = "OTA 结束"
        try:
            ota = self._ota_client
            if ota is None:
                raise RuntimeError("OTA 串口未接管")

            def log(text: str) -> None:
                self._ota_queue.put(("log", text))

            detected_boot = False
            try:
                detected_boot = ota.is_in_bootloader()
            except Exception:
                detected_boot = False
            if skip_enter or detected_boot:
                log("已在 BootLoader，跳过 0xF0，按长度前缀直接升级")
                skip_enter = True
            else:
                ota.arm_app_ota_session(log)

            if action == "query":
                info = ota.get_info()
                boot = ota.is_in_bootloader()
                log(("BootLoader，" if boot else "APP，") + format_partition_info(info))
                self._ota_queue.put(("info", (format_partition_info(info), boot)))
                ok, msg = True, "查询完成"
            elif action == "enter_boot":
                if ota.is_in_bootloader():
                    log("已在 BootLoader")
                else:
                    log("发送 ENTER_BOOT，通知 H7 进入升级")
                    ota.enter_boot(log)
                info = ota.get_info()
                boot = ota.is_in_bootloader()
                log(("BootLoader，" if boot else "APP，") + format_partition_info(info))
                self._ota_queue.put(("info", (format_partition_info(info), boot)))
                ok, msg = True, "已进入 BootLoader" if boot else "ENTER_BOOT 后仍在 APP"
            else:
                if not skip_enter:
                    log("停止批量下行后发送 ENTER_BOOT")
                def on_progress(done: int, total: int) -> None:
                    self._ota_queue.put(("progress", (done, total)))
                info = run_upgrade(
                    ota,
                    fw_a,
                    fw_b,
                    skip_enter_boot=skip_enter,
                    on_progress=on_progress,
                    log=log,
                    stopped=self._ota_stop.is_set,
                )
                try:
                    boot = ota.is_in_bootloader()
                    self._ota_queue.put(("info", (format_partition_info(info), boot)))
                except Exception:
                    pass
                ok, msg = True, "升级完成"
        except OtaAbortedError as exc:
            self._ota_queue.put(("log", str(exc)))
            ok, msg = False, "已中止"
        except Exception as exc:
            self._ota_queue.put(("log", "错误: " + str(exc)))
            ok, msg = False, str(exc)
        finally:
            try:
                if self._ota_client is not None:
                    self._ota_client.close_app_ota_session(
                        lambda m: self._ota_queue.put(("log", m))
                    )
            except Exception:
                pass
            self._ota_queue.put(("finished", (ok, msg)))

    def _iap_log_append(self, text: str) -> None:
        self.iap_log.configure(state=tk.NORMAL)
        self.iap_log.insert(tk.END, text + "\n")
        self.iap_log.see(tk.END)
        self.iap_log.configure(state=tk.DISABLED)

    def _apply_iap_status(self, st) -> None:
        phase, percent, err, slot, bus, node, _res, recvd, size = st
        name = IAP_PHASE_NAME.get(phase, f"phase={phase}")
        slot_txt = {0: "A", 1: "B"}.get(slot, "?")
        extra = iap_err_text(err)
        if extra:
            extra = "  " + extra
        if size:
            self.var_iap_status.set(
                f"{name}  {percent}%  slot={slot_txt}  {recvd}/{size} B{extra}"
            )
        else:
            self.var_iap_status.set(
                f"{name}  {percent}%  slot={slot_txt}  recvd={recvd} B{extra}"
            )
        self.iap_progress["value"] = int(percent)
        if phase == IAP_PH_WAIT_IMG and slot in (0, 1):
            self.var_iap_slot_hint.set(f"HSW 槽 {slot_txt}，将发送对应 bin")

    def _iap_drain_status(self) -> None:
        while True:
            try:
                self._iap_status_q.get_nowait()
            except queue.Empty:
                break

    def _iap_send(self, fun: int, payload: bytes = b"") -> None:
        client = self._client
        if client is None:
            raise RuntimeError("未连接")
        client.send(pack_aa55(fun, payload))

    def _iap_wait_status(self, pred, timeout_s: float):
        t0 = time.monotonic()
        while (time.monotonic() - t0) < timeout_s:
            if self._iap_stop.is_set():
                raise RuntimeError("已中止")
            try:
                raw = self._iap_status_q.get(timeout=0.2)
            except queue.Empty:
                continue
            st = IAP_STATUS.unpack(raw)
            self._iap_ui_q.put(("status", st))
            if st[0] == IAP_PH_ERR:
                raise RuntimeError("电机 IAP 失败：" + (iap_err_text(st[2]) or f"err=0x{st[2]:02X}"))
            if pred(st):
                return st
        raise TimeoutError("等待 H7 状态超时")

    def _on_iap_start(self) -> None:
        if self._iap_busy or self._ota_busy:
            messagebox.showinfo("提示", "已有升级任务进行中")
            return
        if self._client is None:
            messagebox.showwarning("提示", "请先连接 USB 或 ETH")
            return
        path_a = Path(self.var_iap_fw_a.get().strip())
        path_b = Path(self.var_iap_fw_b.get().strip())
        if not path_a.is_file() and not path_b.is_file():
            messagebox.showwarning("提示", "请至少指定 Slot A 或 Slot B 的 G431 bin")
            return
        slot = self._iap_selected_slot()
        bus, node = slot_to_bus_node(slot)
        if not messagebox.askyesno(
            "确认电机升级",
            f"将停止 0x20 下行，对 {iap_motor_label(slot)}\n"
            f"（{self_slot_bus_name(slot)} node={node}）做 CAN IAP。\n"
            "一次只升一台。是否继续？",
        ):
            return
        was_streaming = self._stream_thread is not None and self._stream_thread.is_alive()
        self._stop_stream()
        if was_streaming:
            time.sleep(0.05)
            self._log("已停止批量下行，准备电机 IAP")
        self._iap_drain_status()
        self._iap_busy = True
        self._iap_stop.clear()
        self._sync_action_buttons()
        self.iap_progress["value"] = 0
        self.var_iap_status.set("准备中...")
        self._iap_log_append(
            f"--- {iap_motor_label(slot)}  bus={bus} node={node} ---"
        )
        self._iap_worker = threading.Thread(
            target=self._iap_worker_run,
            args=(bus, node, path_a, path_b),
            daemon=True,
        )
        self._iap_worker.start()

    def _on_iap_abort(self) -> None:
        if not self._iap_busy:
            return
        self._iap_stop.set()
        try:
            self._iap_send(FUN_MOTOR_IAP_ABORT)
        except Exception:
            pass
        self.var_iap_status.set("正在中止...")
        self._iap_log_append("请求中止...")

    def _iap_worker_run(self, bus: int, node: int, path_a: Path, path_b: Path) -> None:
        ok = False
        msg = "电机升级结束"
        try:
            def log(text: str) -> None:
                self._iap_ui_q.put(("log", text))

            log(f"发送 0x40 begin bus={bus} node={node}")
            self._iap_send(FUN_MOTOR_IAP_BEGIN, bytes((bus, node, 0, 0)))
            st = self._iap_wait_status(lambda s: s[0] == IAP_PH_WAIT_IMG, 15.0)
            hsw_slot = st[3]
            if hsw_slot not in (0, 1):
                raise RuntimeError(f"HSW 槽非法: {hsw_slot}")
            fw_path = path_a if hsw_slot == 0 else path_b
            slot_name = "A" if hsw_slot == 0 else "B"
            log(f"HSW slot={slot_name}，选用 {fw_path}")
            if not fw_path.is_file():
                raise RuntimeError(f"缺少 Slot {slot_name} 固件：{fw_path}")
            data = fw_path.read_bytes()
            if not data:
                raise RuntimeError("固件为空")
            if len(data) > IAP_MAX_SIZE:
                raise RuntimeError(f"固件 {len(data)} B 超过上传上限 {IAP_MAX_SIZE} B（54 KiB）")
            crc = zlib.crc32(data) & 0xFFFFFFFF
            log(f"镜像 {len(data)} B  CRC32=0x{crc:08X}，开始 0x41 上传")
            off = 0
            while off < len(data):
                if self._iap_stop.is_set():
                    raise RuntimeError("已中止")
                chunk = data[off : off + IAP_CHUNK]
                self._iap_send(FUN_MOTOR_IAP_DATA, struct.pack("<I", off) + chunk)
                off += len(chunk)
                pct = int(off * 40 / len(data))
                self._iap_ui_q.put(("progress", (pct, f"上传镜像 {off}/{len(data)} B")))
                if (off // IAP_CHUNK) % 4 == 0:
                    time.sleep(0.002)
            log("发送 0x42 GO，H7 开始 CAN 擦写")
            self._iap_send(FUN_MOTOR_IAP_GO, struct.pack("<II", len(data), crc))
            self._iap_wait_status(lambda s: s[0] == IAP_PH_OK, 180.0)
            ok, msg = True, f"电机升级完成（Slot {slot_name}）"
            log(msg)
        except RuntimeError as exc:
            if str(exc) == "已中止":
                try:
                    self._iap_send(FUN_MOTOR_IAP_ABORT)
                except Exception:
                    pass
                ok, msg = False, "已中止"
                self._iap_ui_q.put(("log", msg))
            else:
                try:
                    self._iap_send(FUN_MOTOR_IAP_ABORT)
                except Exception:
                    pass
                ok, msg = False, str(exc)
                self._iap_ui_q.put(("log", "错误: " + str(exc)))
        except Exception as exc:
            try:
                self._iap_send(FUN_MOTOR_IAP_ABORT)
            except Exception:
                pass
            ok, msg = False, str(exc)
            self._iap_ui_q.put(("log", "错误: " + str(exc)))
        finally:
            self._iap_ui_q.put(("finished", (ok, msg)))

    def _refresh_ports(self) -> None:
        self._port_list_requested = True
        self._start_port_scan()

    def _start_port_scan(self, client: Optional[UsbLinkClient] = None) -> None:
        # Manual refresh and the silent-link watchdog share one driver query.
        if self._port_scan_pending:
            return
        self._port_scan_pending = True
        started = time.perf_counter()
        result = queue.SimpleQueue()

        def scan():
            try:
                ports = list_com_ports()
            except Exception:
                ports = None
            alive = False
            if client is not None:
                try:
                    names = {port_from_combo(item).upper() for item in ports or ()}
                    alive = client.is_alive() and (not names or client.port.upper() in names)
                except Exception:
                    pass
            result.put((ports, alive))

        def apply_scan():
            try:
                ports, alive = result.get_nowait()
            except queue.Empty:
                self.after(50, apply_scan)
                return
            self._port_scan_pending = False
            if self._port_list_requested:
                self._port_list_requested = False
                if ports is not None:
                    self._apply_port_list(ports)
            if client is not None and client is self._client and not self._ota_busy:
                # A frame received during a slow probe is newer evidence about this link.
                self._note_link_health(alive or self._last_link_feedback() >= started)

        threading.Thread(target=scan, name="enumerate-usb-ports", daemon=True).start()
        self.after(50, apply_scan)

    def _apply_port_list(self, ports) -> None:
        self.cmb_port["values"] = ports
        if not ports:
            if self._client is None and self._ota_client is None:
                self.var_port.set("")
            return

        def match_port(name: str) -> Optional[str]:
            want = (name or "").upper()
            if not want:
                return None
            for item in ports:
                if port_from_combo(item).upper() == want:
                    return item
            return None

        keep_client = self._client if self._client is not None else self._ota_client
        if keep_client is not None:
            keep = match_port(keep_client.port) or match_port(
                port_from_combo(self.var_port.get())
            )
            if keep:
                self.var_port.set(keep)
            return

        h7_ports = [item for item in ports if "[H7]" in item]
        if h7_ports:
            usbser = next(
                (
                    item
                    for item in h7_ports
                    if "usb 串行设备" in item.lower() or "usb serial device" in item.lower()
                ),
                None,
            )
            self.var_port.set(usbser or h7_ports[0])
            return
        keep = match_port(port_from_combo(self.var_port.get()))
        self.var_port.set(keep or ports[0])

    def _log(self, text: str) -> None:
        self.log.configure(state=tk.NORMAL)
        self.log.insert(tk.END, text + "\n")
        self.log.see(tk.END)
        self.log.configure(state=tk.DISABLED)

    def _clear_log(self) -> None:
        self.log.configure(state=tk.NORMAL)
        self.log.delete("1.0", tk.END)
        self.log.configure(state=tk.DISABLED)

    def _set_connected(self, connected: bool, port: str = "") -> None:
        self.btn_connect.configure(
            state=tk.DISABLED if connected or self._ota_busy or self._iap_busy else tk.NORMAL
        )
        self.btn_disconnect.configure(state=tk.NORMAL if connected else tk.DISABLED)
        self.cmb_link.configure(state=tk.DISABLED if connected else "readonly")
        if connected:
            self.var_led.set(f"●  已连接  {port}")
            self.lbl_led.configure(fg="#34D399")
        else:
            self.var_led.set("●  未连接")
            self.lbl_led.configure(fg="#F87171")
        self._sync_action_buttons()

    def _on_connect(self) -> None:
        if self._client is not None or self._ota_client is not None or self._ota_busy or self._iap_busy:
            return
        try:
            if self.var_link.get() == "ETH":
                host = (self.var_eth_ip.get() or "").strip()
                if not host:
                    messagebox.showwarning("提示", "请先扫描或填写 IP")
                    return
                client: Union[UsbLinkClient, EthLinkClient] = EthLinkClient(
                    host, ETH_DEFAULT_PORT
                )
            else:
                if serial is None:
                    messagebox.showerror(
                        "缺少依赖", "未安装 pyserial\n请执行：pip install pyserial"
                    )
                    return
                port = port_from_combo(self.var_port.get())
                if not port:
                    messagebox.showwarning("提示", "请选择 COM 口")
                    return
                client = UsbLinkClient(port)
            client.open()
        except (TimeoutError, OSError) as exc:
            if self.var_link.get() == "ETH":
                host = (self.var_eth_ip.get() or "").strip() or "(未填)"
                msg = (
                    f"连接 {host}:{ETH_DEFAULT_PORT} 超时/失败：{exc}\n\n"
                    "1. 点「扫描」，或填写串口日志里的 eth dhcp ip\n"
                    "2. PC 和 H7 都接在路由器的 LAN 口\n"
                    "3. 串口应看到 eth dhcp ip=... 和 eth host listen :5001"
                )
                messagebox.showerror("连接失败", msg)
                self._log(f"打开失败: {exc}")
                return
            messagebox.showerror("连接失败", str(exc))
            self._log(f"打开失败: {exc}")
            return
        except Exception as exc:
            messagebox.showerror("连接失败", str(exc))
            self._log(f"打开失败: {exc}")
            return
        self._client = client
        self._seq = 0
        self._tx_ok = 0
        self._tx_fail = 0
        self._tx_run_reset()
        self._link_watch_miss = 0
        self._reset_rx_stats()
        self._set_connected(True, client.port)
        self._update_status()
        self._start_rx()
        self._log(f"已打开 {client.port}")
        try:
            self._cap.note_link("link_up", str(client.port))
        except Exception:
            pass

    def _stop_stream(self) -> None:
        self._tx_run_pause()
        self._stream_stop.set()
        th = self._stream_thread
        if th is not None and th.is_alive() and th is not threading.current_thread():
            th.join(timeout=1.0)
        self._stream_thread = None
        self._tx_hz = 0.0
        self._set_win_timer(False)
        self.btn_stream.configure(text="开始连续")
        self.var_tx_hz.set("实际 — Hz")
        self._update_status()

    def _on_disconnect(self) -> None:
        self._ota_stop.set()
        self._iap_stop.set()
        if self._iap_busy:
            try:
                if self._client is not None:
                    self._client.send(pack_aa55(FUN_MOTOR_IAP_ABORT))
            except Exception:
                pass
        self._stop_stream()
        self._stop_rx()
        if self._ota_client is not None:
            try:
                self._ota_client.close()
            except Exception:
                pass
            self._ota_client = None
        if self._client is not None:
            self._client.close()
            self._client = None
        self._ota_busy = False
        self._iap_busy = False
        self._reset_rx_stats()
        self._reset_sine_session()
        self._set_connected(False)
        self._update_status()
        self._log("已断开")

    def _handle_link_lost(self, reason: str = "") -> None:
        """设备拔掉/复位/对端关闭时，把 UI 从「已连接」改回未连接。OTA 占用端口时不抢。"""
        if self._ota_busy or self._link_lost_handling:
            return
        if self._client is None:
            return
        self._link_lost_handling = True
        try:
            self._stop_stream()
            self._stop_rx()
            try:
                self._client.close()
            except Exception:
                pass
            self._client = None
            self._link_watch_miss = 0
            self._reset_rx_stats()
            self._reset_sine_session()
            self._set_connected(False)
            self._update_status()
            self._refresh_ports()
            note = f"（{reason}）" if reason else ""
            self._log(f"连接已断开{note}")
            try:
                self._cap.note_link("link_lost", reason or "")
            except Exception:
                pass
        finally:
            self._link_lost_handling = False

    def _last_link_feedback(self) -> float:
        with self._lock:
            return max(self._rx_last_t, self._board_last_t)

    def _note_link_health(self, alive: bool) -> None:
        if alive:
            self._link_watch_miss = 0
        else:
            self._link_watch_miss += 1
            if self._link_watch_miss >= LINK_WATCH_MISS:
                self._handle_link_lost("链路检测失败")

    def _watch_link(self) -> None:
        client = self._client
        try:
            if client is None or self._ota_busy or self._link_lost_handling:
                return
            if isinstance(client, UsbLinkClient):
                if time.perf_counter() - self._last_link_feedback() <= LINK_WATCH_MS / 1000:
                    self._note_link_health(True)
                else:
                    self._start_port_scan(client)
            else:
                try:
                    alive = client.is_alive()
                except Exception:
                    alive = False
                self._note_link_health(alive)
        finally:
            self.after(LINK_WATCH_MS, self._watch_link)

    def _on_zero(self) -> None:
        for v in self.var_self:
            v.set("0.0")
        for i in range(MIT_MOTOR_NUM):
            self.var_mit_pos[i].set("0.0")
            self.var_mit_vel[i].set("0.0")
            self.var_mit_iq[i].set("0.0")
        self._log("已全部置零")
        if self._stream_thread is not None and self._stream_thread.is_alive():
            # Never replace a moving position snapshot with the zero UI values.
            self._retarget_downlink(force=True)
        else:
            self._reset_sine_session()
            self._refresh_snapshot()

    def _reset_sine_session(self) -> None:
        with self._lock:
            self._sine_latched = False
            self._sine_t = 0.0
            self._downlink_plan = None
            self._downlink_phase_started = False
            self._downlink_last_sent = None

    def _downlink_current_positions(self) -> tuple[float, ...]:
        """A batch commands all twenty axes: never assume an unknown axis is at 0."""
        feedback_reader = getattr(self, "_feedback", None)
        if feedback_reader is not None:
            feedback = feedback_reader()
        else:
            with self._lock:
                payload, stamp = self._telem_latest, self._rx_last_t
            feedback = {}
            if payload is not None and time.perf_counter() - stamp <= 0.5:
                _, mit_mask, _, mask = struct.unpack_from("<HHII", payload)
                for i in range(SELF_MOTOR_NUM):
                    if mask & (1 << i):
                        position = struct.unpack_from("<f", payload, 16 + i * 24)[0]
                        if math.isfinite(position):
                            feedback[f"S{i:02d}"] = position
                for i in range(MIT_MOTOR_NUM):
                    raw = payload[444 + i * 20:464 + i * 20]
                    if mit_mask & (1 << i) and mit_ident_ok(raw, i):
                        feedback[f"MIT{i}"] = parse_mit_status20(raw)["pos_deg"] / MIT_GEAR_RATIO
        ids = tuple(f"S{i:02d}" for i in range(SELF_MOTOR_NUM)) + ("MIT0", "MIT1")
        missing = [mid for mid in ids if mid not in feedback or not math.isfinite(feedback[mid])]
        if missing:
            locations = []
            for mid in missing:
                if mid.startswith("S"):
                    slot = int(mid[1:])
                    bus = 1 if slot < 8 else 2 if slot < 16 else 3
                    node = slot+1 if slot < 8 else slot-7 if slot < 16 else slot-15
                    locations.append(f"{mid}（CAN{bus} M{node}）")
                else:
                    locations.append(mid)
            raise RuntimeError("缺少新鲜位置反馈，未发送位置目标：" + "、".join(locations)
                + "。请检查这些电机的上行／在线状态。整包会下发全部 20 轴，不能以零位或历史下发值冒充实测位置。")
        return tuple(feedback[mid] for mid in ids)

    def _read_values(self) -> tuple[list[float], list[float], list[float], list[float]]:
        self_pos = [_parse_float(v.get()) for v in self.var_self]
        mit_pos = [_parse_float(v.get()) for v in self.var_mit_pos]
        mit_vel = [_parse_float(v.get()) for v in self.var_mit_vel]
        mit_iq = [_parse_float(v.get()) for v in self.var_mit_iq]
        return self_pos, mit_pos, mit_vel, mit_iq

    def _read_downlink_speeds(self) -> tuple[float, float]:
        linear = float(self.var_downlink_linear_speed.get())
        rotary = float(self.var_downlink_rotary_speed.get())
        if not all(math.isfinite(v) and v > 0 for v in (linear, rotary)):
            raise ValueError("直线和旋转峰值速度上限必须为大于零的有限数字")
        return linear, rotary

    def _save_downlink_initial_config(self) -> None:
        temporary = None
        try:
            linear, rotary = self._read_downlink_speeds()
            document = validate_downlink_initial_config({
                "schema": "a3_downlink_initial_v1", "linear_peak_mm_s": linear,
                "rotary_peak_deg_s": rotary, "rate_hz": self.var_rate.get(),
                "wave": self.var_wave.get(), "sine_mode": self.var_sine_mode.get(),
                "minimum_move_s": self.var_sine_period.get(),
                "self_pos": [float(v.get()) for v in self.var_self],
                "mit_position_output_deg": [float(v.get()) for v in self.var_mit_pos],
                "mit_velocity_output_rpm": [float(v.get()) for v in self.var_mit_vel],
                "mit_iq_a": [float(v.get()) for v in self.var_mit_iq],
            })
            path = DOWNLINK_INITIAL_CONFIG_PATH
            path.parent.mkdir(parents=True, exist_ok=True)
            temporary = path.with_name(f".{path.name}.{time.time_ns()}.tmp")
            with temporary.open("x", encoding="utf-8", newline="\n") as stream:
                json.dump(document, stream, ensure_ascii=False, allow_nan=False, indent=2)
                stream.write("\n")
                stream.flush()
                os.fsync(stream.fileno())
            temporary.replace(path)
            self.var_downlink_config_status.set("启动配置已保存")
            self._log(f"已保存下行启动配置：{path}；下次打开恢复本页参数，不自动发送")
        except (OSError, ValueError, TypeError, KeyError) as exc:
            self.var_downlink_config_status.set("启动配置保存失败")
            messagebox.showerror("保存启动配置", str(exc))
        finally:
            if temporary is not None and temporary.exists():
                try:
                    temporary.unlink()
                except OSError as exc:
                    self._log(f"启动配置临时文件未清除：{exc}")

    def _load_downlink_initial_config(self) -> None:
        path = DOWNLINK_INITIAL_CONFIG_PATH
        try:
            if not path.is_file():
                return
            with path.open(encoding="utf-8-sig") as stream:
                document = validate_downlink_initial_config(json.load(stream))
        except (OSError, ValueError, TypeError, KeyError, OverflowError) as exc:
            self.var_downlink_config_status.set("配置无效，使用默认值")
            self._log(f"下行启动配置未加载，保持默认参数：{exc}")
            return
        for variable, key in ((self.var_downlink_linear_speed, "linear_peak_mm_s"),
                              (self.var_downlink_rotary_speed, "rotary_peak_deg_s"),
                              (self.var_sine_period, "minimum_move_s")):
            variable.set(f"{document[key]:g}")
        self.var_rate.set(str(document["rate_hz"]))
        self.var_wave.set(document["wave"])
        self.var_sine_mode.set(document["sine_mode"])
        for variables, key in ((self.var_self, "self_pos"), (self.var_mit_pos, "mit_position_output_deg"),
                               (self.var_mit_vel, "mit_velocity_output_rpm"), (self.var_mit_iq, "mit_iq_a")):
            for variable, value in zip(variables, document[key]):
                variable.set(f"{value:.12g}")
        self.var_downlink_config_status.set("已加载启动配置")
        self._log(f"已加载下行启动配置：{path}；尚未发送运动命令")

    def _refresh_snapshot(self) -> None:
        self_pos, mit_pos, mit_vel, mit_iq = self._read_values()
        with self._lock:
            self._snap_self = tuple(self_pos)
            self._snap_mit_pos = tuple(mit_pos)
            self._snap_mit_vel = tuple(mit_vel)
            self._snap_mit_iq = tuple(mit_iq)

    def _refresh_mit_ff_snapshot(self) -> None:
        _, _, mit_vel, mit_iq = self._read_values()
        with self._lock:
            self._snap_mit_vel = tuple(mit_vel)
            self._snap_mit_iq = tuple(mit_iq)

    def _step_downlink_position(self, dt: float) -> bool:
        with self._lock:
            if self._downlink_plan is None:
                raise RuntimeError("位置过渡尚未初始化")
            if self._downlink_phase_started:
                self._sine_t += max(0.0, dt)
            else:
                # The first packet is exactly the feedback / last-sent start.
                self._downlink_phase_started = True
            positions, self._sine_t, complete = self._downlink_plan.sample(self._sine_t)
            self._snap_self = positions[:SELF_MOTOR_NUM]
            self._snap_mit_pos = positions[SELF_MOTOR_NUM:]
            return complete

    def _latch_sine_if_needed(self, once=False) -> None:
        period = _parse_float(self.var_sine_period.get(), 2.0)
        use_sine = self.var_wave.get() == "正弦"
        cyclic = use_sine and not once and self.var_sine_mode.get() == "循环往复"
        self_pos, mit_pos, mit_vel, mit_iq = self._read_values()
        if not all(math.isfinite(p) for p in self_pos + mit_pos + mit_vel + mit_iq):
            raise ValueError("下行输入必须为有限数字")
        start = self._downlink_current_positions()
        linear, rotary = self._read_downlink_speeds()
        plan = DownlinkPositionSine(start, self_pos + mit_pos, period, cyclic, linear, rotary)
        with self._lock:
            self._downlink_plan = plan
            self._downlink_phase_started = False
            self._downlink_last_sent = start
            self._downlink_once = once
            self._downlink_use_sine = use_sine
            self._snap_self, self._snap_mit_pos = start[:SELF_MOTOR_NUM], start[SELF_MOTOR_NUM:]
            self._snap_mit_vel = tuple(mit_vel)
            self._snap_mit_iq = tuple(mit_iq)
            self._sine_period = plan.duration
            self._sine_cyclic = cyclic
            self._sine_t = 0.0
            self._sine_latched = True

    def _retarget_downlink(self, force=False) -> None:
        """Live edits in hold mode (and Zero) start another smooth position move."""
        self_pos, mit_pos, mit_vel, mit_iq = self._read_values()
        target = tuple(self_pos + mit_pos)
        if not all(math.isfinite(p) for p in target + tuple(mit_vel + mit_iq)):
            raise ValueError("下行输入必须为有限数字")
        period = _parse_float(self.var_sine_period.get(), 2.0)
        with self._downlink_command_lock:
            with self._lock:
                previous = self._downlink_plan
                if previous is None or self._downlink_last_sent is None:
                    raise RuntimeError("位置过渡尚未初始化")
                if force or target != previous.target:
                    linear, rotary = self._read_downlink_speeds()
                    plan = DownlinkPositionSine(self._downlink_last_sent, target, period, False, linear, rotary)
                    self._downlink_plan = plan
                    self._downlink_phase_started = False
                    self._sine_t, self._sine_period, self._sine_cyclic = 0.0, plan.duration, False
                    if force:
                        self._downlink_use_sine = False
                self._snap_mit_vel = tuple(mit_vel)
                self._snap_mit_iq = tuple(mit_iq)

    def _set_win_timer(self, enable: bool) -> None:
        if enable == self._win_timer_on:
            return
        _win_timer_resolution(enable)
        self._win_timer_on = enable

    def _wait_until(self, deadline: float) -> None:
        """等到 deadline。超过 2ms 用 Event 睡；短间隔自旋，并定期让出 GIL，避免 500Hz 卡界面。"""
        stop = self._stream_stop
        while not stop.is_set():
            remain = deadline - time.perf_counter()
            if remain <= 0.0:
                return
            if remain > 0.002:
                stop.wait(remain - 0.001)
                continue
            spins = 0
            while time.perf_counter() < deadline and not stop.is_set():
                spins += 1
                if (spins & 63) == 0:
                    time.sleep(0)
            return

    def _reset_rx_stats(self) -> None:
        with self._lock:
            self._rx_ok = 0
            self._rx_hz = 0.0
            self._rx_hz_n = 0
            self._rx_hz_t0 = time.perf_counter()
            self._rx_last_t = 0.0
            self._telem_latest = None
            self._protect_latest = [None] * SELF_MOTOR_NUM
            self._board_latest = None
            self._board_last_t = 0.0
            self._touch_latest = [None] * TOUCH_SLOT_NUM
            self._touch_ack = ["—"] * TOUCH_SLOT_NUM
            self._touch_info = ["—"] * TOUCH_SLOT_NUM
            self._touch_last_t = [0.0] * TOUCH_SLOT_NUM
            for src in range(TOUCH_SLOT_NUM):
                for slot in range(3):
                    self._touch_hist[src][slot].clear()
        if hasattr(self, "var_rx_hz"):
            self.var_rx_hz.set("接收 — Hz")

    def _start_rx(self) -> None:
        self._stop_rx()
        if self._client is None:
            return
        self._rx_stop = threading.Event()
        with self._lock:
            self._rx_hz_n = 0
            self._rx_hz_t0 = time.perf_counter()
        self._rx_thread = threading.Thread(target=self._rx_loop, args=(self._client, self._rx_stop), daemon=True)
        self._rx_thread.start()

    def _stop_rx(self) -> None:
        self._rx_stop.set()
        th = self._rx_thread
        if th is not None and th.is_alive() and th is not threading.current_thread():
            th.join(timeout=0.6)
        self._rx_thread = None

    def _rx_loop(self, client, stop: threading.Event) -> None:
        buf = bytearray()
        while not stop.is_set():
            try:
                chunk = client.recv()
            except Exception as exc:
                if not stop.is_set():
                    self._link_errors.put((client, str(exc)))
                break
            if stop.is_set():
                break
            if not chunk:
                continue
            buf.extend(chunk)
            for frame in pop_aa55_frames(buf):
                if len(frame) < 8:
                    continue
                if frame[4] != DEV_TELEM:
                    continue
                fun = frame[5]
                plen = int.from_bytes(frame[2:4], "little")
                if fun == FUN_MOTOR_IAP_STATUS:
                    if plen >= IAP_STATUS_LEN:
                        payload = bytes(frame[6 : 6 + IAP_STATUS_LEN])
                        try:
                            self._iap_status_q.put_nowait(payload)
                        except queue.Full:
                            try:
                                self._iap_status_q.get_nowait()
                            except queue.Empty:
                                pass
                            try:
                                self._iap_status_q.put_nowait(payload)
                            except queue.Full:
                                pass
                    continue
                if fun == FUN_BOARD_TELEM:
                    if plen < BOARD_TELEM_PAYLOAD_LEN:
                        continue
                    payload = frame[6 : 6 + BOARD_TELEM_PAYLOAD_LEN]
                    now = time.perf_counter()
                    with self._lock:
                        self._board_latest = payload
                        self._board_last_t = now
                    if self._cap.active():
                        try:
                            self._cap.note_board(bytes(payload), now, time.time())
                        except Exception:
                            pass
                    continue
                if fun == FUN_TOUCH_DATA:
                    if plen < 6:
                        continue
                    src = frame[6]
                    cmd = frame[8]
                    dlen = int.from_bytes(frame[10:12], "little")
                    if src >= TOUCH_SLOT_NUM:
                        continue
                    data = bytes(frame[12 : 12 + min(dlen, max(0, plen - 6))])
                    parsed = parse_touch_data(cmd, data)
                    parsed["cmd"] = cmd
                    parsed["bus"] = frame[7]
                    parsed["status"] = frame[9]
                    means = [0.0, 0.0, 0.0]
                    if parsed.get("kind") == "multi":
                        for i, pt in enumerate(parsed.get("parts") or []):
                            if i < 3:
                                means[i] = float(pt.get("mean") or 0.0) if pt.get("valid") else 0.0
                    elif parsed.get("kind") == "single":
                        means[0] = float(parsed.get("mean") or 0.0)
                    now = time.perf_counter()
                    if self._cap.active():
                        try:
                            self._cap.note_touch(src, parsed, now, time.time())
                        except Exception:
                            pass
                    ts_ms = int(parsed.get("ts") or 0)
                    t_axis = (ts_ms * 0.001) if ts_ms > 0 else now
                    with self._lock:
                        self._touch_latest[src] = parsed
                        self._touch_last_t[src] = now
                        t_cut = t_axis - TOUCH_CURVE_S
                        for i in range(3):
                            hist = self._touch_hist[src][i]
                            hist.append((t_axis, means[i]))
                            while hist and hist[0][0] < t_cut:
                                hist.popleft()
                    continue
                if fun == FUN_TOUCH_ACK:
                    if plen < 6:
                        continue
                    src = frame[6]
                    cmd = frame[7]
                    ack = frame[8]
                    info_len = int.from_bytes(frame[10:12], "little")
                    info = bytes(frame[12 : 12 + min(info_len, max(0, plen - 6))])
                    txt = TOUCH_ACK_NAME.get(ack, f"ack={ack}")
                    if cmd == TOUCH_CMD_INFO and ack == 0 and len(info) >= 40:
                        ver = info[0:8].split(b"\x00", 1)[0].decode("ascii", "ignore")
                        sn = info[8:24].split(b"\x00", 1)[0].decode("ascii", "ignore")
                        rows, cols = info[24], info[25]
                        freq = int.from_bytes(info[30:32], "little")
                        mode = TOUCH_MODE_NAME.get(info[32], str(info[32]))
                        txt = (
                            f"{txt}  {ver}  SN={sn}  {rows}x{cols}  {freq}Hz  {mode}"
                        )
                    if src < TOUCH_SLOT_NUM:
                        with self._lock:
                            self._touch_ack[src] = f"0x{cmd:02X}  {txt}"
                            if cmd == TOUCH_CMD_INFO and ack == 0:
                                self._touch_info[src] = txt
                    continue
                if fun == FUN_PROTECT:
                    if plen < 8:
                        continue
                    slot = frame[10]
                    ot = frame[8]
                    oc = frame[9]
                    if slot >= SELF_MOTOR_NUM or ot > 1 or oc > 1 or (ot | oc) == 0:
                        continue
                    now = time.perf_counter()
                    with self._lock:
                        self._protect_latest[slot] = (ot, oc, now)
                    if self._cap.active():
                        try:
                            self._cap.note_protect(frame[6], frame[7], ot, oc, slot, now, time.time())
                        except Exception:
                            pass
                    continue
                if fun != FUN_HAND_TELEM:
                    continue
                if plen < HAND_TELEM_SELF_LEN:
                    continue
                take = HAND_TELEM_PAYLOAD_LEN if plen >= HAND_TELEM_PAYLOAD_LEN else HAND_TELEM_SELF_LEN
                payload = frame[6 : 6 + take]
                now = time.perf_counter()
                if self._cap.active():
                    try:
                        self._cap.on_hand_telem(bytes(payload), now, time.time())
                    except Exception:
                        pass
                with self._lock:
                    self._telem_latest = payload
                    self._rx_ok += 1
                    self._rx_last_t = now
                    self._rx_hz_n += 1
                    elapsed = now - self._rx_hz_t0
                    if elapsed >= 0.5:
                        self._rx_hz = self._rx_hz_n / elapsed
                        self._rx_hz_n = 0
                        self._rx_hz_t0 = now

    def _visible_tab(self) -> str:
        try:
            cur = self.nb.select()
        except tk.TclError:
            return ""
        if cur == str(self.tab_up):
            return "up"
        if cur == str(self.tab_touch):
            return "touch"
        return ""

    def _flush_telem_ui(self) -> None:
        tab = self._visible_tab()
        if tab == "up":
            with self._lock:
                payload = self._telem_latest
                self._telem_latest = None
                board = self._board_latest
                board_t = self._board_last_t
            if payload is not None:
                self._apply_telem(payload)
            self._apply_protect_ui()
            self._apply_board_telem(board, board_t)
        elif tab == "touch":
            self._apply_touch_ui()
        self._update_status()

    def _apply_board_telem(self, payload: Optional[bytes], last_t: float) -> None:
        if not hasattr(self, "lbl_board_ntc_c"):
            return
        if payload is None or len(payload) < BOARD_TELEM_PAYLOAD_LEN:
            self._set_board_metric(self.var_board_ntc_c, self.lbl_board_ntc_c, "—")
            self._set_board_metric(self.var_board_ntc_b, self.lbl_board_ntc_b, "—")
            self._set_board_metric(self.var_board_vin24, self.lbl_board_vin24, "—")
            self._set_board_link_state("wait")
            return
        _seq, ntc_c, ntc_b, vin_mv = BOARD_TELEM.unpack_from(payload, 0)
        self._set_board_metric(self.var_board_ntc_c, self.lbl_board_ntc_c, decode_board_temp(ntc_c))
        self._set_board_metric(self.var_board_ntc_b, self.lbl_board_ntc_b, decode_board_temp(ntc_b))
        self._set_board_metric(self.var_board_vin24, self.lbl_board_vin24, decode_vin24_mv(vin_mv))
        stale = last_t <= 0.0 or (time.perf_counter() - last_t) > BOARD_TELEM_STALE_S
        self._set_board_link_state("stale" if stale else "online")

    def _apply_touch_ui(self) -> None:
        if not hasattr(self, "_touch_state") or len(self._touch_state) < TOUCH_SLOT_NUM:
            return
        now = time.perf_counter()
        with self._lock:
            latest = list(self._touch_latest)
            last_t = list(self._touch_last_t)
            acks = list(self._touch_ack)
        for i in range(TOUCH_SLOT_NUM):
            age = now - last_t[i] if last_t[i] > 0.0 else 1e9
            online = age <= TOUCH_STALE_S
            info = latest[i]
            if info is None:
                self._touch_state[i].set("等待" if last_t[i] <= 0.0 else "超时")
                self._touch_meta[i].set("seq=—  cmd=—")
            else:
                self._touch_state[i].set("在线" if online else "超时")
                cmd = int(info.get("cmd", 0))
                seq = info.get("seq", 0)
                kind = TOUCH_CMD_NAME.get(cmd, f"0x{cmd:02X}")
                self._touch_meta[i].set(f"seq={seq}  {kind}")
                if info.get("kind") == "multi":
                    parts = info.get("parts") or []
                    slots = TOUCH_PART_SLOTS[i]
                    for ui_i, slot in enumerate(slots):
                        if slot >= len(parts) or parts[slot] is None:
                            self._touch_part[i][ui_i].set(f"{TOUCH_PART_NAME[slot]}  无效")
                            self._touch_draw_heat(self._touch_cv[i][ui_i], 0, 0, [])
                            continue
                        pt = parts[slot]
                        flag = "有效" if pt.get("valid") else "无效"
                        self._touch_part[i][ui_i].set(
                            f"{TOUCH_PART_NAME[slot]}  {flag}  "
                            f"{pt.get('rows', 0)}x{pt.get('cols', 0)}"
                        )
                        if pt.get("valid"):
                            self._touch_draw_heat(
                                self._touch_cv[i][ui_i],
                                int(pt.get("rows", 0)),
                                int(pt.get("cols", 0)),
                                pt.get("vals") or [],
                            )
                        else:
                            self._touch_draw_heat(self._touch_cv[i][ui_i], 0, 0, [])
                elif info.get("kind") == "single":
                    slots = TOUCH_PART_SLOTS[i]
                    self._touch_part[i][0].set(
                        f"阵列  {info.get('rows', 0)}x{info.get('cols', 0)}  "
                        f"n={info.get('ok', 0)}  mean={info.get('mean', 0):.0f}  max={info.get('mx', 0):.0f}"
                    )
                    self._touch_draw_heat(
                        self._touch_cv[i][0],
                        int(info.get("rows", 0)),
                        int(info.get("cols", 0)),
                        info.get("vals") or [],
                    )
                    for ui_i in range(1, len(slots)):
                        self._touch_part[i][ui_i].set(f"{TOUCH_PART_NAME[slots[ui_i]]}  —")
                        self._touch_draw_heat(self._touch_cv[i][ui_i], 0, 0, [])
            self._touch_ack_var[i].set("应答  " + (acks[i] if acks[i] else "—"))
        if now - getattr(self, "_touch_curve_draw_t", 0.0) >= 0.2:
            self._touch_curve_draw_t = now
            self._touch_draw_curve()

    def _tree_col(self, iid: str, col: str, val: str) -> None:
        cache = getattr(self, "_telem_cell", None)
        if cache is None:
            cache = {}
            self._telem_cell = cache
        key = (iid, col)
        if cache.get(key) == val:
            return
        cache[key] = val
        self.uplink_tree.set(iid, col, val)

    def _tree_tag(self, iid: str, tags: tuple[str, str]) -> None:
        cache = getattr(self, "_telem_tag", None)
        if cache is None:
            cache = {}
            self._telem_tag = cache
        if cache.get(iid) == tags:
            return
        cache[iid] = tags
        self.uplink_tree.item(iid, tags=tags)

    def _apply_protect_ui(self) -> None:
        if not hasattr(self, "uplink_tree") or len(getattr(self, "_uplink_iids", ())) < SELF_MOTOR_NUM:
            return
        now = time.perf_counter()
        with self._lock:
            latest = list(self._protect_latest)
        for slot in range(SELF_MOTOR_NUM):
            rec = latest[slot]
            if rec is None or (now - rec[2]) > PROTECT_STALE_S:
                txt = "—"
            elif rec[0] and rec[1]:
                txt = "过温+过流"
            elif rec[0]:
                txt = "过温"
            else:
                txt = "过流"
            self._tree_col(self._uplink_iids[slot], "prot", txt)

    def _apply_telem(self, payload: bytes) -> None:
        if len(payload) < HAND_TELEM_SELF_LEN:
            return
        if len(self._uplink_iids) < SELF_MOTOR_NUM:
            return
        _seq, mit_mask, _tick, mask = HAND_TELEM_HDR.unpack_from(payload, 0)
        off = HAND_TELEM_HDR_LEN
        for slot in range(SELF_MOTOR_NUM):
            homing, pos, iq, iq_ref, pref, grav_mA, temp_centi = SELF_TELEM_SLOT.unpack_from(
                payload, off
            )
            off += HAND_TELEM_SLOT_BYTES
            iid = self._uplink_iids[slot]
            unit = self_slot_unit(slot)
            alive = ((mask >> slot) & 1) != 0
            raw24 = payload[off - HAND_TELEM_SLOT_BYTES : off]
            self._tree_col(iid, "home", decode_homing_or_theta(homing))
            self._tree_col(iid, "pos", f"{pos:.3f} {unit}")
            self._tree_col(iid, "pref", f"{pref:.3f} {unit}")
            self._tree_col(iid, "iq", f"{iq:.3f}")
            self._tree_col(iid, "iqref", f"{iq_ref:.3f}")
            if slot_is_open_spin(raw24):
                freq = struct.unpack_from("<f", raw24, 20)[0]
                self._tree_col(iid, "grav", f"{freq:.2f} Hz")
                self._tree_col(iid, "temp", "—")
            else:
                self._tree_col(iid, "grav", decode_grav_iq_mA(grav_mA))
                self._tree_col(iid, "temp", decode_mcu_temp(temp_centi))
            self._tree_col(iid, "state", "在线" if alive else "超时")
            self._tree_tag(iid, self._telem_row_tags(slot, "online" if alive else "stale"))
        if len(payload) >= HAND_TELEM_PAYLOAD_LEN:
            self._apply_mit_telem(mit_mask, payload[HAND_TELEM_SELF_LEN:HAND_TELEM_PAYLOAD_LEN])

    def _apply_mit_telem(self, mask: int, raw40: bytes) -> None:
        if len(raw40) < MIT_MOTOR_NUM * MIT_STATUS_BYTES:
            return
        if len(self._uplink_iids) < SELF_MOTOR_NUM + MIT_MOTOR_NUM:
            return
        off = 0
        for idx in range(MIT_MOTOR_NUM):
            raw = bytes(raw40[off : off + MIT_STATUS_BYTES])
            off += MIT_STATUS_BYTES
            row = SELF_MOTOR_NUM + idx
            iid = self._uplink_iids[row]
            alive = ((mask >> idx) & 1) != 0
            parsed = parse_mit_status20(raw)
            valid = mit_ident_ok(raw, idx) or alive
            if parsed is None or not valid:
                self._tree_col(iid, "home", "—")
                self._tree_col(iid, "pos", "—")
                self._tree_col(iid, "pref", "—")
                self._tree_col(iid, "iq", "—")
                self._tree_col(iid, "iqref", "—")
                self._tree_col(iid, "grav", "—")
                self._tree_col(iid, "temp", "—")
                self._tree_col(iid, "state", "等待")
                self._tree_tag(iid, self._telem_row_tags(row, "wait"))
                continue
            fault_txt = fmt_mit_faults(parsed["faults"], parsed["fault"])
            home = f"{fmt_mit_state(parsed['state'])} / {fmt_mit_calib(parsed['calib'])}"
            if alive:
                state_txt = fault_txt if fault_txt else "在线"
                tag = "online"
            else:
                state_txt = "超时" if not fault_txt else f"超时 {fault_txt}"
                tag = "stale"
            self._tree_col(iid, "home", home)
            self._tree_col(iid, "pos", f"{mit_motor_to_out(parsed['pos_deg']):.3f} deg")
            self._tree_col(iid, "pref", f"{mit_motor_to_out(parsed['vel_rpm']):.1f} rpm")
            self._tree_col(iid, "iq", f"{parsed['iq_a']:.3f} A")
            self._tree_col(iid, "iqref", f"{parsed['vbus_v']:.1f} V")
            self._tree_col(iid, "grav", fmt_mit_mode(parsed["mode"]))
            self._tree_col(iid, "temp", fmt_mit_type(parsed["mtype"]))
            self._tree_col(iid, "state", state_txt)
            self._tree_tag(iid, self._telem_row_tags(row, tag))

    def _refresh_rx_hz_display(self) -> tuple[float, int]:
        with self._lock:
            last_t = self._rx_last_t
            rx_hz = self._rx_hz
            rx_ok = self._rx_ok
        if last_t <= 0.0 or (time.perf_counter() - last_t) > 1.0:
            rx_hz = 0.0
            with self._lock:
                self._rx_hz = 0.0
        if hasattr(self, "var_rx_hz"):
            if rx_hz > 0.0:
                kbps = rx_hz * HAND_TELEM_WIRE_LEN * 8.0 / 1000.0
                self.var_rx_hz.set(f"接收 {rx_hz:.1f} Hz  ·  {kbps:.1f} kbps")
                if hasattr(self, "lbl_rx_hz"):
                    self.lbl_rx_hz.configure(style="RxHz.TLabel")
            else:
                self.var_rx_hz.set("接收 — Hz")
                if hasattr(self, "lbl_rx_hz"):
                    self.lbl_rx_hz.configure(style="Muted.TLabel")
        return rx_hz, rx_ok

    def _tx_run_reset(self) -> None:
        self._tx_run_accum_s = 0.0
        self._tx_run_t0 = None

    def _tx_run_pause(self) -> None:
        if self._tx_run_t0 is None:
            return
        self._tx_run_accum_s += time.perf_counter() - self._tx_run_t0
        self._tx_run_t0 = None

    def _tx_run_resume(self) -> None:
        if self._tx_run_t0 is None:
            self._tx_run_t0 = time.perf_counter()

    def _tx_run_text(self) -> str:
        sec = self._tx_run_accum_s
        if self._tx_run_t0 is not None:
            sec += time.perf_counter() - self._tx_run_t0
        if sec < 0.0:
            sec = 0.0
        total = int(sec)
        h = total // 3600
        m = (total % 3600) // 60
        s = total % 60
        return f"{h:02d}:{m:02d}:{s:02d}"

    def _update_status(self) -> None:
        hz_txt = f"{self._tx_hz:.1f} Hz" if self._tx_hz > 0.0 else "— Hz"
        self.var_tx_hz.set(f"实际 {hz_txt}")
        rx_hz, rx_ok = self._refresh_rx_hz_display()
        rx_hz_txt = f"{rx_hz:.1f} Hz" if rx_hz > 0.0 else "— Hz"
        self.var_status.set(
            f"seq={self._seq}    TX={self._tx_ok}  fail={self._tx_fail}  {hz_txt}    "
            f"RX={rx_ok}  {rx_hz_txt}    运行 {self._tx_run_text()}    "
            f"下行 {HAND_BATCH_WIRE_LEN}B / 上行 {HAND_TELEM_WIRE_LEN}B+{BOARD_TELEM_WIRE_LEN}B"
        )

    def _send_one(self, dump_hex: bool = False, buf: bytearray | None = None) -> None:
        if self._ota_busy or self._iap_busy:
            raise RuntimeError("升级进行中，已停止下行")
        client = self._client
        if client is None:
            raise RuntimeError("未连接")
        if buf is None:
            buf = bytearray(HAND_BATCH_WIRE_LEN)
        with self._lock:
            self_pos = self._snap_self
            mit_output_pos = self._snap_mit_pos
            mit_pos = tuple(mit_out_to_motor(p) for p in mit_output_pos)
            mit_vel = tuple(mit_out_to_motor(v) for v in self._snap_mit_vel)
            mit_iq = self._snap_mit_iq
            seq = self._seq
            self._seq = (seq + 1) & 0xFF
        pack_hand_batch_into(buf, seq, self_pos, mit_pos, mit_vel, mit_iq)
        ok = False
        err = None
        try:
            client.send(buf)
            ok = True
        except Exception as exc:
            err = str(exc)
            raise
        finally:
            if ok:
                with self._lock:
                    self._tx_ok += 1
                    self._downlink_last_sent = tuple(self_pos) + tuple(mit_output_pos)
            try:
                self._cap.note_batch(
                    "manual_once" if dump_hex else "stream",
                    seq,
                    self_pos,
                    mit_pos,
                    mit_vel,
                    mit_iq,
                    ok,
                    err,
                )
            except Exception:
                pass
        if dump_hex:
            head = bytes(buf[:16])
            self.after(0, lambda: self._log(f"TX seq={seq} {head.hex(' ')} ... ({len(buf)}B)"))
            self.after(0, self._update_status)

    def _on_send_once(self) -> None:
        # A single target needs a sampled transition, not one stepped target packet.
        if self._stream_thread is not None and self._stream_thread.is_alive():
            messagebox.showinfo("提示", "请先停止连续发送，再执行单次平滑到达")
            return
        self._start_downlink_position(once=True)

    def _start_downlink_position(self, once=False) -> None:
        if self._ota_busy or self._iap_busy:
            messagebox.showwarning("提示", "升级进行中，无法下发")
            return
        if self._client is None:
            messagebox.showwarning("提示", "请先连接")
            return
        try:
            hz = int(self.var_rate.get())
            if hz <= 0:
                raise ValueError("发送频率须大于零")
            # Each start, including restart after a pause, uses fresh feedback.
            self._latch_sine_if_needed(once=once)
        except Exception as exc:
            self._tx_fail += 1
            self._update_status()
            self._log(f"发送失败: {exc}")
            messagebox.showerror("发送失败", str(exc))
            return
        mode = "半余弦单程到达后停止发包" if once else ("正弦循环往复" if self._sine_cyclic else "半余弦单程到达后持续保持")
        span = "往返周期" if self._sine_cyclic else "单程时间"
        distance = max(abs(b-a) for a, b in zip(self._downlink_plan.start, self._downlink_plan.target))
        self._log(f"{mode}：当前位置→目标，{span} T={self._sine_period:.3f}s，{hz} Hz；"
            f"峰值上限：直线 {self._downlink_plan.linear_speed_mm_s:g} mm/s、"
            f"旋转输出轴 {self._downlink_plan.rotary_speed_deg_s:g}°/s；转速/前馈保持框值")
        if distance <= 1e-9:
            self._log("当前位置与目标相同：位置包保持不变；观察往返请设置不同目标并选正弦＋循环往复后开始连续")
        self._set_win_timer(True)
        self._tx_run_resume()
        self._stream_stop.clear()
        self._stream_thread = threading.Thread(target=self._stream_loop, args=(1.0 / hz, True), daemon=True)
        self._stream_thread.start()
        self.btn_stream.configure(text="停止连续")
        self.after(80, self._poll_stream_ui)

    def _stream_loop(self, period_s: float, use_sine: bool) -> None:
        next_t = time.perf_counter()
        hz_t0 = next_t
        hz_n = 0
        last_fail_log_t = 0.0
        eth_to_n = 0
        buf = bytearray(HAND_BATCH_WIRE_LEN)
        last_step = next_t
        session_client = self._client
        while not self._stream_stop.is_set():
            self._wait_until(next_t)
            if self._stream_stop.is_set():
                break
            if self._client is not session_client:
                break
            try:
                self._downlink_current_positions()
            except RuntimeError as exc:
                # Missing telemetry is a stop, never an automatic motion restart.
                self._stream_stop.set()
                self.after(0, lambda e=str(exc): self._log("已停止位置发送：" + e))
                break
            try:
                step_time = time.perf_counter()
                # Include the previous send duration in trajectory time. Normal
                # scheduling jitter must not be clipped every cycle (slowdown).
                # A long host stall pauses progression instead of jumping ahead.
                dt = max(0.0, step_time-last_step)
                if dt > 2*period_s:
                    dt = period_s
                # Serialize retargeting against the actual transmitted position.
                # Do not schedule Tk callbacks while holding this mutex.
                with self._downlink_command_lock:
                    checkpoint = (self._sine_t, self._downlink_phase_started)
                    complete = self._step_downlink_position(dt)
                    try:
                        self._send_one(dump_hex=False, buf=buf)
                    except Exception:
                        # Keep the original endpoints and retry this phase; a
                        # timeout must neither skip positions nor shrink a cycle.
                        with self._lock:
                            self._sine_t, self._downlink_phase_started = checkpoint
                        raise
                last_step = step_time
                hz_n += 1
                eth_to_n = 0
                if complete and self._downlink_once:
                    self._stream_stop.set()
                    self.after(0, lambda: self._log("半余弦单程过渡完成，已停止发包；循环试验请选正弦＋循环往复并点开始连续"))
                    break
                now = time.perf_counter()
                elapsed = now - hz_t0
                if elapsed >= 0.5:
                    self._tx_hz = hz_n / elapsed
                    hz_n = 0
                    hz_t0 = now
            except Exception as exc:
                self._tx_fail += 1
                fatal = _is_tx_fatal(exc, session_client)
                if isinstance(exc, (socket.timeout, TimeoutError)) and getattr(session_client, "sock", None) is not None:
                    eth_to_n += 1
                    if ETH_TX_TIMEOUT_ABORT > 0 and eth_to_n >= ETH_TX_TIMEOUT_ABORT:
                        fatal = True
                else:
                    eth_to_n = 0
                last_step = time.perf_counter()
                now = time.perf_counter()
                if fatal or (now - last_fail_log_t) >= 1.0:
                    last_fail_log_t = now
                    note = "连续发送失败" if fatal else "连续发送超时，继续"
                    self.after(0, lambda e=str(exc), n=note: self._log(f"{n}: {e}"))
                    self.after(0, self._update_status)
                if fatal or self._stream_stop.is_set():
                    if fatal and not self._stream_stop.is_set():
                        self._link_errors.put((session_client, str(exc)))
                    break
            next_t += period_s
            now = time.perf_counter()
            if next_t < now:
                # Resume on a future deadline; never burst overdue packets.
                next_t += (math.floor((now-next_t)/period_s)+1)*period_s
        self.after(0, lambda: self.btn_stream.configure(text="开始连续"))

    def _poll_stream_ui(self) -> None:
        if self._stream_thread is None or not self._stream_thread.is_alive():
            self._tx_run_pause()
            self._update_status()
            return
        try:
            if self._downlink_use_sine or self._downlink_once:
                self._refresh_mit_ff_snapshot()
            else:
                self._retarget_downlink()
        except (ValueError, RuntimeError) as exc:
            self._stop_stream()
            self._log("已停止位置发送：" + str(exc))
            return
        self._update_status()
        self.after(80, self._poll_stream_ui)

    def _on_stream_toggle(self) -> None:
        if self._stream_thread is not None and self._stream_thread.is_alive():
            self._stop_stream()
            self._log("已停止连续发送；再次开始将从最新反馈位置平滑过渡")
            return
        self._start_downlink_position(once=False)

    def _capture_param_values(self) -> dict:
        with self._lock:
            self_pos = tuple(self._snap_self)
            mit_pos = tuple(self._snap_mit_pos)
            mit_vel = tuple(self._snap_mit_vel)
            mit_iq = tuple(self._snap_mit_iq)

        def pid(kp, ki, kd):
            return {"kp": kp, "ki": ki, "kd": kd, "unit": None, "i_limit": None, "out_limit": None}

        motors = {}
        for i, pos in enumerate(self_pos):
            motors[_capture_motor_id(i)] = {
                "control_type": "position",
                "position_min": None,
                "position_max": None,
                "speed_limit": None,
                "acceleration_limit": None,
                "jerk_limit": None,
                "current_limit": None,
                "gravity_enabled": None,
                "gravity_config_id": None,
                "host_position_target": pos if math.isfinite(pos) else None,
                "pid": None,
                "derivation": {"method": None, "time_source": None, "filter": None, "version": None},
            }
        for i in range(MIT_MOTOR_NUM):
            motors[f"MIT{i}"] = {
                "control_type": "mit",
                "position_min": None,
                "position_max": None,
                "speed_limit": None,
                "acceleration_limit": None,
                "jerk_limit": None,
                "current_limit": None,
                "gravity_enabled": None,
                "gravity_config_id": None,
                "host_position_target": mit_pos[i] if i < len(mit_pos) else None,
                "host_velocity_target": mit_vel[i] if i < len(mit_vel) else None,
                "host_iq_target": mit_iq[i] if i < len(mit_iq) else None,
                "pid": None,
                "derivation": {"method": None, "time_source": None, "filter": None, "version": None},
            }
        return {
            "motors": motors,
            "attitude_source": None,
            "state_rules": {
                "direction_deadband": None,
                "settle_position_error": None,
                "settle_velocity": None,
                "settle_duration_s": None,
            },
            "current_filter": None,
            "collision": {name: None for name in CAPTURE_FINGERS},
            "device": {
                "homing_version": None,
                "firmware_version": None,
                "app_version": None,
                "current_unit": "unknown_raw",
                "current_scale_source": None,
                "host_pid_ui": {
                    "position": pid(
                        _parse_float(self.var_sp_pos_kp.get()),
                        _parse_float(self.var_sp_pos_ki.get()),
                        _parse_float(self.var_sp_pos_kd.get()),
                    ),
                    "current": {
                        "id": pid(
                            _parse_float(self.var_sp_id_kp.get()),
                            _parse_float(self.var_sp_id_ki.get()),
                            _parse_float(self.var_sp_id_kd.get()),
                        ),
                        "iq": pid(
                            _parse_float(self.var_sp_iq_kp.get()),
                            _parse_float(self.var_sp_iq_ki.get()),
                            _parse_float(self.var_sp_iq_kd.get()),
                        ),
                    },
                },
                "note": "PID 来自单点界面，位置目标来自下行缓存；都没有设备确认",
            },
        }

    def _on_cap_browse(self) -> None:
        path = filedialog.askdirectory(initialdir=self.var_cap_dir.get() or str(Path.home()))
        if path:
            self.var_cap_dir.set(path)

    def _on_cap_start(self) -> None:
        if self._cap.active():
            return
        directory = Path(self.var_cap_dir.get().strip() or str(Path.home() / "A3_captures"))
        try:
            directory.mkdir(parents=True, exist_ok=True)
        except OSError as exc:
            messagebox.showerror("采集", str(exc))
            return
        device = None
        if self._client is not None:
            device = str(getattr(self._client, "port", "") or "") or None
        try:
            self._cap.start(directory, self.var_cap_name.get(), self._capture_param_values(), device)
        except Exception as exc:
            messagebox.showerror("采集", str(exc))
            return
        self.btn_cap_start.configure(state=tk.DISABLED)
        self.btn_cap_stop.configure(state=tk.NORMAL)
        self._capture_tick()

    def _on_cap_stop(self) -> None:
        path, err = self._cap.stop("user_stop")
        self.btn_cap_start.configure(state=tk.NORMAL)
        self.btn_cap_stop.configure(state=tk.DISABLED)
        self._capture_tick()
        if err:
            messagebox.showerror("采集", f"写盘失败：{err}\n临时日志已保留")
        elif path is not None:
            self._log(f"采集已保存 {path}")

    def _capture_tick(self) -> None:
        if not hasattr(self, "var_cap_status"):
            return
        st = self._cap.stats()
        if st["running"]:
            dur = time.perf_counter() - st["origin"]
            self.var_cap_status.set(
                f"录制中  {dur:.1f} s  ·  已写 {st['samples']} 帧  ·  丢弃 {st['dropped']}  ·  {st['status']}"
            )
            return
        if st["error"]:
            self.var_cap_status.set(f"写盘失败  ·  丢弃 {st['dropped']}  ·  {st['error']}")
            return
        if st["path"] is not None and st["status"] == "已保存":
            self.var_cap_status.set(f"已保存  {st['samples']} 帧  ·  {st['path']}")
            return
        self.var_cap_status.set("空闲  ·  不改变运动和下发")

    def _on_close(self) -> None:
        try:
            if self._cap.active():
                self._cap.stop("window_close")
        except Exception:
            pass
        self._ota_stop.set()
        self._iap_stop.set()
        self._stop_stream()
        self._stop_rx()
        if self._ota_client is not None:
            try:
                self._ota_client.close()
            except Exception:
                pass
            self._ota_client = None
        if self._client is not None:
            self._client.close()
            self._client = None
        self.destroy()


def _start_ui_hang_monitor(app, log_path: Path) -> threading.Event:
    import faulthandler

    stopped = threading.Event()
    ui_thread = threading.get_ident()
    last_pulse = None

    def pulse():
        nonlocal last_pulse
        last_pulse = time.monotonic() if app._client is not None else None
        app.after(500, pulse)

    def monitor():
        reported = None
        while not stopped.wait(1):
            stamp = last_pulse
            if stamp is None or stamp == reported:
                continue
            elapsed = time.monotonic() - stamp
            if elapsed < 5:
                continue
            reported = stamp
            try:
                log_path.parent.mkdir(parents=True, exist_ok=True)
                # Keep only the most recent stall. No telemetry or command payload is recorded.
                with log_path.open("w", encoding="utf-8") as log:
                    print(datetime.now().isoformat(timespec="seconds"),
                          f"UI heartbeat delayed {elapsed:.1f} s, UI thread 0x{ui_thread:x}",
                          file=log, flush=True)
                    faulthandler.dump_traceback(file=log, all_threads=True)
            except OSError:
                pass

    pulse()
    threading.Thread(target=monitor, name="ui-hang-monitor", daemon=True).start()
    return stopped


def main() -> int:
    from a3_extensions import extended_app
    from a3_branding import branded_app
    app = branded_app(extended_app(A3UsbApp, sys.modules[__name__]))()
    log_path = Path(os.environ.get("LOCALAPPDATA") or Path.home()) / "A3_Collision" / "ui_hang.log"
    monitor_stop = _start_ui_hang_monitor(app, log_path)
    try:
        app.mainloop()
    finally:
        monitor_stop.set()
    return 0


if __name__ == "__main__":
    import multiprocessing
    multiprocessing.freeze_support()
    if len(sys.argv) == 3 and sys.argv[1] == "--hold-self-test":
        from a3_hold_experiment import offline_self_test
        sys.exit(offline_self_test(sys.modules[__name__], sys.argv[2]))
    if len(sys.argv) == 3 and sys.argv[1] == '--feedforward-self-test':
        from a3_feedforward import offline_self_test
        sys.exit(offline_self_test(sys.argv[2]))
    sys.exit(main())
