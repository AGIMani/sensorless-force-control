#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
A3 H7 USB CDC OTA 上位机（双击运行）

协议（与 tsensei_boot_protocol.h / APP tsensei_app_boot.c 一致）：
  请求: [len:u16 LE][cmd][payload...]
  应答: [len:u16 LE][cmd|0x80][status][payload...]

APP：须先发 AA55 FUN=0xF0 进入 OTA 会话，再 GET_INFO / ENTER_BOOT；ABORT 退出会话。
Boot：ERASE / WRITE / VERIFY / COMMIT / ABORT / GET_STATUS / RUN_APP

依赖: pip install pyserial
"""

from __future__ import annotations

import hashlib
import json
import queue
import struct
import sys
import threading
import time
import tkinter as tk
import zlib
from pathlib import Path
from tkinter import filedialog, messagebox, ttk
from typing import Callable, Optional

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None
    list_ports = None

APP_DIR = Path(__file__).resolve().parent
PROJ_DIR = APP_DIR.parent.parent if APP_DIR.name == "src" else APP_DIR.parent
MDK_DIR = PROJ_DIR / "Dexterous_Hand_A3" / "MDK-ARM"
DEFAULT_FW_A = MDK_DIR / "Dexterous_Hand_A3" / "Dexterous_Hand_A3.bin"
DEFAULT_FW_B = MDK_DIR / "Dexterous_Hand_A3_SlotB" / "Dexterous_Hand_A3_SlotB.bin"

BOOT_CMD_ENTER_BOOT = 0x01
BOOT_CMD_GET_INFO = 0x10
BOOT_CMD_ERASE = 0x11
BOOT_CMD_WRITE_DATA = 0x12
BOOT_CMD_VERIFY = 0x13
BOOT_CMD_COMMIT = 0x14
BOOT_CMD_ABORT = 0x15
BOOT_CMD_GET_STATUS = 0x16
BOOT_CMD_RUN_APP = 0x17
APP_CMD_GET_HEALTH = 0x18

BOOT_RSP_OK = 0x00
BOOT_RSP_ERR_GENERIC = 0x01
BOOT_RSP_ERR_PARAM = 0x02
BOOT_RSP_ERR_STATE = 0x03
BOOT_RSP_ERR_FLASH = 0x04
BOOT_RSP_ERR_CRC = 0x05
BOOT_RSP_ERR_SIZE = 0x06
BOOT_RSP_ERR_MAGIC = 0x07

RSP_NAMES = {
    BOOT_RSP_OK: "OK",
    BOOT_RSP_ERR_GENERIC: "GENERIC",
    BOOT_RSP_ERR_PARAM: "PARAM",
    BOOT_RSP_ERR_STATE: "STATE",
    BOOT_RSP_ERR_FLASH: "FLASH",
    BOOT_RSP_ERR_CRC: "CRC",
    BOOT_RSP_ERR_SIZE: "SIZE",
    BOOT_RSP_ERR_MAGIC: "MAGIC",
}

BOOT_OTA_STATE_IDLE = 0
BOOT_SLOT_A = 0
BOOT_SLOT_B = 1
BOOT_SLOT_SIZE = 0x00060000
BOOT_SLOT_A_START = 0x08040000
BOOT_SLOT_B_START = 0x080A0000
# data_len 为 u8（0~255），offset 须 32B 对齐：最大合法包长 224
CHUNK_SIZE = 224
FRAME_MAX = 512
DEFAULT_TIMEOUT = 2.0
ERASE_TIMEOUT = 60.0
VERIFY_TIMEOUT = 30.0
WRITE_RSP_TIMEOUT = 1.0
ENTER_BOOT_TIMEOUT = 3.0
REOPEN_TIMEOUT = 30.0
REOPEN_SETTLE_S = 1.2
REOPEN_POLL_S = 0.25
APP_CONFIRM_TIMEOUT = 15.0
ST_CDC_VID = 0x0483
ST_CDC_PID = 0x5740
WRITE_PROGRESS_INTERVAL = 8
DEV_TELEM = 3
FUN_OTA_SESSION_ENTER = 0xF0
FUN_OTA_SESSION_EXIT = 0xF1
FUN_OTA_SESSION_RSP = 0xF8
OTA_SESSION_MAGIC = bytes([0x55, 0xAA, 0x55, 0xAA])

ProgressCallback = Callable[[int, int], None]
StopCheck = Callable[[], bool]


class OtaAbortedError(Exception):
    pass


class OtaStartupUnconfirmedError(RuntimeError):
    """COMMIT succeeded, but the requested persistent upgrade is not verified."""


def slot_name(slot: int) -> str:
    if slot > BOOT_SLOT_B:
        return "无"
    return "A" if slot == BOOT_SLOT_A else "B"


def format_version(version: int | None) -> str:
    if version is None or version == 0:
        return "未知"
    version &= 0xFFFFFFFF
    aa = (version >> 24) & 0xFF
    bb = (version >> 16) & 0xFF
    cc = (version >> 8) & 0xFF
    dd = version & 0xFF
    return f"v{aa}.{bb}.{cc}.{dd}"


def format_partition_info(info: dict) -> str:
    active = info["active_slot"]
    target = info["target_slot"]
    if active > BOOT_SLOT_B or active == 0xFF:
        running = "当前无 APP"
    else:
        running = f"当前运行 Slot {slot_name(active)}"
    return (
        f"Boot {format_version(info['boot_version'])}，"
        f"固件 {format_version(info.get('app_version', 0))}，"
        f"{running}，OTA 写入 Slot {slot_name(target)}"
        f"（A={info['slot_a_size']} B={info['slot_b_size']} max={info['max_slot_size']}）"
    )


def validate_image_for_slot(image: bytes, target_slot: int) -> None:
    if target_slot not in (BOOT_SLOT_A, BOOT_SLOT_B):
        raise ValueError("设备报告了无效的 OTA 目标槽，未执行擦除或写入")
    if len(image) < 8:
        raise ValueError("固件过短")
    if len(image) > BOOT_SLOT_SIZE:
        raise ValueError(f"固件 {len(image)} 字节超过槽容量 {BOOT_SLOT_SIZE}")
    stack, reset_vector = struct.unpack_from("<II", image)
    if (stack % 8 != 0 or not (0x20000000 < stack <= 0x20020000
                               or 0x24000000 < stack <= 0x24050000)):
        raise ValueError("固件初始栈地址不符合 H723 RAM 布局，未执行擦除或写入")
    if not reset_vector & 1:
        raise ValueError("固件 Reset 向量没有 Thumb 标志，未执行擦除或写入")
    reset = reset_vector & ~1
    base = BOOT_SLOT_A_START if target_slot == BOOT_SLOT_A else BOOT_SLOT_B_START
    if not (base <= reset < base + len(image)):
        raise ValueError(
            f"固件 Reset=0x{reset:08X} 与目标 Slot {slot_name(target_slot)} "
            f"(0x{base:08X}) 不匹配。请用 Keil Target "
            f"{'Dexterous_Hand_A3' if target_slot == BOOT_SLOT_A else 'Dexterous_Hand_A3_SlotB'} "
            "生成的 bin"
        )


def load_image_expectation(fw_path: Path, image: bytes, target_slot: int) -> dict:
    """Read version metadata only when an adjacent manifest binds it to this SHA256.

    Legacy bins can still be transferred, but their exact running version cannot
    be certified. A filename containing a version is deliberately not evidence.
    """
    result = {"version": None, "confirms_pending_image": True, "manifest": None}
    manifest_path = fw_path.parent / "manifest.json"
    if not manifest_path.is_file():
        return result
    try:
        document = json.loads(manifest_path.read_text(encoding="utf-8-sig"))
    except (OSError, ValueError) as exc:
        raise ValueError(f"无法读取固件校验清单 {manifest_path.name}：{exc}") from exc
    if not isinstance(document, dict):
        raise ValueError("固件校验清单必须为 JSON 对象")
    entries = document.get("artifacts", [document])
    if not isinstance(entries, list):
        raise ValueError("固件校验清单 artifacts 格式无效")
    matches = [entry for entry in entries if isinstance(entry, dict)
               and isinstance(entry.get("file"), str)
               and Path(entry["file"]).name == fw_path.name]
    if not matches:
        return result
    if len(matches) != 1:
        raise ValueError("固件校验清单存在同名文件，无法唯一确认版本")
    entry = matches[0]
    sha256 = entry.get("sha256")
    if not isinstance(sha256, str) or sha256.lower() != hashlib.sha256(image).hexdigest():
        raise ValueError("固件 SHA256 与校验清单不符，未执行擦除或写入")
    if "bytes" in entry and (type(entry["bytes"]) is not int or entry["bytes"] != len(image)):
        raise ValueError("固件大小与校验清单不符，未执行擦除或写入")
    if "slot" in entry and entry["slot"] not in (target_slot, slot_name(target_slot)):
        raise ValueError("固件槽位与校验清单不符，未执行擦除或写入")
    if "device" in entry and entry["device"] != "STM32H723VGTx":
        raise ValueError("所选清单条目不是 STM32H723VGTx 固件，未执行擦除或写入")
    if "kind" in entry and entry["kind"] != "h7-app":
        raise ValueError("所选清单条目不是 H7 APP，未执行擦除或写入")
    version = next((source[key] for source in (entry, document)
                    for key in ("expected_app_version", "version", "displayed_version")
                    if key in source), None)
    if version is not None:
        if isinstance(version, str):
            parts = version.split(".")
            if len(parts) != 4 or any(not p.isascii() or not p.isdigit() or not 0 <= int(p) <= 255 for p in parts):
                raise ValueError("清单中的固件版本必须为四段 0～255 数字，例如 1.0.0.3")
            version = sum(int(p) << (24 - 8 * i) for i, p in enumerate(parts))
        if type(version) is not int or not 0 < version <= 0xFFFFFFFF:
            raise ValueError("清单中的固件版本无效")
    result.update(version=version, manifest=str(manifest_path),
                  confirms_pending_image=entry.get("confirms_pending_image",
                      document.get("confirms_pending_image", True)) is not False)
    return result


def confirm_persistent_app(client, target: int, version: int,
                           stopped: StopCheck, log: Callable[[str], None]) -> dict:
    """Require the APP's completed initialization and verified persistent Meta."""
    deadline = time.monotonic() + APP_CONFIRM_TIMEOUT
    waiting_logged = False
    while time.monotonic() < deadline:
        if stopped():
            raise OtaStartupUnconfirmedError("固件已提交，用户停止等待；持久升级结果尚未确认。")
        try:
            health = client.get_app_health(timeout=0.8)
        except TimeoutError:
            # Flash confirmation can temporarily stall APP responses. Bound the
            # retry by the same deadline; silence is never accepted as success.
            if not waiting_logged:
                log("等待 APP 启动确认应答...")
                waiting_logged = True
            time.sleep(0.25)
            continue
        except Exception as exc:
            raise OtaStartupUnconfirmedError(f"目标 APP 的启动确认查询失败：{exc}；持久升级未确认。") from exc
        if health is None:
            raise OtaStartupUnconfirmedError(
                "目标槽 APP 已启动，但此版本不支持持久启动确认查询；持久升级未确认，请勿据此覆盖旧槽。"
            )
        if health["running_slot"] != target or health["app_version"] != version:
            raise OtaStartupUnconfirmedError("启动确认应答的槽位或版本与所刷固件不符，持久升级未确认。")
        if health["confirm_state"] == 3:
            raise OtaStartupUnconfirmedError("目标 APP 报告启动确认写入或回读失败；断电后可能回退，升级未确认。")
        if (health["confirm_state"] == 2 and health["init_complete"] == 1
                and health["persisted_boot_confirm"] == 0):
            return health
        if not waiting_logged:
            log("目标槽及版本已匹配，等待 APP 完成初始化并确认持久生效...")
            waiting_logged = True
        time.sleep(0.25)
    raise OtaStartupUnconfirmedError("目标 APP 未在 15 秒内完成持久启动确认；断电后可能回退，升级未确认。")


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
    """H7 板载 USB CDC（0483:5740），排除 ST-Link VCP / CH340。"""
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


def _com_port_names() -> set[str]:
    if list_ports is None:
        return set()
    return {p.device.upper() for p in list_ports.comports() if p.device}


def _st_cdc_ports() -> list[str]:
    if list_ports is None:
        return []
    found: list[str] = []
    for p in list_ports.comports():
        if p.device and _port_is_h7(p):
            found.append(p.device.upper())
    return found


def _reopen_candidates(preferred: str, before: set[str], seen_absent: bool, elapsed: float) -> list[str]:
    names = _com_port_names()
    h7_ports = _st_cdc_ports()
    candidates: list[str] = []

    def add(name: str) -> None:
        if name and name in names and name not in candidates:
            candidates.append(name)

    if preferred in names and seen_absent:
        add(preferred)

    for name in h7_ports:
        if name not in before:
            add(name)

    if seen_absent:
        for name in h7_ports:
            add(name)

    # 幽灵 COM 一直挂在列表里时：等 2s 后再试原端口
    if not candidates and preferred in names and elapsed >= 2.0:
        add(preferred)

    return candidates


def port_from_combo(text: str) -> str:
    parts = (text or "").split()
    return parts[0].strip() if parts else ""


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc & 0xFFFF


def pack_telem_frame(fun: int, payload: bytes) -> bytes:
    hdr = bytes([0xAA, 0x55]) + struct.pack("<HBB", len(payload), DEV_TELEM, fun & 0xFF)
    body = hdr + payload
    return body + struct.pack("<H", crc16_modbus(body))


def pack_ota_session_enter() -> bytes:
    return pack_telem_frame(FUN_OTA_SESSION_ENTER, OTA_SESSION_MAGIC)


def wait_ota_session_ack(ser, want_fun: int = FUN_OTA_SESSION_ENTER, timeout: float = 1.5) -> None:
    deadline = time.monotonic() + timeout
    buf = bytearray()
    while time.monotonic() < deadline:
        waiting = ser.in_waiting
        chunk = ser.read(waiting if waiting > 0 else 1)
        if chunk:
            buf.extend(chunk)
        while len(buf) >= 8:
            if buf[0] != 0xAA:
                del buf[0]
                continue
            if buf[1] != 0x55:
                del buf[0]
                continue
            plen = struct.unpack_from("<H", buf, 2)[0]
            need = plen + 8
            if plen == 0 or need > 64:
                del buf[0]
                continue
            if len(buf) < need:
                break
            frame = bytes(buf[:need])
            del buf[:need]
            crc_rx = struct.unpack_from("<H", frame, need - 2)[0]
            if crc16_modbus(frame[:-2]) != crc_rx:
                continue
            if frame[4] != DEV_TELEM or frame[5] != FUN_OTA_SESSION_RSP or plen < 2:
                continue
            if frame[6] != want_fun:
                continue
            if frame[7] != BOOT_RSP_OK:
                raise RuntimeError(f"OTA 会话应答失败 status=0x{frame[7]:02X}")
            return
        time.sleep(0.005)
    raise TimeoutError("等待 OTA 会话 ACK(0xF8) 超时")


# --- USB CDC client -----------------------------------------------------------

class UsbOtaClient:
    def __init__(self, port: str, timeout: float = DEFAULT_TIMEOUT):
        if serial is None:
            raise RuntimeError("未安装 pyserial，请执行: pip install pyserial")
        self.port = port
        self.timeout = timeout
        self.ser: Optional[serial.Serial] = None
        self._rx = bytearray()
        self._app_session_armed = False

    def open(self) -> None:
        self.close()
        self.ser = serial.Serial(
            self.port,
            baudrate=115200,
            timeout=0.05,
            write_timeout=2.0,
        )
        try:
            self.ser.dtr = True
            self.ser.rts = False
        except Exception:
            pass
        time.sleep(0.15)
        self._rx.clear()
        try:
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
        except Exception:
            pass

    def attach_serial(self, ser, port: Optional[str] = None) -> None:
        """接管已打开的 CDC，不重新 open（避免再拉 DTR）。"""
        if ser is None:
            raise RuntimeError("无串口")
        if self.ser is not None and self.ser is not ser:
            self.close()
        self.ser = ser
        if port:
            self.port = port
        try:
            self.ser.timeout = 0.05
            self.ser.write_timeout = 2.0
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
        except Exception:
            pass
        self._rx.clear()

    def detach_serial(self):
        """交出串口对象，不 close。"""
        ser = self.ser
        self.ser = None
        self._rx.clear()
        return ser

    def arm_app_ota_session(self, log: Optional[Callable[[str], None]] = None) -> None:
        if self.ser is None:
            raise RuntimeError("串口未打开")
        self._rx.clear()
        try:
            self.ser.reset_input_buffer()
        except Exception:
            pass
        self.ser.write(pack_ota_session_enter())
        self.ser.flush()
        if log:
            log("发送 0xF0 进入 OTA 会话")
        wait_ota_session_ack(self.ser)
        self._rx.clear()
        try:
            self.ser.reset_input_buffer()
        except Exception:
            pass
        self._app_session_armed = True
        if log:
            log("H7 已进入 OTA 会话，之后不再解析 0x20")

    def ensure_app_ota_session(
        self,
        log: Optional[Callable[[str], None]] = None,
        skip_enter_boot: bool = False,
    ) -> None:
        if skip_enter_boot:
            return
        try:
            if self.is_in_bootloader():
                return
        except Exception:
            pass
        try:
            self.get_info(timeout=0.4)
            return
        except Exception:
            pass
        self.arm_app_ota_session(log)

    def close_app_ota_session(self, log: Optional[Callable[[str], None]] = None) -> None:
        if not self._app_session_armed:
            return
        try:
            if self.ser is not None and not self.is_in_bootloader():
                self.abort()
                if log:
                    log("ABORT，退出 OTA 会话")
        except Exception:
            pass
        self._app_session_armed = False

    def close(self) -> None:
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        self._rx.clear()

    def reopen_after_reset(self, log: Optional[Callable[[str], None]] = None) -> None:
        preferred = self.port.upper()
        before = _com_port_names()
        self.close()
        if log:
            log(f"设备复位，等待 USB 重新枚举（原 {preferred}）...")

        deadline = time.monotonic() + REOPEN_TIMEOUT
        start = time.monotonic()
        seen_absent = preferred not in before
        appeared_at: Optional[float] = None
        last_err: Optional[Exception] = None
        last_logged = ""
        logged_bad: set[str] = set()
        failed_at: dict[str, float] = {}

        time.sleep(0.3)
        while time.monotonic() < deadline:
            names = _com_port_names()
            if preferred not in names:
                seen_absent = True

            elapsed = time.monotonic() - start
            candidates = _reopen_candidates(preferred, before, seen_absent, elapsed)
            if not candidates:
                appeared_at = None
                time.sleep(REOPEN_POLL_S)
                continue

            if appeared_at is None:
                appeared_at = time.monotonic()
            key = ",".join(candidates)
            if log and key != last_logged:
                log("检测到端口: " + ", ".join(candidates))
                last_logged = key
            if (time.monotonic() - appeared_at) < REOPEN_SETTLE_S:
                time.sleep(REOPEN_POLL_S)
                continue

            for cand in candidates:
                last_fail = failed_at.get(cand)
                if last_fail is not None and (time.monotonic() - last_fail) < 0.8:
                    continue
                try:
                    self.port = cand
                    self.open()
                    if not self._probe_alive():
                        failed_at[cand] = time.monotonic()
                        last_err = TimeoutError(f"{cand} 无 OTA 应答")
                        if log and cand not in logged_bad:
                            log(f"{cand} 已打开但暂无 OTA 应答，稍后重试（APP 需先 0xF0）")
                            logged_bad.add(cand)
                        self.close()
                        self.port = preferred
                        continue
                    if log:
                        if cand != preferred:
                            log(f"端口已变为 {cand}")
                        log(f"已重新打开 {cand}")
                    return
                except Exception as exc:
                    last_err = exc
                    failed_at[cand] = time.monotonic()
                    self.close()
                    self.port = preferred
            time.sleep(REOPEN_POLL_S)

        raise TimeoutError(f"复位后无法打开 H7 USB（原 {preferred}）: {last_err}")

    def _send_payload(self, payload: bytes) -> None:
        if self.ser is None:
            raise RuntimeError("串口未打开")
        if not payload or len(payload) > FRAME_MAX:
            raise ValueError("payload 长度非法")
        self.ser.write(struct.pack("<H", len(payload)) + payload)
        self.ser.flush()

    def _recv_payload(self, timeout: float) -> bytes:
        if self.ser is None:
            raise RuntimeError("串口未打开")
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            waiting = self.ser.in_waiting
            chunk = self.ser.read(waiting if waiting > 0 else 1)
            if chunk:
                self._rx.extend(chunk)
            while len(self._rx) >= 2:
                plen = struct.unpack_from("<H", self._rx, 0)[0]
                if plen == 0 or plen > FRAME_MAX:
                    del self._rx[0]
                    continue
                need = 2 + plen
                if len(self._rx) < need:
                    break
                payload = bytes(self._rx[2:need])
                del self._rx[:need]
                return payload
            if not chunk:
                time.sleep(0.005)
        raise TimeoutError(f"等待应答超时({timeout:.1f}s)")

    def _send_and_wait(
        self,
        payload: bytes,
        timeout: Optional[float] = None,
        retries: int = 1,
        should_stop: Optional[StopCheck] = None,
    ) -> bytes:
        wait = self.timeout if timeout is None else timeout
        last_err: Optional[Exception] = None
        for attempt in range(max(1, retries)):
            if should_stop and should_stop():
                raise OtaAbortedError("用户中止升级")
            try:
                self._rx.clear()
                try:
                    if self.ser is not None:
                        self.ser.reset_input_buffer()
                except Exception:
                    pass
                self._send_payload(payload)
                return self._recv_payload(wait)
            except (TimeoutError, serial.SerialException) as exc:
                last_err = exc
                if attempt + 1 < retries:
                    time.sleep(0.05)
        raise last_err if last_err else TimeoutError("无应答")

    def _check_rsp(self, rsp: bytes, cmd: int) -> bytes:
        if len(rsp) < 2:
            raise RuntimeError(f"应答过短: {rsp.hex()}")
        expect = cmd | 0x80
        if rsp[0] != expect:
            raise RuntimeError(f"应答命令 0x{rsp[0]:02X}，期望 0x{expect:02X}")
        if rsp[1] != BOOT_RSP_OK:
            name = RSP_NAMES.get(rsp[1], f"0x{rsp[1]:02X}")
            raise RuntimeError(f"命令 0x{cmd:02X} 失败: {name}")
        return rsp

    def get_info(self, *, timeout: Optional[float] = None) -> dict:
        rsp = self._check_rsp(
            self._send_and_wait(bytes([BOOT_CMD_GET_INFO]), timeout=timeout, retries=2),
            BOOT_CMD_GET_INFO,
        )
        boot_ver = struct.unpack_from("<I", rsp, 2)[0] if len(rsp) >= 6 else 0
        slot_a_size, slot_b_size, max_size = struct.unpack_from("<III", rsp, 8)
        app_version = struct.unpack_from("<I", rsp, 21)[0] if len(rsp) >= 25 else 0
        return {
            "boot_version": boot_ver,
            "app_version": app_version,
            "active_slot": rsp[6] if len(rsp) > 6 else 0xFF,
            "target_slot": rsp[7] if len(rsp) > 7 else 0xFF,
            "slot_a_size": slot_a_size,
            "slot_b_size": slot_b_size,
            "max_slot_size": max_size,
            "node_id": rsp[20] if len(rsp) > 20 else 0,
        }

    def get_status(self, *, timeout: Optional[float] = None) -> dict:
        rsp = self._send_and_wait(bytes([BOOT_CMD_GET_STATUS]), timeout=timeout or 0.4)
        if len(rsp) < 2 or rsp[0] != (BOOT_CMD_GET_STATUS | 0x80):
            raise RuntimeError("GET_STATUS 应答无效")
        if rsp[1] != BOOT_RSP_OK:
            return {"in_boot": False, "state": -1}
        return {
            "in_boot": True,
            "state": rsp[2] if len(rsp) > 2 else 0,
            "target_slot": rsp[3] if len(rsp) > 3 else 0xFF,
        }

    def get_app_health(self, *, timeout: Optional[float] = None) -> Optional[dict]:
        rsp = self._send_and_wait(bytes([APP_CMD_GET_HEALTH]), timeout=timeout or 0.8, retries=1)
        if len(rsp) < 2 or rsp[0] != (APP_CMD_GET_HEALTH | 0x80):
            raise RuntimeError("APP 启动确认应答无效")
        if rsp[1] == BOOT_RSP_ERR_STATE:
            return None  # Older APP/Boot does not implement this read-only query.
        self._check_rsp(rsp, APP_CMD_GET_HEALTH)
        if (len(rsp) != 18 or rsp[2] != 1 or rsp[3] not in (0, 1)
                or rsp[4] not in (0, 1, 2, 3) or rsp[5] not in (0, 1)):
            raise RuntimeError("APP 启动确认应答格式无效")
        version, pending, heap = struct.unpack_from("<III", rsp, 6)
        return dict(running_slot=rsp[3], confirm_state=rsp[4], init_complete=rsp[5],
                    app_version=version, persisted_boot_confirm=pending, free_heap_bytes=heap)

    def is_in_bootloader(self) -> bool:
        try:
            st = self.get_status()
            return bool(st.get("in_boot"))
        except Exception:
            return False

    def _probe_alive(self, timeout: float = 1.2) -> bool:
        """Boot 可直接 GET_INFO；APP 须先 0xF0 进 OTA 会话。"""
        self._app_session_armed = False
        try:
            self.get_info(timeout=timeout)
            return True
        except Exception:
            pass
        try:
            self.arm_app_ota_session()
            self.get_info(timeout=timeout)
            return True
        except Exception:
            self._app_session_armed = False
            return False

    def enter_boot(self, log: Optional[Callable[[str], None]] = None) -> None:
        payload = bytes([BOOT_CMD_ENTER_BOOT, 0x55, 0xAA, 0x55, 0xAA])
        try:
            rsp = self._send_and_wait(payload, timeout=max(self.timeout, ENTER_BOOT_TIMEOUT))
            if rsp[0] == (BOOT_CMD_ENTER_BOOT | 0x80) and rsp[1] == BOOT_RSP_ERR_GENERIC:
                if log:
                    log("设备已在 Boot，跳过 ENTER_BOOT")
                return
            self._check_rsp(rsp, BOOT_CMD_ENTER_BOOT)
        except (TimeoutError, serial.SerialException):
            if log:
                log("未收到 ENTER_BOOT 应答，按复位处理")
        self.reopen_after_reset(log)
        self._app_session_armed = False

    def erase(self, image_size: int, should_stop: Optional[StopCheck] = None) -> int:
        rsp = self._check_rsp(
            self._send_and_wait(
                bytes([BOOT_CMD_ERASE]) + struct.pack("<I", image_size),
                timeout=ERASE_TIMEOUT,
                should_stop=should_stop,
            ),
            BOOT_CMD_ERASE,
        )
        return rsp[2] if len(rsp) > 2 else 0xFF

    def write_image(
        self,
        image: bytes,
        on_progress: Optional[ProgressCallback] = None,
        should_stop: Optional[StopCheck] = None,
    ) -> None:
        offset = 0
        total = len(image)
        packet_idx = 0
        while offset < total:
            if should_stop and should_stop():
                raise OtaAbortedError("用户中止升级")
            chunk = image[offset : offset + CHUNK_SIZE]
            if not 1 <= len(chunk) <= 255:
                raise ValueError(f"WRITE 包长非法: {len(chunk)}")
            payload = bytes([BOOT_CMD_WRITE_DATA]) + struct.pack("<I", offset)
            payload += bytes([len(chunk)]) + chunk
            self._check_rsp(
                self._send_and_wait(
                    payload,
                    timeout=WRITE_RSP_TIMEOUT,
                    should_stop=should_stop,
                ),
                BOOT_CMD_WRITE_DATA,
            )
            offset += len(chunk)
            packet_idx += 1
            if on_progress and (packet_idx % WRITE_PROGRESS_INTERVAL == 0 or offset >= total):
                on_progress(offset, total)

    def verify(self, crc32: int, should_stop: Optional[StopCheck] = None) -> None:
        self._check_rsp(
            self._send_and_wait(
                bytes([BOOT_CMD_VERIFY]) + struct.pack("<I", crc32),
                timeout=VERIFY_TIMEOUT,
                should_stop=should_stop,
            ),
            BOOT_CMD_VERIFY,
        )

    def commit(self, should_stop: Optional[StopCheck] = None, log: Optional[Callable[[str], None]] = None) -> dict:
        self._check_rsp(
            self._send_and_wait(bytes([BOOT_CMD_COMMIT]), should_stop=should_stop),
            BOOT_CMD_COMMIT,
        )
        try:
            self.reopen_after_reset(log)
        except Exception as exc:
            if log:
                log(f"COMMIT 后自动重连失败: {exc}")
            time.sleep(1.5)
            try:
                self.reopen_after_reset(log)
            except Exception as retry_exc:
                self._app_session_armed = False
                raise OtaStartupUnconfirmedError(
                    "固件已写入并提交，但 USB 未恢复，新 APP 启动未确认；不能判为升级成功。"
                ) from retry_exc
        try:
            deadline = time.monotonic() + 15.0
            boot = True
            info = None
            while time.monotonic() < deadline:
                boot = bool(self.get_status()["in_boot"])
                if not boot:
                    self.ensure_app_ota_session(log)
                info = self.get_info()
                boot = bool(self.get_status()["in_boot"])
                if not boot:
                    if log:
                        log("APP 已应答，" + format_partition_info(info))
                    return info
                if log:
                    log("COMMIT 后仍在 BootLoader，等待跳转 APP...")
                time.sleep(1.0)
                try:
                    self.reopen_after_reset(None)
                except Exception:
                    pass
            raise OtaStartupUnconfirmedError("固件已提交，但设备仍在 BootLoader，新 APP 未确认启动。")
        except OtaStartupUnconfirmedError:
            raise
        except Exception as exc:
            raise OtaStartupUnconfirmedError(
                f"固件已提交，但无法确认新 APP 的状态：{exc}"
            ) from exc

    def abort(self) -> None:
        self._check_rsp(
            self._send_and_wait(bytes([BOOT_CMD_ABORT]), retries=2),
            BOOT_CMD_ABORT,
        )


def run_upgrade(
    client: UsbOtaClient,
    path_a: Path,
    path_b: Path,
    *,
    skip_enter_boot: bool,
    on_progress: Optional[ProgressCallback],
    log: Callable[[str], None],
    stopped: Callable[[], bool],
) -> dict:
    if skip_enter_boot:
        if not client.is_in_bootloader():
            raise RuntimeError("当前在 APP。请取消勾选「已在 BootLoader」，或先点「进入 Boot」。")
        info = client.get_info()
    else:
        if stopped():
            raise OtaAbortedError("用户中止升级")
        if client.is_in_bootloader():
            log("已在 BootLoader")
        else:
            log("请求 APP 进入 Boot...")
            client.enter_boot(log)
        if not client.is_in_bootloader():
            log("GET_STATUS 未确认 Boot，继续用 GET_INFO")
        info = client.get_info()
    if stopped():
        raise OtaAbortedError("用户中止升级")
    log(format_partition_info(info))

    target = info["target_slot"]
    fw_path = path_b if target == BOOT_SLOT_B else path_a
    if not fw_path.is_file():
        raise FileNotFoundError(f"缺少 Slot {slot_name(target)} 固件：{fw_path}")
    image = fw_path.read_bytes()
    validate_image_for_slot(image, target)
    expectation = load_image_expectation(fw_path, image, target)
    if expectation["version"] is None:
        log("没有与此 bin 的 SHA256 绑定的版本信息；可写入并检查启动，但无法确认正式升级成功。")
    else:
        log(f"固件 SHA256 已核对，预期 APP {format_version(expectation['version'])}")
    crc32 = zlib.crc32(image) & 0xFFFFFFFF
    log(f"固件={fw_path.name} 大小={len(image)} CRC32=0x{crc32:08X}")
    log(f"擦除 Slot {slot_name(target)}（约 384KB，请等待）...")
    client.erase(len(image), should_stop=stopped)
    log("写入固件...")
    client.write_image(image, on_progress=on_progress, should_stop=stopped)
    if stopped():
        raise OtaAbortedError("用户中止升级")
    log("校验 CRC...")
    client.verify(crc32, should_stop=stopped)
    log("提交并跳转新 APP...")
    info = client.commit(should_stop=stopped, log=log)
    if info.get("active_slot") != target:
        raise OtaStartupUnconfirmedError(
            f"固件已提交至 Slot {slot_name(target)}，但设备当前运行 Slot "
            f"{slot_name(info.get('active_slot', 0xFF))}，新固件未生效，可能发生回滚。"
        )
    if not info.get("app_version"):
        raise OtaStartupUnconfirmedError("目标槽已应答，但 APP 版本未知，升级结果尚未确认。")
    if expectation["version"] is None:
        raise OtaStartupUnconfirmedError(
            "目标槽 APP 已启动，但缺少与此 bin 的 SHA256 绑定的预期版本清单；正式升级未确认。"
        )
    if info["app_version"] != expectation["version"]:
        raise OtaStartupUnconfirmedError(
            f"目标槽 APP 已应答，但版本为 {format_version(info['app_version'])}，"
            f"本次固件预期 {format_version(expectation['version'])}；正式升级未确认。"
        )
    if not expectation["confirms_pending_image"]:
        raise OtaStartupUnconfirmedError(
            "诊断 APP 的目标槽和版本已确认启动；该镜像故意不确认永久生效，断电后会回退，不能标为正式升级完成。"
        )
    confirm_persistent_app(client, target, expectation["version"], stopped, log)
    log("升级完成：目标槽、固件版本及持久启动确认均通过，" + format_partition_info(info))
    return info


# --- GUI ----------------------------------------------------------------------

class H7UsbOtaApp(tk.Tk):
    def __init__(self) -> None:
        super().__init__()
        self.title("A3 H7 USB OTA")
        self.minsize(720, 560)
        self.geometry("860x640")

        self._client: Optional[UsbOtaClient] = None
        self._worker: Optional[threading.Thread] = None
        self._stop_event = threading.Event()
        self._ui_queue: queue.Queue[tuple[str, object]] = queue.Queue()
        self._connecting = False
        self._upgrade_running = False
        self._in_boot: Optional[bool] = None
        self._last_info = ""

        self._build_ui()
        self._refresh_ports()
        self.after(80, self._poll_ui)
        self.protocol("WM_DELETE_WINDOW", self._on_close)

        if serial is None:
            messagebox.showerror("缺少依赖", "未安装 pyserial\n请执行：pip install pyserial")

    def _build_ui(self) -> None:
        pad = {"padx": 10, "pady": 6}

        conn = ttk.LabelFrame(self, text="USB CDC", padding=10)
        conn.pack(fill=tk.X, **pad)
        row = ttk.Frame(conn)
        row.pack(fill=tk.X)
        ttk.Label(row, text="端口").pack(side=tk.LEFT)
        self.var_port = tk.StringVar()
        self.cmb_port = ttk.Combobox(row, textvariable=self.var_port, width=48)
        self.cmb_port.pack(side=tk.LEFT, padx=6, fill=tk.X, expand=True)
        ttk.Button(row, text="刷新", command=self._refresh_ports).pack(side=tk.LEFT, padx=4)
        self.btn_connect = ttk.Button(row, text="连接", command=self._on_connect)
        self.btn_connect.pack(side=tk.LEFT, padx=4)
        self.btn_disconnect = ttk.Button(
            row, text="断开", command=self._on_disconnect, state=tk.DISABLED
        )
        self.btn_disconnect.pack(side=tk.LEFT)
        self.var_conn = tk.StringVar(value="未连接")
        ttk.Label(conn, textvariable=self.var_conn, foreground="#555").pack(anchor=tk.W, pady=(6, 0))
        self.var_mode_hint = tk.StringVar(value="")
        self.lbl_mode_hint = ttk.Label(conn, textvariable=self.var_mode_hint)
        self.lbl_mode_hint.pack(anchor=tk.W, pady=(2, 0))

        opt = ttk.LabelFrame(self, text="选项", padding=10)
        opt.pack(fill=tk.X, **pad)
        self.var_skip_enter = tk.BooleanVar(value=False)
        ttk.Checkbutton(
            opt,
            text="已在 BootLoader（升级时跳过进 Boot）",
            variable=self.var_skip_enter,
        ).pack(side=tk.LEFT)
        ttk.Label(opt, text="打开 COM 须拉 DTR；复位后等端口消失再重连，COM 号变化时自动跟", foreground="#666").pack(
            side=tk.LEFT, padx=16
        )

        fw = ttk.LabelFrame(self, text="固件（闲槽为 B 用 SlotB bin，闲槽为 A 用 SlotA bin）", padding=10)
        fw.pack(fill=tk.X, **pad)
        self.var_firmware_a = tk.StringVar(value=str(DEFAULT_FW_A))
        self.var_firmware_b = tk.StringVar(value=str(DEFAULT_FW_B))
        for label, var, key in (
            ("Slot A:", self.var_firmware_a, "a"),
            ("Slot B:", self.var_firmware_b, "b"),
        ):
            r = ttk.Frame(fw)
            r.pack(fill=tk.X, pady=2)
            ttk.Label(r, text=label, width=8).pack(side=tk.LEFT)
            ttk.Entry(r, textvariable=var).pack(side=tk.LEFT, fill=tk.X, expand=True)
            ttk.Button(r, text="浏览...", command=lambda k=key: self._browse_fw(k)).pack(
                side=tk.LEFT, padx=4
            )

        ops = ttk.LabelFrame(self, text="操作", padding=10)
        ops.pack(fill=tk.X, **pad)
        op = ttk.Frame(ops)
        op.pack(fill=tk.X)
        self.btn_query = ttk.Button(op, text="查询分区", command=lambda: self._start("query"))
        self.btn_query.pack(side=tk.LEFT)
        self.btn_boot = ttk.Button(op, text="进入 Boot", command=lambda: self._start("enter_boot"))
        self.btn_boot.pack(side=tk.LEFT, padx=8)
        self.btn_upgrade = ttk.Button(op, text="开始升级", command=self._on_upgrade)
        self.btn_upgrade.pack(side=tk.LEFT, padx=8)
        self.btn_abort = ttk.Button(op, text="中止", command=self._on_abort, state=tk.DISABLED)
        self.btn_abort.pack(side=tk.LEFT, padx=8)
        ttk.Button(op, text="清空日志", command=self._clear_log).pack(side=tk.RIGHT)

        info = ttk.LabelFrame(self, text="设备信息", padding=10)
        info.pack(fill=tk.X, **pad)
        self.var_info = tk.StringVar(value="尚未查询")
        ttk.Label(info, textvariable=self.var_info, wraplength=800).pack(anchor=tk.W)

        prog = ttk.LabelFrame(self, text="进度", padding=10)
        prog.pack(fill=tk.X, **pad)
        self.var_status = tk.StringVar(value="就绪")
        ttk.Label(prog, textvariable=self.var_status).pack(anchor=tk.W)
        self.progress = ttk.Progressbar(prog, maximum=100)
        self.progress.pack(fill=tk.X, pady=(6, 0))

        log_f = ttk.LabelFrame(self, text="日志", padding=10)
        log_f.pack(fill=tk.BOTH, expand=True, **pad)
        self.log = tk.Text(log_f, height=12, wrap=tk.WORD, state=tk.DISABLED)
        sb = ttk.Scrollbar(log_f, command=self.log.yview)
        self.log.configure(yscrollcommand=sb.set)
        self.log.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        sb.pack(side=tk.RIGHT, fill=tk.Y)

    def _refresh_ports(self) -> None:
        ports = list_com_ports()
        self.cmb_port["values"] = ports
        if not ports:
            if self._client is None:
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

        if self._client is not None:
            keep = match_port(self._client.port) or match_port(port_from_combo(self.var_port.get()))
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

    def _apply_device_mode(self, in_boot: Optional[bool], info_text: Optional[str] = None) -> None:
        if info_text is not None:
            self._last_info = info_text
        self._in_boot = in_boot
        if self._client is None or in_boot is None:
            self.var_mode_hint.set("")
            return
        if in_boot:
            self.var_mode_hint.set("已进入 BootLoader，可直接点「开始升级」")
            self.lbl_mode_hint.configure(foreground="#0a7a32")
            self.var_skip_enter.set(True)
            prefix = "【已在 BootLoader】 "
        else:
            self.var_mode_hint.set("当前运行 APP，升级前请先「进入 Boot」")
            self.lbl_mode_hint.configure(foreground="#555555")
            self.var_skip_enter.set(False)
            prefix = "【APP】 "
        if self._last_info:
            self.var_info.set(prefix + self._last_info)

    def _log(self, text: str) -> None:
        self.log.configure(state=tk.NORMAL)
        self.log.insert(tk.END, text + "\n")
        self.log.see(tk.END)
        self.log.configure(state=tk.DISABLED)

    def _clear_log(self) -> None:
        self.log.configure(state=tk.NORMAL)
        self.log.delete("1.0", tk.END)
        self.log.configure(state=tk.DISABLED)

    def _set_busy(self, busy: bool) -> None:
        st = tk.DISABLED if busy else tk.NORMAL
        for b in (self.btn_query, self.btn_boot, self.btn_upgrade, self.btn_connect):
            b.configure(state=st)
        if not busy:
            connected = self._client is not None
            self.btn_connect.configure(state=tk.DISABLED if connected else tk.NORMAL)
            self.btn_disconnect.configure(state=tk.NORMAL if connected else tk.DISABLED)
        self.btn_abort.configure(state=tk.NORMAL if self._upgrade_running else tk.DISABLED)

    def _browse_fw(self, slot: str) -> None:
        p = filedialog.askopenfilename(filetypes=[("Firmware", "*.bin"), ("All", "*.*")])
        if not p:
            return
        if slot == "b":
            self.var_firmware_b.set(p)
        else:
            self.var_firmware_a.set(p)

    def _on_connect(self) -> None:
        if self._client or self._connecting:
            return
        port = port_from_combo(self.var_port.get())
        if not port:
            messagebox.showwarning("提示", "请选择 COM 口")
            return
        self._connecting = True
        self._set_busy(True)
        self._log(f"打开 {port} ...")

        def worker() -> None:
            client = UsbOtaClient(port)
            try:
                client.open()
                info = None
                boot: Optional[bool] = None
                try:
                    info = client.get_info(timeout=0.4)
                    boot = client.is_in_bootloader()
                except Exception:
                    client.arm_app_ota_session()
                    info = client.get_info()
                    boot = False
                self._ui_queue.put(("connected", (client, info, boot)))
            except Exception as exc:
                try:
                    client.close()
                except Exception:
                    pass
                self._ui_queue.put(("error", str(exc)))
            finally:
                self._ui_queue.put(("connecting_done", None))

        threading.Thread(target=worker, daemon=True).start()

    def _on_disconnect(self) -> None:
        if self._client:
            self._client.close()
            self._client = None
        self.var_conn.set("未连接")
        self._apply_device_mode(None)
        self.var_info.set("尚未查询")
        self._set_busy(False)
        self._log("已断开")

    def _on_upgrade(self) -> None:
        path_a = Path(self.var_firmware_a.get().strip())
        path_b = Path(self.var_firmware_b.get().strip())
        if not path_a.is_file():
            messagebox.showwarning("提示", f"请指定 Slot A 固件\n{path_a}")
            return
        if not path_b.is_file():
            messagebox.showwarning("提示", f"请指定 Slot B 固件\n{path_b}")
            return
        self._start("upgrade", (path_a, path_b))

    def _on_abort(self) -> None:
        if not self._upgrade_running:
            return
        self._stop_event.set()
        self._log("请求中止...")

    def _start(self, mode: str, firmware=None) -> None:
        if self._connecting:
            messagebox.showinfo("提示", "正在连接，请稍候")
            return
        if self._worker and self._worker.is_alive():
            messagebox.showinfo("提示", "任务进行中")
            return
        if not self._client:
            messagebox.showwarning("提示", "请先连接 USB")
            return
        self._stop_event.clear()
        self._upgrade_running = mode == "upgrade"
        self._set_busy(True)
        self.progress["value"] = 0
        self._worker = threading.Thread(
            target=self._worker_main,
            args=(mode, firmware),
            daemon=True,
        )
        self._worker.start()

    def _worker_main(self, mode: str, firmware) -> None:
        client = self._client
        try:
            if client is None:
                raise RuntimeError("串口未连接")

            def log(msg: str) -> None:
                self._ui_queue.put(("log", msg))

            client.ensure_app_ota_session(
                log,
                skip_enter_boot=(mode == "upgrade" and self.var_skip_enter.get()),
            )

            if mode == "query":
                info = client.get_info()
                boot = client.is_in_bootloader()
                log(("BootLoader，" if boot else "APP，") + format_partition_info(info))
                self._ui_queue.put(("info", (format_partition_info(info), boot)))
            elif mode == "enter_boot":
                if client.is_in_bootloader():
                    log("已在 BootLoader")
                else:
                    client.enter_boot(log)
                info = client.get_info()
                boot = client.is_in_bootloader()
                log(("BootLoader，" if boot else "APP，") + format_partition_info(info))
                self._ui_queue.put(("info", (format_partition_info(info), boot)))
            elif mode == "upgrade":
                path_a, path_b = firmware

                def on_progress(done: int, total: int) -> None:
                    pct = int(done * 100 / total) if total else 0
                    self._ui_queue.put(("progress", (pct, f"写入 {done}/{total} B")))

                info = run_upgrade(
                    client,
                    path_a,
                    path_b,
                    skip_enter_boot=self.var_skip_enter.get(),
                    on_progress=on_progress,
                    log=log,
                    stopped=self._stop_event.is_set,
                )
                boot = client.is_in_bootloader()
                self._ui_queue.put(("info", (format_partition_info(info), boot)))
                self._ui_queue.put(("progress", (100, "完成")))
        except OtaAbortedError as exc:
            self._ui_queue.put(("log", str(exc)))
        except Exception as exc:
            self._ui_queue.put(("error", str(exc)))
        finally:
            self._ui_queue.put(("done", None))

    def _poll_ui(self) -> None:
        try:
            while True:
                kind, payload = self._ui_queue.get_nowait()
                if kind == "log":
                    self._log(str(payload))
                    if self._client is not None:
                        port = self._client.port
                        self.var_conn.set(f"已连接 {port}")
                        current = port_from_combo(self.var_port.get())
                        if current.upper() != port.upper():
                            self._refresh_ports()
                elif kind == "error":
                    self._log("错误: " + str(payload))
                    messagebox.showerror("失败", str(payload))
                elif kind == "info":
                    text, boot = payload if isinstance(payload, tuple) else (payload, None)
                    self._apply_device_mode(boot, str(text))
                elif kind == "progress":
                    pct, text = payload
                    self.progress["value"] = pct
                    self.var_status.set(str(text))
                elif kind == "connected":
                    client, info, boot = payload
                    self._client = client
                    self.var_conn.set(f"已连接 {self._client.port}")
                    self._log(f"已连接 {self._client.port}")
                    if info is not None:
                        text = format_partition_info(info)
                        self._log(("BootLoader，" if boot else "APP，") + text)
                        self._apply_device_mode(boot, text)
                    else:
                        self._apply_device_mode(None)
                elif kind == "connecting_done":
                    self._connecting = False
                    self._set_busy(False)
                elif kind == "done":
                    self._upgrade_running = False
                    self._set_busy(False)
                    if self.var_status.get() == "就绪" or "写入" in self.var_status.get():
                        if self.progress["value"] < 100:
                            self.var_status.set("就绪")
        except queue.Empty:
            pass
        self.after(80, self._poll_ui)

    def _on_close(self) -> None:
        self._stop_event.set()
        if self._client:
            self._client.close()
            self._client = None
        self.destroy()


def main() -> None:
    app = H7UsbOtaApp()
    app.mainloop()


if __name__ == "__main__":
    main()
    sys.exit(0)
