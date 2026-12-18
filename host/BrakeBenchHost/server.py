#!/usr/bin/env python3
"""
BrakeBenchHost - 小型飞机刹车模拟台架上位机后端服务（支持 USB 串口 + BLE 5.0 蓝牙双通道）
依赖：Python 3.10+ 标准库 + pyserial + bleak
启动：py server.py  (默认监听 http://127.0.0.1:8765)
"""

from __future__ import annotations

import asyncio
import csv
import datetime
import json
import queue
import re
import signal
import sys
import threading
import time
import urllib.parse
import webbrowser
from http import HTTPStatus
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

import serial
from serial.tools import list_ports

try:
    from bleak import BleakClient, BleakScanner
    BLE_AVAILABLE = True
except Exception:
    BLE_AVAILABLE = False

HOST = "0.0.0.0"
PORT = 8765
BASE_DIR = Path(__file__).resolve().parent
STATIC_DIR = BASE_DIR / "static"
LOGS_DIR = BASE_DIR / "logs"
LOGS_DIR.mkdir(parents=True, exist_ok=True)

BLE_SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
BLE_CHAR_RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
BLE_CHAR_TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"


def now_iso() -> str:
    return datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]


def sanitize_filename(text: str) -> str:
    cleaned = re.sub(r"[^A-Za-z0-9_\-\u4e00-\u9fff]+", "_", text.strip())
    return cleaned.strip("_") or "TRIAL"


class BenchController:
    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._transport: str = "none"  # "none" | "serial" | "ble"

        # USB 串口状态
        self._ser: serial.Serial | None = None
        self._stop_evt = threading.Event()
        self._rx_thread: threading.Thread | None = None
        self._hb_thread: threading.Thread | None = None

        # BLE 独立 asyncio 线程
        self._ble_loop = asyncio.new_event_loop()
        self._ble_thread = threading.Thread(target=self._run_ble_loop, daemon=True)
        self._ble_thread.start()
        self._ble_client: Any = None
        self._ble_rx_buf = bytearray()

        self._subscribers: list[queue.Queue[str]] = []
        self._sub_lock = threading.Lock()

        # 录制状态
        self._rec_file = None
        self._rec_writer: csv.writer | None = None
        self._rec_rows = 0
        self._rec_path: str = ""
        self._rec_trial_id: str = ""
        self._rec_started_at: str = ""

        # 最新汇总状态
        self.state: dict[str, Any] = {
            "connected": False,
            "transport": "none",
            "ble_supported": BLE_AVAILABLE,
            "port": "",
            "baud": 115200,
            "auto_heartbeat": True,
            "stream_period_ms": 100,
            "fw_version": "unknown",
            "mode": "UNKNOWN",
            "bench_state": "OFFLINE",
            "faults": "NONE",
            "hw_armed": 0,
            "nsleep": 0,
            "nfault": 0,
            "estop": 0,
            "bld_alm": 0,
            "sess_age_ms": 0,
            "sess_timeout_ms": 5000,
            "max_loop_us": 0,
            "mcu_time_ms": 0,
            "bld_en": 0,
            "bld_pwm": 0,
            "bld_dir": "FWD",
            "bld_brk": 0,
            "brake_pct": 0,
            "brake_us": 1000,
            "act_motion": "STOP",
            "act_run_rem_ms": 0,
            "act_cool_rem_ms": 0,
            "enc_ready": 0,
            "rpm": 0.0,
            "enc_cnt": 0,
            "force_mode": "STATIC_CAL",
            "f_push_raw": 0,
            "f_push_n": 0.0,
            "f_push_ok": 0,
            "f_contact_raw": 0,
            "f_contact_n": 0.0,
            "f_contact_ok": 0,
            "f_contact_est_n": 0.0,
            "est_ok": 0,
            "temp_c": 0.0,
            "temp_base_c": 0.0,
            "temp_rise_c": 0.0,
            "temp_max_c": 0.0,
            "temp_ok": 0,
            "temp_err": 0,
            "cal": {
                "push_tare": 0,
                "push_scale": 1.0,
                "push_cal": 0,
                "contact_tare": 0,
                "contact_scale": 1.0,
                "contact_cal": 0,
                "model_valid": 0,
                "model_a": 1.0,
                "model_b": 0.0,
            },
            "recording": False,
            "rec_rows": 0,
            "rec_path": "",
            "rec_trial_id": "",
            "last_rx_pc_time": "",
        }
        self._terminal_log: list[dict[str, str]] = []

    def _run_ble_loop(self) -> None:
        asyncio.set_event_loop(self._ble_loop)
        self._ble_loop.run_forever()

    # ---------------- SSE 广播 ----------------
    def subscribe(self) -> queue.Queue[str]:
        q: queue.Queue[str] = queue.Queue(maxsize=200)
        with self._sub_lock:
            self._subscribers.append(q)
        return q

    def unsubscribe(self, q: queue.Queue[str]) -> None:
        with self._sub_lock:
            if q in self._subscribers:
                self._subscribers.remove(q)

    def _emit(self, event: str, payload: Any) -> None:
        msg = f"event: {event}\ndata: {json.dumps(payload, ensure_ascii=False)}\n\n"
        with self._sub_lock:
            dead: list[queue.Queue[str]] = []
            for q in self._subscribers:
                try:
                    q.put_nowait(msg)
                except queue.Full:
                    try:
                        q.get_nowait()
                        q.put_nowait(msg)
                    except Exception:
                        dead.append(q)
            for q in dead:
                self._subscribers.remove(q)

    def _log_line(self, direction: str, text: str) -> None:
        entry = {"ts": now_iso(), "dir": direction, "text": text}
        with self._lock:
            self._terminal_log.append(entry)
            if len(self._terminal_log) > 250:
                self._terminal_log = self._terminal_log[-250:]
        self._emit("log", entry)

    def get_snapshot(self) -> dict[str, Any]:
        with self._lock:
            return {
                "state": json.loads(json.dumps(self.state)),
                "logs": list(self._terminal_log[-100:]),
            }

    # ---------------- 串口与 BLE 扫描 ----------------
    @staticmethod
    def list_serial_ports() -> list[dict[str, str]]:
        ports = []
        for p in list_ports.comports():
            ports.append({
                "device": p.device,
                "description": p.description or "",
                "hwid": p.hwid or "",
            })
        ports.sort(key=lambda x: x["device"])
        return ports

    def scan_ble_devices(self, timeout: float = 3.5) -> tuple[bool, list[dict[str, Any]], str]:
        if not BLE_AVAILABLE:
            return False, [], "本机未安装 bleak 蓝牙库"

        async def _discover() -> list[dict[str, Any]]:
            found = await BleakScanner.discover(timeout=timeout, return_adv=True)
            items = []
            for addr, (dev, adv) in found.items():
                name = (dev.name or adv.local_name or "").strip()
                uuids = [u.lower() for u in (adv.service_uuids or [])]
                is_bench = (
                    "brakebench" in name.lower()
                    or BLE_SERVICE_UUID in uuids
                    or "esp32" in name.lower()
                )
                if not name and not is_bench:
                    continue
                items.append({
                    "address": addr,
                    "name": name or "未命名蓝牙设备",
                    "rssi": adv.rssi if adv.rssi is not None else -99,
                    "is_bench": is_bench,
                })
            # 台架设备排最前，其余按信号强度排序
            items.sort(key=lambda x: (not x["is_bench"], -x["rssi"]))
            return items

        try:
            fut = asyncio.run_coroutine_threadsafe(_discover(), self._ble_loop)
            devices = fut.result(timeout=timeout + 5.0)
            return True, devices, "OK"
        except Exception as exc:
            return False, [], f"蓝牙扫描失败（请确认电脑蓝牙已开启）: {exc}"

    # ---------------- USB 串口连接 ----------------
    def connect(self, port: str, baud: int = 115200, stream_period_ms: int = 100) -> tuple[bool, str]:
        self.disconnect()
        try:
            ser = serial.Serial()
            ser.port = port
            ser.baudrate = baud
            ser.timeout = 0.2
            ser.write_timeout = 0.5
            ser.dtr = False
            ser.rts = False
            ser.open()
            ser.dtr = False
            ser.rts = False
        except Exception as exc:
            return False, f"打开串口 {port} 失败: {exc}"

        with self._lock:
            self._ser = ser
            self._transport = "serial"
            self._stop_evt.clear()
            self.state["connected"] = True
            self.state["transport"] = "serial"
            self.state["port"] = port
            self.state["baud"] = baud
            self.state["stream_period_ms"] = stream_period_ms
            self.state["bench_state"] = "CONNECTING"

        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._hb_thread = threading.Thread(target=self._hb_loop, daemon=True)
        self._rx_thread.start()
        self._hb_thread.start()

        self._log_line("SYS", f"已通过 USB 串口连接 {port} @ {baud} bps")
        self._post_connect_sync(stream_period_ms)
        return True, "OK"

    # ---------------- BLE 蓝牙连接 ----------------
    def connect_ble(self, address: str, name: str = "", stream_period_ms: int = 100) -> tuple[bool, str]:
        if not BLE_AVAILABLE:
            return False, "本机未安装 bleak 蓝牙库"
        self.disconnect()

        def _on_ble_disconnected(_client: Any) -> None:
            with self._lock:
                if self._transport != "ble":
                    return
            self._log_line("ERR", "蓝牙无线连接已断开（下位机将自动撤能）")
            threading.Thread(target=self.disconnect, daemon=True).start()

        def _on_ble_notify(_sender: Any, data: bytearray) -> None:
            self._ble_rx_buf.extend(data)
            while True:
                nl = self._ble_rx_buf.find(b"\n")
                if nl < 0:
                    if len(self._ble_rx_buf) > 1024:
                        self._ble_rx_buf.clear()
                    break
                raw_line = bytes(self._ble_rx_buf[:nl])
                del self._ble_rx_buf[: nl + 1]
                line = raw_line.decode("utf-8", errors="replace").strip()
                if line:
                    self._parse_line(line)

        async def _do_connect() -> Any:
            client = BleakClient(address, disconnected_callback=_on_ble_disconnected, timeout=10.0)
            await client.connect()
            await client.start_notify(BLE_CHAR_TX_UUID, _on_ble_notify)
            return client

        try:
            self._ble_rx_buf.clear()
            fut = asyncio.run_coroutine_threadsafe(_do_connect(), self._ble_loop)
            client = fut.result(timeout=14.0)
        except Exception as exc:
            return False, f"蓝牙连接 {name or address} 失败: {exc}"

        with self._lock:
            self._ble_client = client
            self._transport = "ble"
            self._stop_evt.clear()
            self.state["connected"] = True
            self.state["transport"] = "ble"
            self.state["port"] = f"BLE:{name or address}"
            self.state["stream_period_ms"] = stream_period_ms
            self.state["bench_state"] = "CONNECTING"

        self._hb_thread = threading.Thread(target=self._hb_loop, daemon=True)
        self._hb_thread.start()

        self._log_line("SYS", f"已通过蓝牙 5.0 无线连接 {name or address}")
        self._post_connect_sync(stream_period_ms)
        return True, "OK"

    def _post_connect_sync(self, stream_period_ms: int) -> None:
        time.sleep(0.18)
        self.send_cmd("STATUS", log_tx=False)
        time.sleep(0.10)
        self.send_cmd("CAL_SHOW", log_tx=False)
        time.sleep(0.10)
        self.send_cmd(f"STREAM 1 {stream_period_ms}", log_tx=False)
        self._emit("state", self.get_snapshot()["state"])

    def disconnect(self) -> None:
        self.stop_recording()
        with self._lock:
            transport = self._transport
            ser = self._ser
            ble_client = self._ble_client
            was_connected = self.state["connected"]

            self._stop_evt.set()
            self._transport = "none"
            self._ser = None
            self._ble_client = None
            self.state["connected"] = False
            self.state["transport"] = "none"
            self.state["bench_state"] = "OFFLINE"

        if transport == "serial" and ser is not None:
            if ser.is_open:
                try:
                    ser.write(b"DISARM\nSTREAM 0\n")
                    ser.flush()
                    time.sleep(0.05)
                except Exception:
                    pass
                try:
                    ser.close()
                except Exception:
                    pass

        if transport == "ble" and ble_client is not None:
            async def _do_ble_close() -> None:
                try:
                    if ble_client.is_connected:
                        await ble_client.write_gatt_char(BLE_CHAR_RX_UUID, b"DISARM\nSTREAM 0\n", response=False)
                        await asyncio.sleep(0.08)
                        await ble_client.stop_notify(BLE_CHAR_TX_UUID)
                        await ble_client.disconnect()
                except Exception:
                    pass

            try:
                fut = asyncio.run_coroutine_threadsafe(_do_ble_close(), self._ble_loop)
                fut.result(timeout=3.0)
            except Exception:
                pass

        if self._rx_thread and self._rx_thread.is_alive():
            self._rx_thread.join(timeout=0.6)
        if self._hb_thread and self._hb_thread.is_alive():
            self._hb_thread.join(timeout=0.6)

        if was_connected:
            self._log_line("SYS", "连接已安全断开（已下发 DISARM 撤能）")
            self._emit("state", self.get_snapshot()["state"])

    def reset_mcu(self) -> tuple[bool, str]:
        with self._lock:
            if self._transport != "serial" or self._ser is None or not self._ser.is_open:
                return False, "硬件 RTS 复位仅在 USB 串口连接时可用"
            try:
                self._ser.rts = True
                time.sleep(0.05)
                self._ser.rts = False
            except Exception as exc:
                return False, str(exc)
        self._log_line("SYS", "已触发硬件 RTS 复位，等待重新同步...")
        threading.Thread(target=self._resync_after_reset, daemon=True).start()
        return True, "OK"

    def _resync_after_reset(self) -> None:
        time.sleep(1.4)
        with self._lock:
            if not self.state["connected"]:
                return
            period = self.state["stream_period_ms"]
        self.send_cmd("STATUS", log_tx=False)
        time.sleep(0.08)
        self.send_cmd("CAL_SHOW", log_tx=False)
        time.sleep(0.08)
        self.send_cmd(f"STREAM 1 {period}", log_tx=False)

    def set_auto_heartbeat(self, enabled: bool) -> None:
        with self._lock:
            self.state["auto_heartbeat"] = enabled
        self._log_line("SYS", f"自动心跳保活 -> {'开启' if enabled else '关闭（可用于测试超时撤能）'}")
        self._emit("state", self.get_snapshot()["state"])

    def send_cmd(self, cmd: str, log_tx: bool = True) -> tuple[bool, str]:
        cmd_clean = cmd.strip()
        if not cmd_clean:
            return False, "空指令"
        payload = (cmd_clean + "\n").encode("ascii", errors="ignore")

        with self._lock:
            transport = self._transport
            ser = self._ser
            ble_client = self._ble_client

        if transport == "serial":
            if ser is None or not ser.is_open:
                return False, "串口未连接"
            try:
                with self._lock:
                    ser.write(payload)
                    ser.flush()
            except Exception as exc:
                return False, f"串口写入失败: {exc}"
        elif transport == "ble":
            if ble_client is None or not ble_client.is_connected:
                return False, "蓝牙未连接"
            async def _ble_write() -> None:
                await ble_client.write_gatt_char(BLE_CHAR_RX_UUID, payload, response=False)
            try:
                fut = asyncio.run_coroutine_threadsafe(_ble_write(), self._ble_loop)
                fut.result(timeout=2.0)
            except Exception as exc:
                return False, f"蓝牙写入失败: {exc}"
        else:
            return False, "未连接设备"

        if log_tx:
            self._log_line("TX", cmd_clean)
        return True, "OK"

    # ---------------- 后台线程：心跳与串口读取 ----------------
    def _hb_loop(self) -> None:
        tick = 0
        while not self._stop_evt.wait(0.8):
            with self._lock:
                if not self.state["connected"]:
                    continue
                auto_hb = self.state["auto_heartbeat"]
                need_detail = (
                    self.state["act_motion"] != "STOP"
                    or self.state["act_cool_rem_ms"] > 0
                    or self.state["bench_state"] in ("CONNECTING", "FAULT_LATCHED")
                )
            tick += 1
            if auto_hb:
                if need_detail or (tick % 3 == 0):
                    self.send_cmd("STATUS", log_tx=False)
                else:
                    self.send_cmd("PING", log_tx=False)

    def _rx_loop(self) -> None:
        while not self._stop_evt.is_set():
            with self._lock:
                ser = self._ser
            if ser is None or not ser.is_open:
                break
            try:
                raw = ser.readline()
            except Exception as exc:
                self._log_line("ERR", f"串口读取异常: {exc}")
                threading.Thread(target=self.disconnect, daemon=True).start()
                break
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()
            if not line:
                continue
            self._parse_line(line)

    # ---------------- 协议解析 ----------------
    def _parse_line(self, line: str) -> None:
        pc_ts = now_iso()

        if line.startswith("CSV,"):
            parts = line.split(",")
            if len(parts) >= 23:
                try:
                    point = {
                        "pc_time": pc_ts,
                        "mcu_time_ms": int(parts[1]),
                        "bench_state": parts[2],
                        "faults": parts[3],
                        "hw_armed": int(parts[4]),
                        "bld_en": int(parts[5]),
                        "bld_pwm": int(parts[6]),
                        "brake_pct": int(parts[7]),
                        "act_motion": parts[8],
                        "rpm": float(parts[9]),
                        "enc_cnt": int(parts[10]),
                        "force_mode": parts[11],
                        "f_push_n": float(parts[12]),
                        "f_push_ok": int(parts[13]),
                        "f_contact_n": float(parts[14]),
                        "f_contact_ok": int(parts[15]),
                        "f_contact_est_n": float(parts[16]),
                        "est_ok": int(parts[17]),
                        "temp_c": float(parts[18]),
                        "temp_rise_c": float(parts[19]),
                        "temp_max_c": float(parts[20]),
                        "temp_ok": int(parts[21]),
                        "max_loop_us": int(parts[22]),
                    }
                except ValueError:
                    return

                with self._lock:
                    self.state.update(point)
                    self.state["brake_us"] = 1000 + point["brake_pct"] * 10
                    self.state["last_rx_pc_time"] = pc_ts
                    self._write_csv_row_locked(point)
                    rec_rows = self._rec_rows
                    self.state["rec_rows"] = rec_rows
                point["rec_rows"] = rec_rows
                self._emit("telemetry", point)
            return

        if line.startswith("CSV_HDR,") or line.startswith("OK PONG"):
            return

        if line.startswith("BOOT BrakeBenchFirmware "):
            m = re.search(r"BrakeBenchFirmware\s+(\S+)\s+mode=(\S+)", line)
            if m:
                with self._lock:
                    self.state["fw_version"] = m.group(1)
                    self.state["mode"] = m.group(2)
            self._log_line("RX", line)
            self._emit("state", self.get_snapshot()["state"])
            return

        if line.startswith("STATUS "):
            with self._lock:
                self._parse_kv_status_locked(line)
                self.state["last_rx_pc_time"] = pc_ts
            self._emit("state", self.get_snapshot()["state"])
            return

        if line.startswith("OUTPUT "):
            with self._lock:
                self._parse_kv_output_locked(line)
            self._emit("state", self.get_snapshot()["state"])
            return

        if line.startswith("ENC "):
            m = re.search(r"ready=(\d+)\s+rpm=([-\d.]+)\s+cnt=([-\d]+)", line)
            if m:
                with self._lock:
                    self.state["enc_ready"] = int(m.group(1))
                    self.state["rpm"] = float(m.group(2))
                    self.state["enc_cnt"] = int(m.group(3))
            return

        if line.startswith("FORCE "):
            m_mode = re.search(r"mode=(\S+)", line)
            m_push = re.search(r"PUSH\[raw=([-\d]+)\s+valid=(\d+)\s+cal=(\d+)\s+N=([-\d.]+)", line)
            m_con = re.search(r"CONTACT\[raw=([-\d]+)\s+valid=(\d+)\s+cal=(\d+)\s+N=([-\d.]+)", line)
            m_est = re.search(r"EST\[valid=(\d+)\s+N=([-\d.]+)", line)
            with self._lock:
                if m_mode:
                    self.state["force_mode"] = m_mode.group(1)
                if m_push:
                    self.state["f_push_raw"] = int(m_push.group(1))
                    self.state["f_push_ok"] = 1 if (m_push.group(2) == "1" and m_push.group(3) == "1") else 0
                    self.state["f_push_n"] = float(m_push.group(4))
                if m_con:
                    self.state["f_contact_raw"] = int(m_con.group(1))
                    self.state["f_contact_ok"] = 1 if (m_con.group(2) == "1" and m_con.group(3) == "1") else 0
                    self.state["f_contact_n"] = float(m_con.group(4))
                if m_est:
                    self.state["est_ok"] = int(m_est.group(1))
                    self.state["f_contact_est_n"] = float(m_est.group(2))
            self._emit("state", self.get_snapshot()["state"])
            return

        if line.startswith("TEMP "):
            m = re.search(
                r"valid=(\d+)\s+C=([-\d.]+)\s+base=([-\d.]+)\s+rise=([-\d.]+)\s+max=([-\d.]+).*err=(\d+)",
                line,
            )
            if m:
                with self._lock:
                    self.state["temp_ok"] = int(m.group(1))
                    self.state["temp_c"] = float(m.group(2))
                    self.state["temp_base_c"] = float(m.group(3))
                    self.state["temp_rise_c"] = float(m.group(4))
                    self.state["temp_max_c"] = float(m.group(5))
                    self.state["temp_err"] = int(m.group(6))
            self._emit("state", self.get_snapshot()["state"])
            return

        if line.startswith("CAL "):
            m = re.search(
                r"PUSH\[tare=([-\d]+)\s+scale=([-\d.]+)\s+cal=(\d+)\]\s+"
                r"CONTACT\[tare=([-\d]+)\s+scale=([-\d.]+)\s+cal=(\d+)\]\s+"
                r"MODEL\[valid=(\d+)\s+a=([-\d.]+)\s+b=([-\d.]+)\]",
                line,
            )
            if m:
                with self._lock:
                    self.state["cal"] = {
                        "push_tare": int(m.group(1)),
                        "push_scale": float(m.group(2)),
                        "push_cal": int(m.group(3)),
                        "contact_tare": int(m.group(4)),
                        "contact_scale": float(m.group(5)),
                        "contact_cal": int(m.group(6)),
                        "model_valid": int(m.group(7)),
                        "model_a": float(m.group(8)),
                        "model_b": float(m.group(9)),
                    }
            self._log_line("RX", line)
            self._emit("state", self.get_snapshot()["state"])
            return

        self._log_line("RX", line)

    def _parse_kv_status_locked(self, line: str) -> None:
        m_fw = re.search(r"fw=(\S+)", line)
        m_mode = re.search(r"mode=(\S+)", line)
        m_state = re.search(r"state=(\S+)", line)
        m_faults = re.search(r"faults=(\S+)", line)
        m_armed = re.search(r"hw_armed=(\d+)", line)
        m_nsleep = re.search(r"nsleep=(\d+)", line)
        m_nfault = re.search(r"nfault=(\d+)", line)
        m_estop = re.search(r"estop=(\d+)", line)
        m_alm = re.search(r"bld_alm=(\d+)", line)
        m_sess = re.search(r"sess_age=(\d+)/(\d+)ms", line)
        m_loop = re.search(r"max_loop=(\d+)us", line)
        if m_fw:
            self.state["fw_version"] = m_fw.group(1)
        if m_mode:
            self.state["mode"] = m_mode.group(1)
        if m_state:
            self.state["bench_state"] = m_state.group(1)
        if m_faults:
            self.state["faults"] = m_faults.group(1)
        if m_armed:
            self.state["hw_armed"] = int(m_armed.group(1))
        if m_nsleep:
            self.state["nsleep"] = int(m_nsleep.group(1))
        if m_nfault:
            self.state["nfault"] = int(m_nfault.group(1))
        if m_estop:
            self.state["estop"] = int(m_estop.group(1))
        if m_alm:
            self.state["bld_alm"] = int(m_alm.group(1))
        if m_sess:
            self.state["sess_age_ms"] = int(m_sess.group(1))
            self.state["sess_timeout_ms"] = int(m_sess.group(2))
        if m_loop:
            self.state["max_loop_us"] = int(m_loop.group(1))

    def _parse_kv_output_locked(self, line: str) -> None:
        m_en = re.search(r"bld_en=(\d+)", line)
        m_pwm = re.search(r"bld_pwm=(\d+)%", line)
        m_dir = re.search(r"bld_dir=(\S+)", line)
        m_brk = re.search(r"bld_brk=(\d+)", line)
        m_brake = re.search(r"brake=(\d+)%\((\d+)us\)", line)
        m_act = re.search(r"act=(\S+)", line)
        m_run = re.search(r"run_rem=(\d+)ms", line)
        m_cool = re.search(r"cool_rem=(\d+)ms", line)
        if m_en:
            self.state["bld_en"] = int(m_en.group(1))
        if m_pwm:
            self.state["bld_pwm"] = int(m_pwm.group(1))
        if m_dir:
            self.state["bld_dir"] = m_dir.group(1)
        if m_brk:
            self.state["bld_brk"] = int(m_brk.group(1))
        if m_brake:
            self.state["brake_pct"] = int(m_brake.group(1))
            self.state["brake_us"] = int(m_brake.group(2))
        if m_act:
            self.state["act_motion"] = m_act.group(1)
        if m_run:
            self.state["act_run_rem_ms"] = int(m_run.group(1))
        if m_cool:
            self.state["act_cool_rem_ms"] = int(m_cool.group(1))

    # ---------------- 试验 CSV 录制 ----------------
    def start_recording(self, trial_id: str, wiring_ver: str, notes: str) -> tuple[bool, str]:
        with self._lock:
            if not self.state["connected"]:
                return False, "请先连接设备再开始录制"
            if self._rec_file is not None:
                return False, "当前正在录制中"

            ts_tag = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
            safe_id = sanitize_filename(trial_id or "TRIAL")
            filepath = LOGS_DIR / f"{safe_id}_{ts_tag}.csv"
            f = open(filepath, "w", newline="", encoding="utf-8-sig")
            cal = self.state["cal"]
            f.write(f"# trial_id={safe_id}\n")
            f.write(f"# started_at={now_iso()}\n")
            f.write(f"# link={self.state['transport']} port={self.state['port']}\n")
            f.write(f"# fw_version={self.state['fw_version']} mode={self.state['mode']}\n")
            f.write(f"# wiring_ver={wiring_ver or 'V2_100mm_4L_20261201'}\n")
            f.write(f"# force_channel=SINGLE_PUSH_J61\n")
            f.write(
                f"# cal_push=tare:{cal['push_tare']},scale:{cal['push_scale']},ok:{cal['push_cal']}\n"
            )
            f.write(f"# notes={notes.replace(chr(10), ' ').strip()}\n")

            writer = csv.writer(f)
            writer.writerow([
                "pc_time", "mcu_time_ms", "state", "faults", "hw_armed",
                "bld_en", "bld_pwm_pct", "bld_dir", "bld_brk",
                "brake_pct", "brake_us", "act_motion",
                "rpm", "enc_cnt",
                "f_push_n", "f_push_ok",
                "temp_c", "temp_rise_c", "temp_max_c", "temp_ok",
                "max_loop_us",
            ])
            f.flush()

            self._rec_file = f
            self._rec_writer = writer
            self._rec_rows = 0
            self._rec_path = str(filepath)
            self._rec_trial_id = safe_id
            self._rec_started_at = now_iso()
            self.state["recording"] = True
            self.state["rec_rows"] = 0
            self.state["rec_path"] = self._rec_path
            self.state["rec_trial_id"] = safe_id

        self._log_line("SYS", f"开始录制试验日志 -> {self._rec_path}")
        self._emit("state", self.get_snapshot()["state"])
        return True, self._rec_path

    def _write_csv_row_locked(self, p: dict[str, Any]) -> None:
        if self._rec_writer is None or self._rec_file is None:
            return
        self._rec_writer.writerow([
            p["pc_time"], p["mcu_time_ms"], p["bench_state"], p["faults"], p["hw_armed"],
            p["bld_en"], p["bld_pwm"], self.state["bld_dir"], self.state["bld_brk"],
            p["brake_pct"], self.state["brake_us"], p["act_motion"],
            f"{p['rpm']:.2f}", p["enc_cnt"],
            f"{p['f_push_n']:.2f}", p["f_push_ok"],
            f"{p['temp_c']:.2f}", f"{p['temp_rise_c']:.2f}", f"{p['temp_max_c']:.2f}", p["temp_ok"],
            p["max_loop_us"],
        ])
        self._rec_rows += 1
        if self._rec_rows % 10 == 0:
            self._rec_file.flush()

    def stop_recording(self) -> tuple[bool, str]:
        with self._lock:
            if self._rec_file is None:
                return False, "当前未在录制"
            path = self._rec_path
            rows = self._rec_rows
            try:
                self._rec_file.flush()
                self._rec_file.close()
            except Exception:
                pass
            self._rec_file = None
            self._rec_writer = None
            self.state["recording"] = False
            self.state["rec_rows"] = rows

        self._log_line("SYS", f"试验日志已保存（共 {rows} 行）-> {path}")
        self._emit("state", self.get_snapshot()["state"])
        return True, path


controller = BenchController()


class BenchHTTPHandler(SimpleHTTPRequestHandler):
    def __init__(self, *args: Any, **kwargs: Any) -> None:
        super().__init__(*args, directory=str(STATIC_DIR), **kwargs)

    def log_message(self, format: str, *args: Any) -> None:
        pass

    def _send_json(self, data: Any, status: int = 200) -> None:
        raw = json.dumps(data, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(raw)

    def _read_json_body(self) -> dict[str, Any]:
        length = int(self.headers.get("Content-Length", "0"))
        if length <= 0:
            return {}
        raw = self.rfile.read(length)
        try:
            return json.loads(raw.decode("utf-8"))
        except Exception:
            return {}

    def do_GET(self) -> None:
        parsed = urllib.parse.urlparse(self.path)
        if parsed.path == "/api/ports":
            self._send_json({"ports": controller.list_serial_ports()})
            return
        if parsed.path == "/api/ble/scan":
            ok, devices, msg = controller.scan_ble_devices(timeout=3.5)
            self._send_json({"ok": ok, "devices": devices, "msg": msg}, 200 if ok else 400)
            return
        if parsed.path == "/api/snapshot":
            self._send_json(controller.get_snapshot())
            return
        if parsed.path == "/api/logs":
            files = sorted(LOGS_DIR.glob("*.csv"), key=lambda p: p.stat().st_mtime, reverse=True)
            items = [
                {
                    "name": f.name,
                    "size_kb": round(f.stat().st_size / 1024, 1),
                    "path": str(f),
                }
                for f in files[:20]
            ]
            self._send_json({"files": items})
            return
        if parsed.path == "/api/events":
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/event-stream; charset=utf-8")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "keep-alive")
            self.end_headers()

            q = controller.subscribe()
            try:
                snap = controller.get_snapshot()
                init_msg = f"event: snapshot\ndata: {json.dumps(snap, ensure_ascii=False)}\n\n"
                self.wfile.write(init_msg.encode("utf-8"))
                self.wfile.flush()
                while True:
                    try:
                        msg = q.get(timeout=15.0)
                        self.wfile.write(msg.encode("utf-8"))
                        self.wfile.flush()
                    except queue.Empty:
                        self.wfile.write(b": keepalive\n\n")
                        self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                pass
            finally:
                controller.unsubscribe(q)
            return

        if parsed.path == "/":
            self.path = "/index.html"
        super().do_GET()

    def do_POST(self) -> None:
        parsed = urllib.parse.urlparse(self.path)
        body = self._read_json_body()

        if parsed.path == "/api/connect":
            port = str(body.get("port", "")).strip()
            baud = int(body.get("baud", 115200))
            period = int(body.get("stream_period_ms", 100))
            if not port:
                self._send_json({"ok": False, "msg": "请选择串口"}, 400)
                return
            ok, msg = controller.connect(port, baud, period)
            self._send_json({"ok": ok, "msg": msg}, 200 if ok else 400)
            return

        if parsed.path == "/api/connect_ble":
            address = str(body.get("address", "")).strip()
            name = str(body.get("name", "")).strip()
            period = int(body.get("stream_period_ms", 100))
            if not address:
                self._send_json({"ok": False, "msg": "请先扫描并选择蓝牙设备"}, 400)
                return
            ok, msg = controller.connect_ble(address, name, period)
            self._send_json({"ok": ok, "msg": msg}, 200 if ok else 400)
            return

        if parsed.path == "/api/disconnect":
            controller.disconnect()
            self._send_json({"ok": True})
            return

        if parsed.path == "/api/reset":
            ok, msg = controller.reset_mcu()
            self._send_json({"ok": ok, "msg": msg}, 200 if ok else 400)
            return

        if parsed.path == "/api/heartbeat":
            controller.set_auto_heartbeat(bool(body.get("enabled", True)))
            self._send_json({"ok": True})
            return

        if parsed.path == "/api/cmd":
            cmd = str(body.get("cmd", "")).strip()
            ok, msg = controller.send_cmd(cmd, log_tx=True)
            if ok and not cmd.upper().startswith(("STATUS", "PING", "HELP", "STREAM")):
                threading.Timer(0.08, lambda: controller.send_cmd("STATUS", log_tx=False)).start()
            self._send_json({"ok": ok, "msg": msg}, 200 if ok else 400)
            return

        if parsed.path == "/api/record/start":
            ok, msg = controller.start_recording(
                str(body.get("trial_id", "TRIAL_001")),
                str(body.get("wiring_ver", "V2_100mm_4L_20261201")),
                str(body.get("notes", "")),
            )
            self._send_json({"ok": ok, "msg": msg}, 200 if ok else 400)
            return

        if parsed.path == "/api/record/stop":
            ok, msg = controller.stop_recording()
            self._send_json({"ok": ok, "msg": msg}, 200 if ok else 400)
            return

        if parsed.path == "/api/cal/save_report":
            points = body.get("points", [])
            a = body.get("a", 0.0)
            b = body.get("b", 0.0)
            r2 = body.get("r2", 0.0)
            max_err = body.get("max_err", 0.0)
            step_ms = body.get("step_ms", 150)
            ts_tag = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
            filepath = LOGS_DIR / f"STATIC_CAL_5STEP_{ts_tag}.csv"
            try:
                with open(filepath, "w", newline="", encoding="utf-8-sig") as f:
                    f.write(f"# saved_at={now_iso()}\n")
                    f.write(f"# link={controller.state.get('transport')} fw_version={controller.state.get('fw_version')} mode={controller.state.get('mode')}\n")
                    f.write(f"# step_ms={step_ms}\n")
                    f.write(f"# formula=F_CONTACT_EST = {a:.6f} * F_PUSH + {b:.6f}\n")
                    f.write(f"# R2={r2:.6f} max_residual_N={max_err:.4f}\n")
                    w = csv.writer(f)
                    w.writerow(["step", "f_push_n", "f_contact_n", "fitted_n", "residual_n", "sample_time"])
                    for pt in points:
                        w.writerow([
                            pt.get("step"),
                            f"{float(pt.get('push', 0)):.3f}",
                            f"{float(pt.get('contact', 0)):.3f}",
                            f"{float(pt.get('fitted', 0)):.3f}",
                            f"{float(pt.get('residual', 0)):.3f}",
                            pt.get("time", ""),
                        ])
                controller._log_line("SYS", f"5档静态标定报告已保存 -> {filepath}")
                self._send_json({"ok": True, "msg": str(filepath)})
            except Exception as exc:
                self._send_json({"ok": False, "msg": str(exc)}, 500)
            return

        self._send_json({"ok": False, "msg": "Unknown API"}, 404)


def get_lan_ips() -> list[str]:
    import socket
    ips: list[str] = []
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        if ip and not ip.startswith("127."):
            ips.append(ip)
    except Exception:
        pass
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if ip and not ip.startswith("127.") and ip not in ips:
                ips.append(ip)
    except Exception:
        pass
    return ips


def main() -> None:
    no_browser = "--no-browser" in sys.argv
    server = ThreadingHTTPServer((HOST, PORT), BenchHTTPHandler)
    local_url = f"http://127.0.0.1:{PORT}"
    lan_ips = get_lan_ips()
    print(f"[BrakeBenchHost] 本机访问: {local_url} (蓝牙支持: {'可用' if BLE_AVAILABLE else '未安装bleak'})")
    for ip in lan_ips:
        print(f"[BrakeBenchHost] 手机/局域网访问: http://{ip}:{PORT}")
    print(f"[BrakeBenchHost] 试验日志目录: {LOGS_DIR}")
    print("[BrakeBenchHost] 按 Ctrl+C 安全退出（退出时自动撤能）")

    def handle_sig(*_args: Any) -> None:
        print("\n[BrakeBenchHost] 正在安全断开连接并退出...")
        controller.disconnect()
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, handle_sig)
    signal.signal(signal.SIGTERM, handle_sig)

    if not no_browser:
        threading.Timer(0.6, lambda: webbrowser.open(local_url)).start()

    try:
        server.serve_forever()
    finally:
        controller.disconnect()
        server.server_close()


if __name__ == "__main__":
    main()
