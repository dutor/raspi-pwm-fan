#!/usr/bin/env python3
"""
x86 NAS Multi-Zone (CPU + SATA HDD + NVMe) Hardware PWM Fan Controller.

Dynamically discovers Super I/O fan controllers (e.g., IT8613E / NCT6775) and
thermal sensors (coretemp/k10temp, drivetemp, nvme) by hwmon driver name on
every control cycle so kernel updates and delayed out-of-tree driver reloads
(such as fnOS ite-it87_driver) never break fan control.

Features independent per-zone thermal curves (taking the maximum cooling demand),
dual-rule CPU thermal evaluation (all-core average bulk heat + high-threshold
single-core hotspot safety guard), non-waking ATA CHECK POWER MODE (0xE5 via
/dev/sg*) HDD standby detection and frozen-cache cooldown decay, EMA smoothing,
asymmetric ramp-up/glide-down slew-rate control, cold-start and stall recovery
boost, hardware SmartGuardian auto-mode fallback on exit, and zero-dependency
systemd sd_notify integration.
"""

from __future__ import annotations

import argparse
import configparser
import ctypes
import fcntl
import glob
import json
import logging
import os
import signal
import socket
import sys
import time
from dataclasses import dataclass, field

DEFAULT_CONFIG_PATH = "/etc/nas-pwm-fan.conf"
RUNTIME_STATUS_PATH = "/run/nas-pwm-fan.json"
CPU_DRIVER_NAMES = ("coretemp", "k10temp", "zenpower")

# Linux SCSI Generic SG_IO definitions (<scsi/sg.h>) for non-waking ATA 0xE5 power check
_SG_IO = 0x2285
_SG_DXFER_NONE = -1
_HDD_POWER_PROBE_INTERVAL_SEC = 15.0


class _SgIoHdr(ctypes.Structure):
    _fields_ = [
        ("interface_id", ctypes.c_int),
        ("dxfer_direction", ctypes.c_int),
        ("cmd_len", ctypes.c_ubyte),
        ("mx_sb_len", ctypes.c_ubyte),
        ("iovec_count", ctypes.c_ushort),
        ("dxfer_len", ctypes.c_uint),
        ("dxferp", ctypes.c_void_p),
        ("cmdp", ctypes.c_void_p),
        ("sbp", ctypes.c_void_p),
        ("timeout", ctypes.c_uint),
        ("flags", ctypes.c_uint),
        ("pack_id", ctypes.c_int),
        ("usr_ptr", ctypes.c_void_p),
        ("status", ctypes.c_ubyte),
        ("masked_status", ctypes.c_ubyte),
        ("msg_status", ctypes.c_ubyte),
        ("sb_len_wr", ctypes.c_ubyte),
        ("host_status", ctypes.c_ushort),
        ("driver_status", ctypes.c_ushort),
        ("resid", ctypes.c_int),
        ("duration", ctypes.c_uint),
        ("info", ctypes.c_uint),
    ]


@dataclass
class ZoneConfig:
    enabled: bool = True
    temp_min: float = 40.0
    temp_max: float = 70.0


@dataclass
class CpuZoneConfig(ZoneConfig):
    mode: str = "avg_with_hotspot"  # avg_with_hotspot | max
    hotspot_min: float = 78.0
    hotspot_max: float = 95.0


@dataclass
class HddZoneConfig(ZoneConfig):
    standby_cooldown_min: float = 15.0


@dataclass
class HddSensor:
    label: str
    temp_path: str
    sg_path: str | None = None


@dataclass
class NasFanConfig:
    interval: float = 3.0
    ema_alpha: float = 0.35
    curve: str = "scurve"  # scurve | linear | quadratic

    chip_name: str = "it8613"
    pwm_channel: int = 3
    fan_channel: int = 3
    min_pwm: int = 42
    max_pwm: int = 255
    kickstart_pwm: int = 55
    min_running_rpm: int = 260
    max_step_up: int = 40
    max_step_down: int = 8
    pwm_deadband: int = 2
    fallback_pwm: int = 80
    restore_mode: int = 2

    cpu: CpuZoneConfig = field(
        default_factory=lambda: CpuZoneConfig(
            enabled=True,
            temp_min=48.0,
            temp_max=80.0,
            mode="avg_with_hotspot",
            hotspot_min=78.0,
            hotspot_max=95.0,
        )
    )
    hdd: HddZoneConfig = field(
        default_factory=lambda: HddZoneConfig(
            enabled=True,
            temp_min=40.0,
            temp_max=52.0,
            standby_cooldown_min=15.0,
        )
    )
    nvme: ZoneConfig = field(default_factory=lambda: ZoneConfig(True, 46.0, 68.0))

    @classmethod
    def load(cls, path: str) -> "NasFanConfig":
        cfg = cls()
        if not os.path.exists(path):
            return cfg
        parser = configparser.ConfigParser(inline_comment_prefixes=("#", ";"))
        parser.read(path, encoding="utf-8")

        if "general" in parser:
            g = parser["general"]
            cfg.interval = g.getfloat("interval", cfg.interval)
            cfg.ema_alpha = g.getfloat("ema_alpha", cfg.ema_alpha)
            cfg.curve = g.get("curve", cfg.curve).strip().lower()

        if "fan" in parser:
            f = parser["fan"]
            cfg.chip_name = f.get("chip_name", cfg.chip_name).strip()
            cfg.pwm_channel = f.getint("pwm_channel", cfg.pwm_channel)
            cfg.fan_channel = f.getint("fan_channel", cfg.fan_channel)
            cfg.min_pwm = f.getint("min_pwm", cfg.min_pwm)
            cfg.max_pwm = f.getint("max_pwm", cfg.max_pwm)
            cfg.kickstart_pwm = f.getint("kickstart_pwm", cfg.kickstart_pwm)
            cfg.min_running_rpm = f.getint("min_running_rpm", cfg.min_running_rpm)
            cfg.max_step_up = f.getint("max_step_up", cfg.max_step_up)
            cfg.max_step_down = f.getint("max_step_down", cfg.max_step_down)
            cfg.pwm_deadband = f.getint("pwm_deadband", cfg.pwm_deadband)
            cfg.fallback_pwm = f.getint("fallback_pwm", cfg.fallback_pwm)
            cfg.restore_mode = f.getint("restore_mode", cfg.restore_mode)

        if "cpu" in parser:
            s = parser["cpu"]
            cfg.cpu.enabled = s.getboolean("enabled", cfg.cpu.enabled)
            cfg.cpu.mode = s.get("mode", cfg.cpu.mode).strip().lower()
            cfg.cpu.temp_min = s.getfloat("temp_min", cfg.cpu.temp_min)
            cfg.cpu.temp_max = s.getfloat("temp_max", cfg.cpu.temp_max)
            cfg.cpu.hotspot_min = s.getfloat("hotspot_min", cfg.cpu.hotspot_min)
            cfg.cpu.hotspot_max = s.getfloat("hotspot_max", cfg.cpu.hotspot_max)

        if "hdd" in parser:
            s = parser["hdd"]
            cfg.hdd.enabled = s.getboolean("enabled", cfg.hdd.enabled)
            cfg.hdd.temp_min = s.getfloat("temp_min", cfg.hdd.temp_min)
            cfg.hdd.temp_max = s.getfloat("temp_max", cfg.hdd.temp_max)
            cfg.hdd.standby_cooldown_min = max(
                0.0, s.getfloat("standby_cooldown_min", cfg.hdd.standby_cooldown_min)
            )

        if "nvme" in parser:
            s = parser["nvme"]
            cfg.nvme.enabled = s.getboolean("enabled", cfg.nvme.enabled)
            cfg.nvme.temp_min = s.getfloat("temp_min", cfg.nvme.temp_min)
            cfg.nvme.temp_max = s.getfloat("temp_max", cfg.nvme.temp_max)

        cfg.validate()
        return cfg

    def validate(self) -> None:
        if self.curve not in ("linear", "scurve", "quadratic"):
            raise ValueError(f"Unsupported curve '{self.curve}' (choose linear, scurve, or quadratic)")
        if self.cpu.mode not in ("avg_with_hotspot", "max"):
            raise ValueError(
                f"Unsupported [cpu] mode '{self.cpu.mode}' (choose avg_with_hotspot or max)"
            )
        if not (0 <= self.min_pwm <= self.max_pwm <= 255):
            raise ValueError(f"Invalid PWM bounds: min_pwm={self.min_pwm}, max_pwm={self.max_pwm}")
        if not (0 <= self.fallback_pwm <= 255):
            raise ValueError(f"Invalid fallback_pwm={self.fallback_pwm} (must be 0..255)")
        if self.interval < 0.5:
            raise ValueError("interval must be >= 0.5 seconds")
        if not (0.0 < self.ema_alpha <= 1.0):
            raise ValueError("ema_alpha must be in (0, 1]")
        for zname, z in (("cpu", self.cpu), ("hdd", self.hdd), ("nvme", self.nvme)):
            if z.temp_min >= z.temp_max:
                raise ValueError(f"[{zname}] temp_min ({z.temp_min}) must be < temp_max ({z.temp_max})")
        if self.cpu.hotspot_min >= self.cpu.hotspot_max:
            raise ValueError(
                f"[cpu] hotspot_min ({self.cpu.hotspot_min}) must be < hotspot_max ({self.cpu.hotspot_max})"
            )


@dataclass
class FanHwmon:
    hwmon_dir: str
    pwm_path: str
    enable_path: str
    fan_path: str | None


class SystemdNotifier:
    """Zero-dependency systemd sd_notify client (READY=1, STATUS=..., STOPPING=1)."""

    def __init__(self) -> None:
        addr = os.environ.get("NOTIFY_SOCKET", "")
        self.addr: str | None = None
        self.sock: socket.socket | None = None
        self._last_status: str = ""
        if addr:
            self.addr = ("\0" + addr[1:]) if addr.startswith("@") else addr
            try:
                self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
            except OSError:
                self.sock = None

    def notify(self, payload: str) -> None:
        if not self.sock or not self.addr:
            return
        try:
            self.sock.sendto(payload.encode("utf-8"), self.addr)
        except OSError:
            pass

    def set_status(self, status_line: str, ready: bool = False, stopping: bool = False) -> None:
        parts: list[str] = []
        if ready:
            parts.append("READY=1")
        if stopping:
            parts.append("STOPPING=1")
        if ready or stopping or status_line != self._last_status:
            parts.append(f"STATUS={status_line}")
            self._last_status = status_line
        if parts:
            self.notify("\n".join(parts))

    def close(self) -> None:
        if self.sock:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None


def _read_text(path: str) -> str | None:
    try:
        with open(path, "r", encoding="utf-8") as f:
            return f.read().strip()
    except OSError:
        return None


def _read_int(path: str) -> int | None:
    txt = _read_text(path)
    if txt is None:
        return None
    try:
        return int(txt)
    except ValueError:
        return None


def _write_int(path: str, value: int) -> bool:
    try:
        with open(path, "w", encoding="utf-8") as f:
            f.write(f"{int(value)}\n")
        return True
    except OSError:
        return False


def probe_ata_power_mode(sg_path: str | None) -> str | None:
    """
    Non-waking ATA CHECK POWER MODE (0xE5) probe via SCSI Generic (/dev/sg*).
    Bypasses the Linux block layer so sleeping SATA drives never spin up and
    firmware EPC Standby_z timers are never reset.

    Returns 'standby', 'idle', 'active', or None if unavailable/unprivileged.
    """
    if not sg_path or not os.path.exists(sg_path):
        return None

    sense = ctypes.create_string_buffer(32)
    cdb = (ctypes.c_ubyte * 16)(
        0x85, 0x06, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xE5, 0x00,
    )
    hdr = _SgIoHdr()
    hdr.interface_id = ord("S")
    hdr.dxfer_direction = _SG_DXFER_NONE
    hdr.cmd_len = 16
    hdr.mx_sb_len = 32
    hdr.dxfer_len = 0
    hdr.cmdp = ctypes.cast(cdb, ctypes.c_void_p)
    hdr.sbp = ctypes.cast(sense, ctypes.c_void_p)
    hdr.timeout = 2000

    try:
        fd = os.open(sg_path, os.O_RDONLY | os.O_NONBLOCK)
    except OSError:
        return None
    try:
        fcntl.ioctl(fd, _SG_IO, hdr)
    except OSError:
        return None
    finally:
        try:
            os.close(fd)
        except OSError:
            pass

    raw = bytes(sense.raw[: hdr.sb_len_wr])
    nsect: int | None = None
    ata_err = 0

    if len(raw) >= 8 and (raw[0] & 0x7F) in (0x72, 0x73):
        idx = 8
        end = min(len(raw), 8 + raw[7])
        while idx + 2 <= end:
            dtype = raw[idx]
            dlen = raw[idx + 1]
            if dtype == 0x09 and idx + 14 <= len(raw):
                ata_err = raw[idx + 3]
                nsect = raw[idx + 5]
                ata_status = raw[idx + 13]
                if ata_status & 0x01:  # ATA_ERR
                    return None
                break
            idx += 2 + dlen

    if nsect is None or ata_err != 0:
        return None
    if nsect in (0x00, 0x40):
        return "standby"
    if nsect in (0x80, 0x82, 0x83):
        return "idle"
    if nsect in (0x41, 0x81, 0xFF):
        return "active"
    return "active"


def discover_hwmon(
    chip_name: str, pwm_ch: int, fan_ch: int
) -> tuple[FanHwmon | None, list[tuple[str, str]], list[HddSensor], list[tuple[str, str]]]:
    fan_ctrl: FanHwmon | None = None
    cpu_sensors: list[tuple[str, str]] = []
    hdd_sensors: list[HddSensor] = []
    nvme_sensors: list[tuple[str, str]] = []

    for d in sorted(glob.glob("/sys/class/hwmon/hwmon*")):
        name = _read_text(os.path.join(d, "name"))
        if not name:
            continue

        if name == chip_name and fan_ctrl is None:
            pwm_path = os.path.join(d, f"pwm{pwm_ch}")
            en_path = os.path.join(d, f"pwm{pwm_ch}_enable")
            fan_path = os.path.join(d, f"fan{fan_ch}_input")
            if os.path.exists(pwm_path) and os.path.exists(en_path):
                fan_ctrl = FanHwmon(
                    hwmon_dir=d,
                    pwm_path=pwm_path,
                    enable_path=en_path,
                    fan_path=fan_path if os.path.exists(fan_path) else None,
                )

        elif name in CPU_DRIVER_NAMES:
            for tf in sorted(glob.glob(os.path.join(d, "temp*_input"))):
                base = tf[:-6]
                lbl = _read_text(base + "_label") or os.path.basename(base)
                cpu_sensors.append((lbl, tf))

        elif name == "drivetemp":
            tf = os.path.join(d, "temp1_input")
            if os.path.exists(tf):
                blk_dir = os.path.join(d, "device", "block")
                sg_dir = os.path.join(d, "device", "scsi_generic")
                lbl = os.path.basename(d)
                sg_path: str | None = None
                if os.path.isdir(blk_dir):
                    try:
                        blks = sorted(os.listdir(blk_dir))
                        if blks:
                            lbl = blks[0]
                    except OSError:
                        pass
                if os.path.isdir(sg_dir):
                    try:
                        sgs = sorted(os.listdir(sg_dir))
                        if sgs:
                            candidate = f"/dev/{sgs[0]}"
                            if os.path.exists(candidate):
                                sg_path = candidate
                    except OSError:
                        pass
                hdd_sensors.append(HddSensor(label=lbl, temp_path=tf, sg_path=sg_path))

        elif name == "nvme":
            chosen: tuple[str, str] | None = None
            for tf in sorted(glob.glob(os.path.join(d, "temp*_input"))):
                base = tf[:-6]
                lbl = (_read_text(base + "_label") or "").strip()
                if lbl.lower() == "composite":
                    chosen = (f"{os.path.basename(d)}:Composite", tf)
                    break
            if chosen is None:
                tf1 = os.path.join(d, "temp1_input")
                if os.path.exists(tf1):
                    chosen = (f"{os.path.basename(d)}:temp1", tf1)
            if chosen is not None:
                nvme_sensors.append(chosen)

    hdd_sensors.sort(key=lambda item: item.label)
    return fan_ctrl, cpu_sensors, hdd_sensors, nvme_sensors


def read_group_temps(sensors: list[tuple[str, str]]) -> list[tuple[str, float]]:
    out: list[tuple[str, float]] = []
    for lbl, path in sensors:
        val = _read_int(path)
        if val is not None and -50000 < val < 150000:
            out.append((lbl, val / 1000.0))
    return out


def read_hdd_temps(sensors: list[HddSensor]) -> list[tuple[HddSensor, float]]:
    out: list[tuple[HddSensor, float]] = []
    for s in sensors:
        val = _read_int(s.temp_path)
        if val is not None and -50000 < val < 150000:
            out.append((s, val / 1000.0))
    return out


def summarize_cpu_temps(
    readings: list[tuple[str, float]]
) -> tuple[float, int, str, float, list[tuple[str, float]]]:
    """
    Returns (core_avg_c, core_count, max_label, max_c, core_only_readings).
    Excludes aggregate 'Package id *' sensors from the core average so the
    hottest core is not double-counted, falling back to all CPU readings when
    per-core 'Core *' labels are absent (e.g., AMD Tccd/Tdie sensors).
    """
    core_only = [(lbl, val) for lbl, val in readings if lbl.lower().startswith("core")]
    avg_pool = core_only if core_only else readings
    core_avg = sum(v for _, v in avg_pool) / len(avg_pool)
    max_lbl, max_val = max(readings, key=lambda item: item[1])
    return core_avg, len(avg_pool), max_lbl, max_val, avg_pool


def effective_hdd_temp(
    raw_temp: float,
    power_state: str | None,
    standby_elapsed_sec: float,
    temp_min: float,
    cooldown_min: float,
) -> float:
    """
    Adjusts frozen drivetemp readings for drives in ATA standby:
    when a drive enters standby above temp_min, decays the excess above
    temp_min linearly to 0 across cooldown_min minutes.
    """
    if power_state != "standby" or raw_temp <= temp_min:
        return raw_temp
    if cooldown_min <= 0.0:
        return temp_min
    cooldown_sec = cooldown_min * 60.0
    if standby_elapsed_sec >= cooldown_sec:
        return temp_min
    frac = max(0.0, 1.0 - (standby_elapsed_sec / cooldown_sec))
    return temp_min + (raw_temp - temp_min) * frac


def compute_curve_pwm(
    temp: float,
    t_min: float,
    t_max: float,
    min_pwm: int,
    max_pwm: int,
    curve: str,
) -> int:
    if temp <= t_min:
        return min_pwm
    if temp >= t_max:
        return max_pwm
    x = (temp - t_min) / max(0.1, (t_max - t_min))
    if curve == "linear":
        y = x
    elif curve == "quadratic":
        y = x * x
    else:
        y = x * x * (3.0 - 2.0 * x)
    return int(round(min_pwm + y * (max_pwm - min_pwm)))


def _is_pid_alive(pid: int) -> bool:
    if pid <= 0:
        return False
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def _write_runtime_status(payload: dict[str, object]) -> None:
    tmp_path = f"{RUNTIME_STATUS_PATH}.tmp"
    try:
        with open(tmp_path, "w", encoding="utf-8") as f:
            json.dump(payload, f)
        os.chmod(tmp_path, 0o644)
        os.replace(tmp_path, RUNTIME_STATUS_PATH)
    except OSError:
        pass


def _remove_runtime_status() -> None:
    for p in (RUNTIME_STATUS_PATH, f"{RUNTIME_STATUS_PATH}.tmp"):
        try:
            os.unlink(p)
        except OSError:
            pass


def _load_active_daemon_status(max_age: float = 15.0) -> tuple[dict[str, object] | None, float]:
    txt = _read_text(RUNTIME_STATUS_PATH)
    if not txt:
        return None, 0.0
    try:
        data = json.loads(txt)
        pid = int(data.get("pid", 0))
        ts = float(data.get("timestamp", 0.0))
        age = max(0.0, time.time() - ts)
    except (ValueError, TypeError):
        return None, 0.0
    if pid <= 0 or age > max_age or not _is_pid_alive(pid):
        return None, age
    return data, age


def format_systemd_status(
    zone_temps: dict[str, float],
    cpu_mode: str,
    hdd_power: dict[str, str],
    applied_pwm: int,
    target_pwm: int,
    rpm: int | None,
    winning_zone: str,
) -> str:
    z_parts: list[str] = []
    if "cpu_avg" in zone_temps and "cpu_max" in zone_temps and cpu_mode == "avg_with_hotspot":
        z_parts.append(f"CPU avg {zone_temps['cpu_avg']:.1f}C (max {zone_temps['cpu_max']:.1f}C)")
    elif "cpu_max" in zone_temps:
        z_parts.append(f"CPU {zone_temps['cpu_max']:.1f}C")

    if "hdd" in zone_temps:
        sb_cnt = sum(1 for st in hdd_power.values() if st == "standby")
        tot_cnt = len(hdd_power)
        if tot_cnt > 0 and sb_cnt == tot_cnt:
            z_parts.append(f"HDD {zone_temps['hdd']:.1f}C (standby {sb_cnt}/{tot_cnt})")
        elif sb_cnt > 0:
            z_parts.append(f"HDD {zone_temps['hdd']:.1f}C ({sb_cnt}/{tot_cnt} standby)")
        else:
            z_parts.append(f"HDD {zone_temps['hdd']:.1f}C")

    if "nvme" in zone_temps:
        z_parts.append(f"NVME {zone_temps['nvme']:.1f}C")

    z_str = " | ".join(z_parts) if z_parts else "No sensors"
    pct = applied_pwm / 255.0 * 100.0
    rpm_str = f", {rpm} RPM" if rpm is not None else ""
    if applied_pwm != target_pwm:
        pwm_str = f"PWM {applied_pwm}->{target_pwm}/255 ({pct:.1f}%{rpm_str}, zone={winning_zone})"
    else:
        pwm_str = f"PWM {applied_pwm}/255 ({pct:.1f}%{rpm_str}, zone={winning_zone})"
    return f"{z_str} | Fan {pwm_str}"


def _update_ema(store: dict[str, float], key: str, raw_val: float, alpha: float) -> float:
    prev = store.get(key)
    ema_val = raw_val if prev is None else (alpha * raw_val + (1.0 - alpha) * prev)
    store[key] = ema_val
    return ema_val


def cmd_run(args: argparse.Namespace) -> int:
    cfg = NasFanConfig.load(args.config)
    notifier = SystemdNotifier()
    notifier.set_status(
        f"Starting nas-pwm-fan (waiting for {cfg.chip_name} pwm{cfg.pwm_channel})...",
        ready=True,
    )

    stop_requested = False

    def handle_signal(signum: int, _frame: object) -> None:
        nonlocal stop_requested
        logging.info("Received signal %d, shutting down controller...", signum)
        stop_requested = True

    signal.signal(signal.SIGTERM, handle_signal)
    signal.signal(signal.SIGINT, handle_signal)

    ema_temps: dict[str, float] = {}
    hdd_power_states: dict[str, str] = {}
    hdd_standby_since: dict[str, float] = {}
    last_power_probe_ts = -999.0

    current_pwm: int | None = None
    last_hwmon_dir: str | None = None
    waiting_logged = False
    stall_since: float | None = None
    last_log_pwm: int | None = None
    last_log_zone: str | None = None
    last_heartbeat = 0.0

    logging.info(
        "Started nas-pwm-fan: chip=%s pwm%d fan%d min_pwm=%d max_pwm=%d "
        "cpu_mode=%s curve=%s interval=%.1fs",
        cfg.chip_name,
        cfg.pwm_channel,
        cfg.fan_channel,
        cfg.min_pwm,
        cfg.max_pwm,
        cfg.cpu.mode,
        cfg.curve,
        cfg.interval,
    )

    try:
        while not stop_requested:
            fan_ctrl, cpu_s, hdd_s, nvme_s = discover_hwmon(
                cfg.chip_name, cfg.pwm_channel, cfg.fan_channel
            )
            if fan_ctrl is None:
                if not waiting_logged:
                    logging.info(
                        "Waiting for %s hwmon device to appear (e.g. delayed driver load)...",
                        cfg.chip_name,
                    )
                    waiting_logged = True
                notifier.set_status(f"Waiting for {cfg.chip_name} hwmon device...")
                current_pwm = None
                last_hwmon_dir = None
                deadline = time.monotonic() + 2.0
                while not stop_requested and time.monotonic() < deadline:
                    time.sleep(0.25)
                continue

            waiting_logged = False
            if fan_ctrl.hwmon_dir != last_hwmon_dir:
                logging.info(
                    "Bound fan controller: %s at %s (sensors: cpu=%d, hdd=%d, nvme=%d)",
                    cfg.chip_name,
                    fan_ctrl.hwmon_dir,
                    len(cpu_s),
                    len(hdd_s),
                    len(nvme_s),
                )
                last_hwmon_dir = fan_ctrl.hwmon_dir
                current_pwm = _read_int(fan_ctrl.pwm_path)

            if _read_int(fan_ctrl.enable_path) != 1:
                if current_pwm is not None:
                    _write_int(fan_ctrl.pwm_path, current_pwm)
                _write_int(fan_ctrl.enable_path, 1)

            now = time.monotonic()
            if hdd_s and (now - last_power_probe_ts >= _HDD_POWER_PROBE_INTERVAL_SEC):
                active_labels = {s.label for s in hdd_s}
                for stale_lbl in list(hdd_power_states):
                    if stale_lbl not in active_labels:
                        hdd_power_states.pop(stale_lbl, None)
                        hdd_standby_since.pop(stale_lbl, None)
                for s in hdd_s:
                    pstate = probe_ata_power_mode(s.sg_path)
                    if pstate is not None:
                        hdd_power_states[s.label] = pstate
                        if pstate == "standby":
                            hdd_standby_since.setdefault(s.label, now)
                        else:
                            hdd_standby_since.pop(s.label, None)
                last_power_probe_ts = now

            cpu_readings = read_group_temps(cpu_s)
            hdd_readings = read_hdd_temps(hdd_s)
            nvme_readings = read_group_temps(nvme_s)

            any_valid_temp = False
            target_pwm = cfg.min_pwm
            winning_zone = "idle"
            hit_max = False
            summary_parts: list[str] = []
            zone_ema_snapshot: dict[str, float] = {}
            zone_pwm_snapshot: dict[str, int] = {}

            # 1. CPU evaluation (dual-rule avg_with_hotspot or classic max)
            if cpu_readings:
                any_valid_temp = True
                raw_avg, _, _, raw_max, _ = summarize_cpu_temps(cpu_readings)
                ema_avg = _update_ema(ema_temps, "cpu_avg", raw_avg, cfg.ema_alpha)
                ema_max = _update_ema(ema_temps, "cpu_max", raw_max, cfg.ema_alpha)
                zone_ema_snapshot["cpu_avg"] = round(ema_avg, 2)
                zone_ema_snapshot["cpu_max"] = round(ema_max, 2)

                if cfg.cpu.mode == "avg_with_hotspot":
                    pwm_avg = (
                        compute_curve_pwm(
                            ema_avg,
                            cfg.cpu.temp_min,
                            cfg.cpu.temp_max,
                            cfg.min_pwm,
                            cfg.max_pwm,
                            cfg.curve,
                        )
                        if cfg.cpu.enabled
                        else cfg.min_pwm
                    )
                    pwm_hot = (
                        compute_curve_pwm(
                            ema_max,
                            cfg.cpu.hotspot_min,
                            cfg.cpu.hotspot_max,
                            cfg.min_pwm,
                            cfg.max_pwm,
                            cfg.curve,
                        )
                        if cfg.cpu.enabled
                        else cfg.min_pwm
                    )
                    zone_pwm_snapshot["cpu_avg"] = pwm_avg
                    zone_pwm_snapshot["cpu_hotspot"] = pwm_hot
                    cpu_pwm = max(pwm_avg, pwm_hot)
                    cpu_zone_name = "cpu-hotspot" if pwm_hot > pwm_avg else "cpu"
                    summary_parts.append(
                        f"cpu_avg={ema_avg:.1f}C/max={ema_max:.1f}C(pwm={cpu_pwm})"
                    )
                    if cfg.cpu.enabled:
                        if ema_avg >= cfg.cpu.temp_max or ema_max >= cfg.cpu.hotspot_max:
                            hit_max = True
                        if cpu_pwm > target_pwm:
                            target_pwm = cpu_pwm
                            winning_zone = cpu_zone_name
                else:
                    cpu_pwm = (
                        compute_curve_pwm(
                            ema_max,
                            cfg.cpu.temp_min,
                            cfg.cpu.temp_max,
                            cfg.min_pwm,
                            cfg.max_pwm,
                            cfg.curve,
                        )
                        if cfg.cpu.enabled
                        else cfg.min_pwm
                    )
                    zone_pwm_snapshot["cpu"] = cpu_pwm
                    summary_parts.append(f"cpu={ema_max:.1f}C(pwm={cpu_pwm})")
                    if cfg.cpu.enabled:
                        if ema_max >= cfg.cpu.temp_max:
                            hit_max = True
                        if cpu_pwm > target_pwm:
                            target_pwm = cpu_pwm
                            winning_zone = "cpu"

            # 2. SATA HDD zone (with standby frozen-cache cooldown decay)
            if hdd_readings:
                any_valid_temp = True
                eff_hdd_vals: list[float] = []
                for s, raw_t in hdd_readings:
                    pstate = hdd_power_states.get(s.label)
                    sb_elapsed = (
                        (now - hdd_standby_since[s.label])
                        if pstate == "standby" and s.label in hdd_standby_since
                        else 0.0
                    )
                    eff_hdd_vals.append(
                        effective_hdd_temp(
                            raw_t,
                            pstate,
                            sb_elapsed,
                            cfg.hdd.temp_min,
                            cfg.hdd.standby_cooldown_min,
                        )
                    )
                eff_hdd_max = max(eff_hdd_vals)
                ema_hdd = _update_ema(ema_temps, "hdd", eff_hdd_max, cfg.ema_alpha)
                zone_ema_snapshot["hdd"] = round(ema_hdd, 2)
                hdd_pwm = (
                    compute_curve_pwm(
                        ema_hdd,
                        cfg.hdd.temp_min,
                        cfg.hdd.temp_max,
                        cfg.min_pwm,
                        cfg.max_pwm,
                        cfg.curve,
                    )
                    if cfg.hdd.enabled
                    else cfg.min_pwm
                )
                zone_pwm_snapshot["hdd"] = hdd_pwm
                sb_cnt = sum(1 for s, _ in hdd_readings if hdd_power_states.get(s.label) == "standby")
                sb_tag = f",standby={sb_cnt}/{len(hdd_readings)}" if sb_cnt > 0 else ""
                summary_parts.append(f"hdd={ema_hdd:.1f}C(pwm={hdd_pwm}{sb_tag})")
                if cfg.hdd.enabled:
                    if ema_hdd >= cfg.hdd.temp_max:
                        hit_max = True
                    if hdd_pwm > target_pwm:
                        target_pwm = hdd_pwm
                        winning_zone = "hdd"

            # 3. NVMe Composite zone
            if nvme_readings:
                any_valid_temp = True
                raw_nvme_max = max(v for _, v in nvme_readings)
                ema_nvme = _update_ema(ema_temps, "nvme", raw_nvme_max, cfg.ema_alpha)
                zone_ema_snapshot["nvme"] = round(ema_nvme, 2)
                nvme_pwm = (
                    compute_curve_pwm(
                        ema_nvme,
                        cfg.nvme.temp_min,
                        cfg.nvme.temp_max,
                        cfg.min_pwm,
                        cfg.max_pwm,
                        cfg.curve,
                    )
                    if cfg.nvme.enabled
                    else cfg.min_pwm
                )
                zone_pwm_snapshot["nvme"] = nvme_pwm
                summary_parts.append(f"nvme={ema_nvme:.1f}C(pwm={nvme_pwm})")
                if cfg.nvme.enabled:
                    if ema_nvme >= cfg.nvme.temp_max:
                        hit_max = True
                    if nvme_pwm > target_pwm:
                        target_pwm = nvme_pwm
                        winning_zone = "nvme"

            if not any_valid_temp:
                target_pwm = max(cfg.fallback_pwm, 120)
                winning_zone = "failsafe"

            if current_pwm is None:
                next_pwm = target_pwm
            elif hit_max:
                next_pwm = cfg.max_pwm
            elif target_pwm > current_pwm:
                if target_pwm - current_pwm >= cfg.pwm_deadband:
                    next_pwm = min(target_pwm, current_pwm + cfg.max_step_up)
                else:
                    next_pwm = current_pwm
            elif target_pwm < current_pwm:
                if current_pwm - target_pwm >= cfg.pwm_deadband or target_pwm == cfg.min_pwm:
                    next_pwm = max(target_pwm, current_pwm - cfg.max_step_down)
                else:
                    next_pwm = current_pwm
            else:
                next_pwm = current_pwm

            rpm = _read_int(fan_ctrl.fan_path) if fan_ctrl.fan_path else None
            applied_pwm = next_pwm
            stalled = False

            if rpm is not None and next_pwm > 0 and rpm < cfg.min_running_rpm:
                if stall_since is None:
                    stall_since = now
                elapsed_stall = now - stall_since
                boost = cfg.kickstart_pwm if elapsed_stall < 18.0 else max(cfg.kickstart_pwm, 90)
                if applied_pwm < boost:
                    applied_pwm = boost
                if elapsed_stall >= 18.0:
                    stalled = True
                    logging.warning(
                        "fan%d RPM=%d (<%d) for %.0fs, boosting PWM=%d",
                        cfg.fan_channel,
                        rpm,
                        cfg.min_running_rpm,
                        elapsed_stall,
                        applied_pwm,
                    )
            else:
                stall_since = None

            if _write_int(fan_ctrl.pwm_path, applied_pwm):
                current_pwm = next_pwm

            notifier.set_status(
                format_systemd_status(
                    zone_ema_snapshot,
                    cfg.cpu.mode,
                    hdd_power_states,
                    applied_pwm,
                    target_pwm,
                    rpm,
                    winning_zone,
                )
            )
            _write_runtime_status(
                {
                    "pid": os.getpid(),
                    "timestamp": time.time(),
                    "hwmon_dir": fan_ctrl.hwmon_dir,
                    "applied_pwm": applied_pwm,
                    "target_pwm": target_pwm,
                    "rpm": rpm,
                    "winning_zone": winning_zone,
                    "stalled": stalled,
                    "cpu_mode": cfg.cpu.mode,
                    "ema_temps": zone_ema_snapshot,
                    "zone_pwms": zone_pwm_snapshot,
                    "hdd_power": dict(hdd_power_states),
                    "hdd_standby_sec": {
                        lbl: round(now - ts_since, 1)
                        for lbl, ts_since in hdd_standby_since.items()
                        if hdd_power_states.get(lbl) == "standby"
                    },
                }
            )

            if (
                last_log_pwm is None
                or abs(applied_pwm - last_log_pwm) >= 12
                or winning_zone != last_log_zone
                or (last_log_pwm != cfg.min_pwm and applied_pwm == cfg.min_pwm)
                or (now - last_heartbeat >= 900.0)
            ):
                rpm_str = f"{rpm} RPM" if rpm is not None else "n/a"
                logging.info(
                    "PWM=%3d (%s, zone=%s) | %s",
                    applied_pwm,
                    rpm_str,
                    winning_zone,
                    " ".join(summary_parts),
                )
                last_log_pwm = applied_pwm
                last_log_zone = winning_zone
                last_heartbeat = now

            deadline = time.monotonic() + cfg.interval
            while not stop_requested and time.monotonic() < deadline:
                time.sleep(min(0.4, max(0.05, deadline - time.monotonic())))
    except Exception as exc:
        logging.exception("Unhandled error in control loop; restoring hardware automatic mode!")
        notifier.set_status(f"Fail-safe restore ({type(exc).__name__}: {exc})")
        _remove_runtime_status()
        fan_ctrl, _, _, _ = discover_hwmon(cfg.chip_name, cfg.pwm_channel, cfg.fan_channel)
        if fan_ctrl is not None:
            _write_int(fan_ctrl.pwm_path, max(cfg.fallback_pwm, 128))
            _write_int(fan_ctrl.enable_path, cfg.restore_mode)
        notifier.close()
        return 1
    finally:
        _remove_runtime_status()
        if stop_requested:
            fan_ctrl, _, _, _ = discover_hwmon(cfg.chip_name, cfg.pwm_channel, cfg.fan_channel)
            if fan_ctrl is not None:
                _write_int(fan_ctrl.pwm_path, cfg.fallback_pwm)
                _write_int(fan_ctrl.enable_path, cfg.restore_mode)
                logging.info(
                    "Restored %s pwm%d=%d, enable=%d (hardware auto)",
                    fan_ctrl.hwmon_dir,
                    cfg.pwm_channel,
                    cfg.fallback_pwm,
                    cfg.restore_mode,
                )
            notifier.set_status(
                f"Stopping, restored pwm{cfg.pwm_channel}={cfg.fallback_pwm} (enable={cfg.restore_mode})",
                stopping=True,
            )
            notifier.close()

    return 0


def cmd_status(args: argparse.Namespace) -> int:
    cfg = NasFanConfig.load(args.config)
    fan_ctrl, cpu_s, hdd_s, nvme_s = discover_hwmon(
        cfg.chip_name, cfg.pwm_channel, cfg.fan_channel
    )
    rt, rt_age = _load_active_daemon_status(max_age=max(15.0, cfg.interval * 4.0))

    print(
        f"Config        : {args.config} (curve={cfg.curve}, cpu_mode={cfg.cpu.mode}, "
        f"min_pwm={cfg.min_pwm}, max_pwm={cfg.max_pwm})"
    )
    if fan_ctrl is not None:
        cur_pwm = _read_int(fan_ctrl.pwm_path)
        cur_en = _read_int(fan_ctrl.enable_path)
        cur_rpm = _read_int(fan_ctrl.fan_path) if fan_ctrl.fan_path else None
        pct = (cur_pwm / 255.0 * 100.0) if cur_pwm is not None else 0.0
        mode_desc = {0: "full-speed", 1: "manual-software", 2: "hardware-auto"}.get(
            cur_en if cur_en is not None else -1, "unknown"
        )
        print(
            f"Fan Hardware  : {cfg.chip_name} ({fan_ctrl.hwmon_dir}) | "
            f"pwm{cfg.pwm_channel}={cur_pwm}/255 ({pct:.1f}%, enable={cur_en} {mode_desc}) | "
            f"fan{cfg.fan_channel}={cur_rpm} RPM"
        )
    else:
        print(f"Fan Hardware  : {cfg.chip_name} NOT FOUND in /sys/class/hwmon")

    best_pwm = cfg.min_pwm
    best_zone = "idle"
    ema_map = rt.get("ema_temps", {}) if isinstance(rt, dict) else {}
    rt_hdd_power = rt.get("hdd_power", {}) if isinstance(rt, dict) else {}

    print("-" * 80)
    cpu_readings = read_group_temps(cpu_s)
    if not cpu_readings:
        print(f"CPU           : no readings (enabled={cfg.cpu.enabled})")
    else:
        raw_avg, core_cnt, max_lbl, raw_max, core_pool = summarize_cpu_temps(cpu_readings)
        core_detail = ", ".join(f"{k}={v:.1f}C" for k, v in core_pool[:8])
        if len(core_pool) > 8:
            core_detail += f" (+{len(core_pool) - 8} more)"

        if cfg.cpu.mode == "avg_with_hotspot":
            eff_avg = (
                float(ema_map["cpu_avg"])
                if isinstance(ema_map, dict) and "cpu_avg" in ema_map
                else raw_avg
            )
            eff_max = (
                float(ema_map["cpu_max"])
                if isinstance(ema_map, dict) and "cpu_max" in ema_map
                else raw_max
            )
            pwm_avg = (
                compute_curve_pwm(
                    eff_avg,
                    cfg.cpu.temp_min,
                    cfg.cpu.temp_max,
                    cfg.min_pwm,
                    cfg.max_pwm,
                    cfg.curve,
                )
                if cfg.cpu.enabled
                else cfg.min_pwm
            )
            pwm_hot = (
                compute_curve_pwm(
                    eff_max,
                    cfg.cpu.hotspot_min,
                    cfg.cpu.hotspot_max,
                    cfg.min_pwm,
                    cfg.max_pwm,
                    cfg.curve,
                )
                if cfg.cpu.enabled
                else cfg.min_pwm
            )
            avg_ema_note = (
                f" (EMA {eff_avg:.1f}C)"
                if isinstance(ema_map, dict) and "cpu_avg" in ema_map
                else ""
            )
            max_ema_note = (
                f" (EMA {eff_max:.1f}C)"
                if isinstance(ema_map, dict) and "cpu_max" in ema_map
                else ""
            )
            print(
                f"CPU (avg)     : avg={raw_avg:4.1f}C{avg_ema_note} [{core_cnt} cores] | "
                f"range=[{cfg.cpu.temp_min:.0f}..{cfg.cpu.temp_max:.0f}C] -> PWM={pwm_avg:3d} | {core_detail}"
            )
            print(
                f"CPU (hotspot) : max={raw_max:4.1f}C{max_ema_note} [{max_lbl}] | "
                f"range=[{cfg.cpu.hotspot_min:.0f}..{cfg.cpu.hotspot_max:.0f}C] -> PWM={pwm_hot:3d}"
            )
            if cfg.cpu.enabled:
                if pwm_avg > best_pwm:
                    best_pwm = pwm_avg
                    best_zone = "cpu"
                if pwm_hot > best_pwm:
                    best_pwm = pwm_hot
                    best_zone = "cpu-hotspot"
        else:
            eff_max = (
                float(ema_map["cpu_max"])
                if isinstance(ema_map, dict) and "cpu_max" in ema_map
                else raw_max
            )
            pwm_max = (
                compute_curve_pwm(
                    eff_max,
                    cfg.cpu.temp_min,
                    cfg.cpu.temp_max,
                    cfg.min_pwm,
                    cfg.max_pwm,
                    cfg.curve,
                )
                if cfg.cpu.enabled
                else cfg.min_pwm
            )
            max_ema_note = (
                f" (EMA {eff_max:.1f}C)"
                if isinstance(ema_map, dict) and "cpu_max" in ema_map
                else ""
            )
            print(
                f"CPU           : max={raw_max:4.1f}C{max_ema_note} [{max_lbl}] | "
                f"range=[{cfg.cpu.temp_min:.0f}..{cfg.cpu.temp_max:.0f}C] -> PWM={pwm_max:3d} | {core_detail}"
            )
            if cfg.cpu.enabled and pwm_max > best_pwm:
                best_pwm = pwm_max
                best_zone = "cpu"

    # SATA HDD zone (display non-waking power mode per drive: standby / idle / active)
    hdd_readings = read_hdd_temps(hdd_s)
    if not hdd_readings:
        print(f"HDD           : no readings (enabled={cfg.hdd.enabled})")
    else:
        power_map: dict[str, str] = {}
        for s, _ in hdd_readings:
            if isinstance(rt_hdd_power, dict) and s.label in rt_hdd_power:
                power_map[s.label] = str(rt_hdd_power[s.label])
            else:
                probed = probe_ata_power_mode(s.sg_path)
                if probed is not None:
                    power_map[s.label] = probed

        max_sensor, max_t = max(hdd_readings, key=lambda item: item[1])
        eff_t = (
            float(ema_map["hdd"])
            if isinstance(ema_map, dict) and "hdd" in ema_map
            else max_t
        )
        z_pwm = (
            compute_curve_pwm(
                eff_t, cfg.hdd.temp_min, cfg.hdd.temp_max, cfg.min_pwm, cfg.max_pwm, cfg.curve
            )
            if cfg.hdd.enabled
            else cfg.min_pwm
        )
        detail_items: list[str] = []
        for s, v in hdd_readings[:6]:
            st = power_map.get(s.label)
            if st:
                detail_items.append(f"{s.label}={v:.1f}C({st})")
            else:
                detail_items.append(f"{s.label}={v:.1f}C")
        detail = ", ".join(detail_items)
        if len(hdd_readings) > 6:
            detail += f" (+{len(hdd_readings) - 6} more)"

        sb_cnt = sum(1 for st in power_map.values() if st == "standby")
        sb_badge = f", {sb_cnt}/{len(hdd_readings)} standby" if sb_cnt > 0 else ""
        ema_note = (
            f" (EMA {eff_t:.1f}C)" if isinstance(ema_map, dict) and "hdd" in ema_map else ""
        )
        print(
            f"HDD           : max={max_t:4.1f}C{ema_note} [{max_sensor.label}{sb_badge}] | "
            f"range=[{cfg.hdd.temp_min:.0f}..{cfg.hdd.temp_max:.0f}C] -> PWM={z_pwm:3d} | {detail}"
        )
        if cfg.hdd.enabled and z_pwm > best_pwm:
            best_pwm = z_pwm
            best_zone = "hdd"

    # NVMe zone
    nvme_readings = read_group_temps(nvme_s)
    if not nvme_readings:
        print(f"NVMe          : no readings (enabled={cfg.nvme.enabled})")
    else:
        max_lbl, max_t = max(nvme_readings, key=lambda item: item[1])
        eff_t = (
            float(ema_map["nvme"])
            if isinstance(ema_map, dict) and "nvme" in ema_map
            else max_t
        )
        z_pwm = (
            compute_curve_pwm(
                eff_t, cfg.nvme.temp_min, cfg.nvme.temp_max, cfg.min_pwm, cfg.max_pwm, cfg.curve
            )
            if cfg.nvme.enabled
            else cfg.min_pwm
        )
        detail = ", ".join(f"{k}={v:.1f}C" for k, v in nvme_readings[:6])
        if len(nvme_readings) > 6:
            detail += f" (+{len(nvme_readings) - 6} more)"
        ema_note = (
            f" (EMA {eff_t:.1f}C)" if isinstance(ema_map, dict) and "nvme" in ema_map else ""
        )
        print(
            f"NVMe          : max={max_t:4.1f}C{ema_note} [{max_lbl}] | "
            f"range=[{cfg.nvme.temp_min:.0f}..{cfg.nvme.temp_max:.0f}C] -> PWM={z_pwm:3d} | {detail}"
        )
        if cfg.nvme.enabled and z_pwm > best_pwm:
            best_pwm = z_pwm
            best_zone = "nvme"

    print("-" * 80)
    print(f"Target Demand : PWM={best_pwm}/255 ({best_pwm / 255.0 * 100.0:.1f}%, active_zone={best_zone})")

    if rt is not None:
        print(
            f"Daemon Status : active (PID {rt.get('pid')}) | "
            f"applied_pwm={rt.get('applied_pwm')}/255, target_pwm={rt.get('target_pwm')}/255, "
            f"zone={rt.get('winning_zone')} (updated {rt_age:.1f}s ago)"
        )
    else:
        print("Daemon Status : inactive (service not running)")
    return 0


def cmd_rpm(args: argparse.Namespace) -> int:
    cfg = NasFanConfig.load(args.config)
    fan_ctrl, _, _, _ = discover_hwmon(cfg.chip_name, cfg.pwm_channel, cfg.fan_channel)
    if fan_ctrl is None or fan_ctrl.fan_path is None:
        print(
            f"Fan sensor {cfg.chip_name}/fan{cfg.fan_channel}_input not found.",
            file=sys.stderr,
        )
        return 1
    rpm = _read_int(fan_ctrl.fan_path)
    if rpm is None:
        print(f"Unable to read {fan_ctrl.fan_path}.", file=sys.stderr)
        return 1
    if args.raw:
        print(rpm)
    else:
        print(f"{rpm} RPM")
    return 0


def _parse_pwm_arg(raw: str) -> int:
    s = raw.strip()
    if s.endswith("%"):
        pct = float(s[:-1])
        if not (0.0 <= pct <= 100.0):
            raise ValueError("Percentage must be between 0% and 100%")
        return int(round(pct / 100.0 * 255.0))
    val = int(s)
    if not (0 <= val <= 255):
        raise ValueError("Raw PWM value must be between 0 and 255")
    return val


def cmd_set(args: argparse.Namespace) -> int:
    cfg = NasFanConfig.load(args.config)
    try:
        pwm_val = _parse_pwm_arg(args.value)
    except ValueError as exc:
        print(f"Invalid PWM value '{args.value}': {exc}", file=sys.stderr)
        return 2

    fan_ctrl, _, _, _ = discover_hwmon(cfg.chip_name, cfg.pwm_channel, cfg.fan_channel)
    if fan_ctrl is None:
        print(f"Fan controller '{cfg.chip_name}' not found.", file=sys.stderr)
        return 1
    if not _write_int(fan_ctrl.enable_path, 1) or not _write_int(fan_ctrl.pwm_path, pwm_val):
        print(f"Failed to write {fan_ctrl.pwm_path} (run with sudo).", file=sys.stderr)
        return 1
    print(
        f"Set {cfg.chip_name} ({fan_ctrl.hwmon_dir}) pwm{cfg.pwm_channel} = "
        f"{pwm_val}/255 ({pwm_val / 255.0 * 100.0:.1f}%, enable=1)"
    )
    return 0


def cmd_restore(args: argparse.Namespace) -> int:
    cfg = NasFanConfig.load(args.config)
    fan_ctrl, _, _, _ = discover_hwmon(cfg.chip_name, cfg.pwm_channel, cfg.fan_channel)
    if fan_ctrl is None:
        print(f"Fan controller '{cfg.chip_name}' not found.", file=sys.stderr)
        return 1
    if not _write_int(fan_ctrl.pwm_path, cfg.fallback_pwm) or not _write_int(
        fan_ctrl.enable_path, cfg.restore_mode
    ):
        print(f"Failed to restore {fan_ctrl.enable_path} (run with sudo).", file=sys.stderr)
        return 1
    print(
        f"Restored {cfg.chip_name} ({fan_ctrl.hwmon_dir}) pwm{cfg.pwm_channel} = "
        f"{cfg.fallback_pwm}/255, enable={cfg.restore_mode} (hardware auto)"
    )
    return 0


def cmd_test(args: argparse.Namespace) -> int:
    cfg = NasFanConfig.load(args.config)
    fan_ctrl, _, _, _ = discover_hwmon(cfg.chip_name, cfg.pwm_channel, cfg.fan_channel)
    if fan_ctrl is None:
        print(f"Fan controller '{cfg.chip_name}' not found.", file=sys.stderr)
        return 1

    orig_en = _read_int(fan_ctrl.enable_path)
    orig_pwm = _read_int(fan_ctrl.pwm_path)
    if not _write_int(fan_ctrl.enable_path, 1):
        print(f"Failed to enable manual PWM on {fan_ctrl.enable_path} (run with sudo).", file=sys.stderr)
        return 1

    steps = [cfg.min_pwm, 80, 160, 255, cfg.min_pwm]
    print(
        f"Running PWM ramp test on {cfg.chip_name} ({fan_ctrl.hwmon_dir}) pwm{cfg.pwm_channel}..."
    )
    try:
        for pwm_val in steps:
            _write_int(fan_ctrl.pwm_path, pwm_val)
            time.sleep(8.0)
            rpm = _read_int(fan_ctrl.fan_path) if fan_ctrl.fan_path else None
            print(
                f"  -> PWM {pwm_val:3d}/255 ({pwm_val / 255.0 * 100.0:5.1f}%, held 8s) -> {rpm} RPM",
                flush=True,
            )
    finally:
        if orig_pwm is not None:
            _write_int(fan_ctrl.pwm_path, orig_pwm)
        if orig_en is not None:
            _write_int(fan_ctrl.enable_path, orig_en)
    print("Ramp test finished and previous PWM state restored.")
    return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="x86 NAS Multi-Zone (CPU/HDD/NVMe) Hardware PWM Fan Controller"
    )
    p.add_argument(
        "-c",
        "--config",
        default=DEFAULT_CONFIG_PATH,
        help=f"Path to configuration file (default: {DEFAULT_CONFIG_PATH})",
    )
    p.add_argument("-v", "--verbose", action="store_true", help="Enable debug logging")

    sub = p.add_subparsers(dest="command")
    sub.add_parser("run", help="Run continuous multi-zone fan control daemon (default)")
    sub.add_parser("status", help="Show live CPU/HDD/NVMe temperatures, PWM state, and fan RPM")

    p_rpm = sub.add_parser("rpm", help="Read current live fan speed in RPM")
    p_rpm.add_argument("--raw", action="store_true", help="Print integer RPM only")

    p_set = sub.add_parser("set", help="Manually set raw PWM (0-255) or percentage (e.g. 50%%)")
    p_set.add_argument("value", help="Raw PWM integer (0..255) or percentage with %% (0%%..100%%)")

    sub.add_parser("restore", help="Restore hardware automatic PWM control mode")
    sub.add_parser("test", help="Run a stepped PWM speed ramp test and restore original state")
    return p


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()
    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format="%(asctime)s [%(levelname)s] %(message)s",
        datefmt="%Y-%m-%d %H:%M:%S",
    )

    cmd = args.command or "run"
    if cmd == "run":
        return cmd_run(args)
    if cmd == "status":
        return cmd_status(args)
    if cmd == "rpm":
        return cmd_rpm(args)
    if cmd == "set":
        return cmd_set(args)
    if cmd == "restore":
        return cmd_restore(args)
    if cmd == "test":
        return cmd_test(args)
    parser.print_help()
    return 2


if __name__ == "__main__":
    sys.exit(main())
