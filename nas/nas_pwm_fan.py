#!/usr/bin/env python3
"""
x86 NAS Multi-Zone (CPU + SATA HDD + NVMe) Hardware PWM Fan Controller.

Dynamically discovers Super I/O fan controllers (e.g., IT8613E / NCT6775) and
thermal sensors (coretemp/k10temp, drivetemp, nvme) by hwmon driver name on
every control cycle so kernel updates and delayed out-of-tree driver reloads
(such as fnOS ite-it87_driver) never break fan control.

Features independent per-zone thermal curves (taking the maximum cooling demand),
EMA smoothing, asymmetric ramp-up/glide-down slew-rate control, cold-start and
stall recovery boost, hardware SmartGuardian auto-mode fallback on exit, and
zero-dependency systemd sd_notify integration.
"""

from __future__ import annotations

import argparse
import configparser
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


@dataclass
class ZoneConfig:
    enabled: bool = True
    temp_min: float = 40.0
    temp_max: float = 70.0


@dataclass
class NasFanConfig:
    interval: float = 3.0
    ema_alpha: float = 0.35
    curve: str = "scurve"  # scurve | linear | quadratic

    chip_name: str = "it8613"
    pwm_channel: int = 3
    fan_channel: int = 3
    min_pwm: int = 36
    max_pwm: int = 255
    kickstart_pwm: int = 55
    min_running_rpm: int = 240
    max_step_up: int = 40
    max_step_down: int = 8
    pwm_deadband: int = 2
    fallback_pwm: int = 80
    restore_mode: int = 2

    cpu: ZoneConfig = field(default_factory=lambda: ZoneConfig(True, 42.0, 72.0))
    hdd: ZoneConfig = field(default_factory=lambda: ZoneConfig(True, 36.0, 48.0))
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

        for sec_name, zone_obj in (("cpu", cfg.cpu), ("hdd", cfg.hdd), ("nvme", cfg.nvme)):
            if sec_name in parser:
                s = parser[sec_name]
                zone_obj.enabled = s.getboolean("enabled", zone_obj.enabled)
                zone_obj.temp_min = s.getfloat("temp_min", zone_obj.temp_min)
                zone_obj.temp_max = s.getfloat("temp_max", zone_obj.temp_max)

        cfg.validate()
        return cfg

    def validate(self) -> None:
        if self.curve not in ("linear", "scurve", "quadratic"):
            raise ValueError(f"Unsupported curve '{self.curve}' (choose linear, scurve, or quadratic)")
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


def discover_hwmon(
    chip_name: str, pwm_ch: int, fan_ch: int
) -> tuple[FanHwmon | None, list[tuple[str, str]], list[tuple[str, str]], list[tuple[str, str]]]:
    fan_ctrl: FanHwmon | None = None
    cpu_sensors: list[tuple[str, str]] = []
    hdd_sensors: list[tuple[str, str]] = []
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
                lbl = os.path.basename(d)
                if os.path.isdir(blk_dir):
                    try:
                        blks = sorted(os.listdir(blk_dir))
                        if blks:
                            lbl = blks[0]
                    except OSError:
                        pass
                hdd_sensors.append((lbl, tf))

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

    hdd_sensors.sort(key=lambda item: item[0])
    return fan_ctrl, cpu_sensors, hdd_sensors, nvme_sensors


def read_group_temps(sensors: list[tuple[str, str]]) -> list[tuple[str, float]]:
    out: list[tuple[str, float]] = []
    for lbl, path in sensors:
        val = _read_int(path)
        if val is not None and -50000 < val < 150000:
            out.append((lbl, val / 1000.0))
    return out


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
    applied_pwm: int,
    target_pwm: int,
    rpm: int | None,
    winning_zone: str,
) -> str:
    z_parts = [f"{k.upper()} {v:.1f}C" for k, v in zone_temps.items()]
    z_str = " | ".join(z_parts) if z_parts else "No sensors"
    pct = applied_pwm / 255.0 * 100.0
    rpm_str = f", {rpm} RPM" if rpm is not None else ""
    if applied_pwm != target_pwm:
        pwm_str = f"PWM {applied_pwm}->{target_pwm}/255 ({pct:.1f}%{rpm_str}, zone={winning_zone})"
    else:
        pwm_str = f"PWM {applied_pwm}/255 ({pct:.1f}%{rpm_str}, zone={winning_zone})"
    return f"{z_str} | Fan {pwm_str}"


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

    zone_defs = {
        "cpu": cfg.cpu,
        "hdd": cfg.hdd,
        "nvme": cfg.nvme,
    }

    ema_temps: dict[str, float] = {}
    current_pwm: int | None = None
    last_hwmon_dir: str | None = None
    waiting_logged = False
    stall_since: float | None = None
    last_log_pwm: int | None = None
    last_log_zone: str | None = None
    last_heartbeat = 0.0

    logging.info(
        "Started nas-pwm-fan: chip=%s pwm%d fan%d min_pwm=%d max_pwm=%d curve=%s interval=%.1fs",
        cfg.chip_name,
        cfg.pwm_channel,
        cfg.fan_channel,
        cfg.min_pwm,
        cfg.max_pwm,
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

            raw_groups = {
                "cpu": read_group_temps(cpu_s),
                "hdd": read_group_temps(hdd_s),
                "nvme": read_group_temps(nvme_s),
            }

            any_valid_temp = False
            target_pwm = cfg.min_pwm
            winning_zone = "idle"
            hit_max = False
            summary_parts: list[str] = []
            zone_ema_snapshot: dict[str, float] = {}
            zone_pwm_snapshot: dict[str, int] = {}

            for zname in ("cpu", "hdd", "nvme"):
                zcfg = zone_defs[zname]
                readings = raw_groups[zname]
                if not readings:
                    continue
                any_valid_temp = True
                raw_max = max(v for _, v in readings)
                prev = ema_temps.get(zname)
                ema_val = (
                    raw_max
                    if prev is None
                    else (cfg.ema_alpha * raw_max + (1.0 - cfg.ema_alpha) * prev)
                )
                ema_temps[zname] = ema_val
                zone_ema_snapshot[zname] = round(ema_val, 2)
                z_pwm = (
                    compute_curve_pwm(
                        ema_val, zcfg.temp_min, zcfg.temp_max, cfg.min_pwm, cfg.max_pwm, cfg.curve
                    )
                    if zcfg.enabled
                    else cfg.min_pwm
                )
                zone_pwm_snapshot[zname] = z_pwm
                summary_parts.append(f"{zname}={ema_val:.1f}C(pwm={z_pwm})")
                if zcfg.enabled:
                    if ema_val >= zcfg.temp_max:
                        hit_max = True
                    if z_pwm > target_pwm:
                        target_pwm = z_pwm
                        winning_zone = zname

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
            now = time.monotonic()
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
                format_systemd_status(zone_ema_snapshot, applied_pwm, target_pwm, rpm, winning_zone)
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
                    "ema_temps": zone_ema_snapshot,
                    "zone_pwms": zone_pwm_snapshot,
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
        f"Config        : {args.config} (curve={cfg.curve}, "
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

    zones = [
        ("cpu", "CPU", cpu_s, cfg.cpu),
        ("hdd", "HDD", hdd_s, cfg.hdd),
        ("nvme", "NVMe", nvme_s, cfg.nvme),
    ]
    best_pwm = cfg.min_pwm
    best_zone = "idle"
    ema_map = rt.get("ema_temps", {}) if isinstance(rt, dict) else {}

    print("-" * 76)
    for key, title, sensors, zcfg in zones:
        readings = read_group_temps(sensors)
        if not readings:
            print(f"{title:6s}        : no readings (enabled={zcfg.enabled})")
            continue
        max_lbl, max_t = max(readings, key=lambda item: item[1])
        eff_t = float(ema_map[key]) if isinstance(ema_map, dict) and key in ema_map else max_t
        z_pwm = (
            compute_curve_pwm(
                eff_t, zcfg.temp_min, zcfg.temp_max, cfg.min_pwm, cfg.max_pwm, cfg.curve
            )
            if zcfg.enabled
            else cfg.min_pwm
        )
        detail = ", ".join(f"{k}={v:.1f}C" for k, v in readings[:6])
        if len(readings) > 6:
            detail += f" (+{len(readings) - 6} more)"
        ema_note = f" (EMA {eff_t:.1f}C)" if isinstance(ema_map, dict) and key in ema_map else ""
        print(
            f"{title:6s}        : max={max_t:4.1f}C{ema_note} [{max_lbl}] | "
            f"range=[{zcfg.temp_min:.0f}..{zcfg.temp_max:.0f}C] -> PWM={z_pwm:3d} | {detail}"
        )
        if zcfg.enabled and z_pwm > best_pwm:
            best_pwm = z_pwm
            best_zone = key
    print("-" * 76)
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
