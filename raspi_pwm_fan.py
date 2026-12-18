#!/usr/bin/env python3
"""
Raspberry Pi 4B Hardware PWM Stepless Fan Controller.

Uses BCM2711 hardware PWM (/sys/class/pwm) for zero-CPU, jitter-free 25 kHz
(configurable) PWM speed control and optional Linux GPIO character device v2
(/dev/gpiochip*) edge-interrupt tachometer RPM monitoring with zero external
Python dependencies. Features automatic startup hardware readiness inspection
and self-configuration, EMA temperature smoothing, start/stop hysteresis,
kick-start boost pulse, slew-rate smoothing, stall detection, and systemd
sd_notify integration.
"""

from __future__ import annotations

import argparse
import configparser
import ctypes
import errno
import fcntl
import glob
import json
import logging
import os
import re
import shutil
import signal
import socket
import struct
import subprocess
import sys
import time
from collections import deque
from dataclasses import dataclass

DEFAULT_CONFIG_PATH = "/etc/raspi-pwm-fan.conf"
RUNTIME_STATUS_PATH = "/run/raspi-pwm-fan.json"
THERMAL_ZONE_PATH = "/sys/class/thermal/thermal_zone0/temp"
BOOT_CONFIG_CANDIDATES = ("/boot/firmware/config.txt", "/boot/config.txt")

# BCM2711 PWM0 hardware pin mapping:
# gpio_pin -> (dtoverlay_func, pwm_channel, pinctrl_alt, expected_signal)
# GPIO 18 (Pin 12): Alt5 (func=2), PWM0_0 (channel 0)
# GPIO 12 (Pin 32): Alt0 (func=4), PWM0_0 (channel 0)
# GPIO 13 (Pin 33): Alt0 (func=4), PWM0_1 (channel 1)
# GPIO 19 (Pin 35): Alt5 (func=2), PWM0_1 (channel 1)
HW_PWM_PINS: dict[int, tuple[int, int, str, str]] = {
    18: (2, 0, "a5", "PWM0_0"),
    12: (4, 0, "a0", "PWM0_0"),
    13: (4, 1, "a0", "PWM0_1"),
    19: (2, 1, "a5", "PWM0_1"),
}

# Linux GPIO character device ABI v2 (<linux/gpio.h>) definitions
_GPIO_MAX_NAME_SIZE = 32
_GPIO_V2_LINES_MAX = 64
_GPIO_V2_LINE_NUM_ATTRS_MAX = 10

_GPIO_V2_LINE_FLAG_INPUT = 1 << 2
_GPIO_V2_LINE_FLAG_EDGE_FALLING = 1 << 5
_GPIO_V2_LINE_FLAG_BIAS_PULL_UP = 1 << 8
_GPIO_V2_LINE_ATTR_ID_DEBOUNCE = 3
_GPIO_V2_EVENT_SIZE = 48
_GPIO_V2_EVENT_FMT = "<QIIII24x"  # timestamp_ns, id, offset, seqno, line_seqno


class _GpioChipInfo(ctypes.Structure):
    _fields_ = [
        ("name", ctypes.c_char * _GPIO_MAX_NAME_SIZE),
        ("label", ctypes.c_char * _GPIO_MAX_NAME_SIZE),
        ("lines", ctypes.c_uint32),
    ]


class _GpioV2LineAttributeUnion(ctypes.Union):
    _fields_ = [
        ("flags", ctypes.c_uint64),
        ("values", ctypes.c_uint64),
        ("debounce_period_us", ctypes.c_uint32),
    ]


class _GpioV2LineAttribute(ctypes.Structure):
    _anonymous_ = ("u",)
    _fields_ = [
        ("id", ctypes.c_uint32),
        ("padding", ctypes.c_uint32),
        ("u", _GpioV2LineAttributeUnion),
    ]


class _GpioV2LineConfigAttribute(ctypes.Structure):
    _fields_ = [
        ("attr", _GpioV2LineAttribute),
        ("mask", ctypes.c_uint64),
    ]


class _GpioV2LineConfig(ctypes.Structure):
    _fields_ = [
        ("flags", ctypes.c_uint64),
        ("num_attrs", ctypes.c_uint32),
        ("padding", ctypes.c_uint32 * 5),
        ("attrs", _GpioV2LineConfigAttribute * _GPIO_V2_LINE_NUM_ATTRS_MAX),
    ]


class _GpioV2LineRequest(ctypes.Structure):
    _fields_ = [
        ("offsets", ctypes.c_uint32 * _GPIO_V2_LINES_MAX),
        ("consumer", ctypes.c_char * _GPIO_MAX_NAME_SIZE),
        ("config", _GpioV2LineConfig),
        ("num_lines", ctypes.c_uint32),
        ("event_buffer_size", ctypes.c_uint32),
        ("padding", ctypes.c_uint32 * 5),
        ("fd", ctypes.c_int32),
    ]


def _linux_ioctl(direction: int, magic: int, nr: int, size: int) -> int:
    return (direction << 30) | (size << 16) | (magic << 8) | nr


_GPIO_GET_CHIPINFO_IOCTL = _linux_ioctl(2, 0xB4, 0x01, ctypes.sizeof(_GpioChipInfo))
_GPIO_V2_GET_LINE_IOCTL = _linux_ioctl(3, 0xB4, 0x07, ctypes.sizeof(_GpioV2LineRequest))


def _parse_optional_gpio_pin(raw: str) -> int | None:
    val = raw.strip().lower()
    if val in ("", "none", "off", "false", "disabled", "0", "-1"):
        return None
    return int(val)


@dataclass
class FanConfig:
    gpio_pin: int = 18
    tach_gpio_pin: int | None = 17
    tach_pulses_per_rev: int = 2
    tach_debounce_us: int = 250
    frequency_hz: int = 25000
    polarity: str = "normal"
    auto_persist_boot_config: bool = True
    curve: str = "scurve"  # linear | scurve | quadratic
    temp_off: float = 37.0
    temp_start: float = 40.0
    temp_max: float = 75.0
    min_duty: float = 30.0
    max_duty: float = 100.0
    kickstart_duty: float = 70.0
    kickstart_ms: int = 400
    ema_alpha: float = 0.35
    max_step_per_sec: float = 15.0
    sample_interval: float = 1.0
    exit_duty: float = 50.0
    thermal_path: str = THERMAL_ZONE_PATH

    @classmethod
    def load(cls, path: str) -> "FanConfig":
        cfg = cls()
        if not os.path.exists(path):
            return cfg
        parser = configparser.ConfigParser(inline_comment_prefixes=("#", ";"))
        parser.read(path, encoding="utf-8")
        if "fan" not in parser:
            return cfg
        sec = parser["fan"]
        cfg.gpio_pin = sec.getint("gpio_pin", cfg.gpio_pin)
        if "tach_gpio_pin" in sec:
            cfg.tach_gpio_pin = _parse_optional_gpio_pin(sec.get("tach_gpio_pin", ""))
        cfg.tach_pulses_per_rev = sec.getint("tach_pulses_per_rev", cfg.tach_pulses_per_rev)
        cfg.tach_debounce_us = sec.getint("tach_debounce_us", cfg.tach_debounce_us)
        cfg.frequency_hz = sec.getint("frequency_hz", cfg.frequency_hz)
        cfg.polarity = sec.get("polarity", cfg.polarity).strip()
        cfg.auto_persist_boot_config = sec.getboolean(
            "auto_persist_boot_config", cfg.auto_persist_boot_config
        )
        cfg.curve = sec.get("curve", cfg.curve).strip().lower()
        cfg.temp_off = sec.getfloat("temp_off", cfg.temp_off)
        cfg.temp_start = sec.getfloat("temp_start", cfg.temp_start)
        cfg.temp_max = sec.getfloat("temp_max", cfg.temp_max)
        cfg.min_duty = sec.getfloat("min_duty", cfg.min_duty)
        cfg.max_duty = sec.getfloat("max_duty", cfg.max_duty)
        cfg.kickstart_duty = sec.getfloat("kickstart_duty", cfg.kickstart_duty)
        cfg.kickstart_ms = sec.getint("kickstart_ms", cfg.kickstart_ms)
        cfg.ema_alpha = sec.getfloat("ema_alpha", cfg.ema_alpha)
        cfg.max_step_per_sec = sec.getfloat("max_step_per_sec", cfg.max_step_per_sec)
        cfg.sample_interval = sec.getfloat("sample_interval", cfg.sample_interval)
        cfg.exit_duty = sec.getfloat("exit_duty", cfg.exit_duty)
        cfg.thermal_path = sec.get("thermal_path", cfg.thermal_path).strip()
        cfg.validate()
        return cfg

    def validate(self) -> None:
        if self.gpio_pin not in HW_PWM_PINS:
            raise ValueError(
                f"Unsupported hardware PWM GPIO {self.gpio_pin}; "
                f"supported BCM pins: {sorted(HW_PWM_PINS.keys())}"
            )
        if self.tach_gpio_pin is not None:
            if not (1 <= self.tach_gpio_pin <= 57):
                raise ValueError(
                    f"tach_gpio_pin must be in [1, 57] or 'none', got {self.tach_gpio_pin}"
                )
            if self.tach_gpio_pin == self.gpio_pin:
                raise ValueError(
                    f"tach_gpio_pin ({self.tach_gpio_pin}) cannot be the same as PWM gpio_pin"
                )
        if not (1 <= self.tach_pulses_per_rev <= 16):
            raise ValueError(
                f"tach_pulses_per_rev must be in [1, 16], got {self.tach_pulses_per_rev}"
            )
        if not (0 <= self.tach_debounce_us <= 10_000):
            raise ValueError(
                f"tach_debounce_us must be in [0, 10000], got {self.tach_debounce_us}"
            )
        if not (10 <= self.frequency_hz <= 100_000):
            raise ValueError(f"frequency_hz must be in [10, 100000], got {self.frequency_hz}")
        if self.polarity not in ("normal", "inversed"):
            raise ValueError(f"polarity must be 'normal' or 'inversed', got {self.polarity}")
        if self.curve not in ("linear", "scurve", "quadratic"):
            raise ValueError(f"curve must be linear, scurve, or quadratic, got {self.curve}")
        if not (0.0 <= self.temp_off <= self.temp_start < self.temp_max <= 110.0):
            raise ValueError(
                f"Invalid temperature thresholds: temp_off={self.temp_off}, "
                f"temp_start={self.temp_start}, temp_max={self.temp_max}"
            )
        if not (0.0 <= self.min_duty <= self.max_duty <= 100.0):
            raise ValueError(
                f"Invalid duty bounds: min_duty={self.min_duty}, max_duty={self.max_duty}"
            )
        if not (0.0 < self.ema_alpha <= 1.0):
            raise ValueError(f"ema_alpha must be in (0, 1], got {self.ema_alpha}")
        if self.sample_interval <= 0.05:
            raise ValueError("sample_interval must be > 0.05s")


def _read_text(path: str) -> str:
    with open(path, "r", encoding="utf-8") as f:
        return f.read().strip()


def _write_text(path: str, value: str) -> None:
    with open(path, "w", encoding="utf-8") as f:
        f.write(value)


def read_cpu_temp(thermal_path: str = THERMAL_ZONE_PATH) -> float:
    return int(_read_text(thermal_path)) / 1000.0


def find_boot_config_path() -> str | None:
    for candidate in BOOT_CONFIG_CANDIDATES:
        if os.path.isfile(candidate):
            return candidate
    return None


def _parse_overlay_kv(params_str: str) -> dict[str, str]:
    kv: dict[str, str] = {}
    for item in params_str.split(","):
        item = item.strip()
        if "=" in item:
            k, v = item.split("=", 1)
            kv[k.strip()] = v.strip()
    return kv


def ensure_boot_config_ready(gpio_pin: int, alt_func: int, quiet_ready: bool = False) -> None:
    """Check if boot config.txt persists hardware PWM for (gpio_pin, alt_func); fix if needed."""
    boot_cfg = find_boot_config_path()
    if not boot_cfg:
        logging.warning("[SKIP] Boot config.txt not found; skipping persistence check")
        return

    ready_lvl = logging.DEBUG if quiet_ready else logging.INFO
    desired_line = f"dtoverlay=pwm,pin={gpio_pin},func={alt_func}"
    with open(boot_cfg, "r", encoding="utf-8") as f:
        lines = f.readlines()

    section = "[all]"
    existing_pwm_line_idx: int | None = None

    for idx, raw_line in enumerate(lines):
        stripped = raw_line.split("#", 1)[0].strip()
        if not stripped:
            continue
        if stripped.startswith("[") and stripped.endswith("]"):
            section = stripped.lower()
            continue
        if section not in ("[all]", "[pi4]"):
            continue

        m = re.match(r"^dtoverlay\s*=\s*(pwm(?:-2chan)?)(?:,(.*))?$", stripped)
        if not m:
            continue
        ov_name = m.group(1)
        kv = _parse_overlay_kv(m.group(2) or "")
        if ov_name == "pwm":
            pin = int(kv.get("pin", "18"))
            func = int(kv.get("func", "2"))
            if pin == gpio_pin and func == alt_func:
                logging.log(ready_lvl, "[READY] Boot config (%s): %s", boot_cfg, stripped)
                return
            existing_pwm_line_idx = idx
        elif ov_name == "pwm-2chan":
            pin1 = int(kv.get("pin", "18"))
            func1 = int(kv.get("func", "2"))
            pin2 = int(kv.get("pin2", "19"))
            func2 = int(kv.get("func2", "2"))
            if (pin1 == gpio_pin and func1 == alt_func) or (pin2 == gpio_pin and func2 == alt_func):
                logging.log(ready_lvl, "[READY] Boot config (%s): %s", boot_cfg, stripped)
                return

    if os.geteuid() != 0:
        logging.warning(
            "[WARN] Boot config (%s) missing '%s' (run as root to auto-update)",
            boot_cfg,
            desired_line,
        )
        return

    bak_path = f"{boot_cfg}.raspi-pwm-fan.bak"
    if not os.path.exists(bak_path):
        shutil.copy2(boot_cfg, bak_path)

    if existing_pwm_line_idx is not None:
        old = lines[existing_pwm_line_idx].strip()
        lines[existing_pwm_line_idx] = f"{desired_line}\n"
        logging.info(
            "[AUTO-CONFIG] Updated %s: '%s' -> '%s'",
            boot_cfg,
            old,
            desired_line,
        )
    else:
        if lines and not lines[-1].endswith("\n"):
            lines[-1] += "\n"
        # Ensure we are in [all] section if the file ended under another board filter
        if section != "[all]":
            lines.append("\n[all]\n")
        lines.append(f"# Hardware PWM0 on BCM GPIO {gpio_pin} (managed by raspi-pwm-fan)\n")
        lines.append(f"{desired_line}\n")
        logging.info("[AUTO-CONFIG] Appended '%s' to %s", desired_line, boot_cfg)

    st_mode = os.stat(boot_cfg).st_mode
    tmp_path = f"{boot_cfg}.tmp.{os.getpid()}"
    with open(tmp_path, "w", encoding="utf-8") as f:
        f.writelines(lines)
    os.chmod(tmp_path, st_mode)
    os.replace(tmp_path, boot_cfg)


def get_gpio_pinmux_state(gpio_pin: int) -> str | None:
    pinctrl_bin = shutil.which("pinctrl")
    if not pinctrl_bin:
        return None
    res = subprocess.run(
        [pinctrl_bin, "get", str(gpio_pin)],
        capture_output=True,
        text=True,
        check=False,
    )
    if res.returncode != 0:
        return None
    return res.stdout.strip()


class HardwarePWM:
    """Sysfs driver wrapper for BCM2711 PWM0 controller (fe20c000.pwm) with full self-check."""

    def __init__(
        self,
        gpio_pin: int,
        frequency_hz: int,
        polarity: str = "normal",
        persist_boot: bool = True,
        quiet_ready: bool = False,
    ) -> None:
        if gpio_pin not in HW_PWM_PINS:
            raise ValueError(f"GPIO {gpio_pin} does not support BCM2711 hardware PWM0")
        self.gpio_pin = gpio_pin
        self.alt_func, self.channel, self.pinctrl_alt, self.expected_signal = HW_PWM_PINS[gpio_pin]
        self.frequency_hz = frequency_hz
        self.period_ns = round(1_000_000_000 / frequency_hz)
        self.polarity = polarity
        self._ready_lvl = logging.DEBUG if quiet_ready else logging.INFO

        if persist_boot:
            ensure_boot_config_ready(self.gpio_pin, self.alt_func, quiet_ready=quiet_ready)

        self._ensure_kernel_module()
        self.chip_dir = self._ensure_pwm_chip()
        self._ensure_gpio_pinmux()
        self.pwm_dir = os.path.join(self.chip_dir, f"pwm{self.channel}")
        self._export_and_configure()

    @staticmethod
    def find_pwm0_chip() -> str | None:
        chips = sorted(glob.glob("/sys/class/pwm/pwmchip*"))
        for chip in chips:
            real = os.path.realpath(chip)
            # Match BCM2711 PWM0 (fe20c000.pwm / 7e20c000.pwm), avoiding audio PWM1 (fe20c800.pwm)
            if "20c000.pwm" in real:
                return chip
        for chip in chips:
            real = os.path.realpath(chip)
            if "20c800.pwm" not in real:
                return chip
        return None

    def _ensure_kernel_module(self) -> None:
        if os.path.isdir("/sys/module/pwm_bcm2835"):
            logging.log(self._ready_lvl, "[READY] Kernel module: pwm_bcm2835 loaded")
            return
        modprobe_bin = shutil.which("modprobe")
        if modprobe_bin and os.geteuid() == 0:
            res = subprocess.run(
                [modprobe_bin, "pwm-bcm2835"],
                capture_output=True,
                text=True,
                check=False,
            )
            if res.returncode == 0 and os.path.isdir("/sys/module/pwm_bcm2835"):
                logging.info("[AUTO-CONFIG] Loaded kernel module pwm-bcm2835")

    def _ensure_pwm_chip(self) -> str:
        chip = self.find_pwm0_chip()
        if chip is not None:
            logging.log(self._ready_lvl, "[READY] PWM0 controller: %s (%s)", chip, os.path.realpath(chip))
            return chip

        dtoverlay_bin = shutil.which("dtoverlay")
        if dtoverlay_bin:
            logging.info(
                "[AUTO-CONFIG] PWM0 chip missing; applying dtoverlay pwm pin=%d func=%d",
                self.gpio_pin,
                self.alt_func,
            )
            subprocess.run(
                [
                    dtoverlay_bin,
                    "pwm",
                    f"pin={self.gpio_pin}",
                    f"func={self.alt_func}",
                ],
                check=True,
            )
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                chip = self.find_pwm0_chip()
                if chip is not None:
                    logging.info("[READY] PWM0 controller activated: %s", chip)
                    return chip
                time.sleep(0.05)

        raise RuntimeError(
            "PWM0 sysfs node not found under /sys/class/pwm. "
            f"Ensure 'dtoverlay=pwm,pin={self.gpio_pin},func={self.alt_func}' is enabled."
        )

    def _ensure_gpio_pinmux(self) -> None:
        state = get_gpio_pinmux_state(self.gpio_pin)
        if state is None:
            return
        if self.expected_signal in state or f" {self.pinctrl_alt} " in state:
            logging.log(self._ready_lvl, "[READY] GPIO%d pinmux: %s", self.gpio_pin, state)
            return

        pinctrl_bin = shutil.which("pinctrl")
        if pinctrl_bin and os.geteuid() == 0:
            logging.info(
                "[AUTO-CONFIG] GPIO%d pinmux is '%s' (expected %s/%s); switching to %s",
                self.gpio_pin,
                state,
                self.pinctrl_alt,
                self.expected_signal,
                self.pinctrl_alt,
            )
            subprocess.run(
                [pinctrl_bin, "set", str(self.gpio_pin), self.pinctrl_alt],
                check=True,
            )
            new_state = get_gpio_pinmux_state(self.gpio_pin) or ""
            if self.expected_signal not in new_state and f" {self.pinctrl_alt} " not in new_state:
                raise RuntimeError(
                    f"Failed to switch GPIO{self.gpio_pin} to {self.expected_signal}; state: {new_state}"
                )
            logging.info("[READY] GPIO%d pinmux configured: %s", self.gpio_pin, new_state)

    def _export_and_configure(self) -> None:
        exported_now = False
        if not os.path.isdir(self.pwm_dir):
            try:
                _write_text(os.path.join(self.chip_dir, "export"), str(self.channel))
            except OSError as exc:
                raise RuntimeError(
                    f"Failed to export {self.pwm_dir} ({exc}). Check if another kernel fan overlay "
                    "(e.g. pwm-fan) is occupying the PWM channel."
                ) from exc
            exported_now = True
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                if os.path.exists(os.path.join(self.pwm_dir, "period")):
                    break
                time.sleep(0.02)

        period_path = os.path.join(self.pwm_dir, "period")
        duty_path = os.path.join(self.pwm_dir, "duty_cycle")
        pol_path = os.path.join(self.pwm_dir, "polarity")
        enable_path = os.path.join(self.pwm_dir, "enable")

        cur_period = int(_read_text(period_path) or "0")
        cur_duty = int(_read_text(duty_path) or "0")
        cur_pol = _read_text(pol_path)
        cur_enable = _read_text(enable_path)

        changed_attrs: list[str] = []
        if exported_now:
            changed_attrs.append(f"exported pwm{self.channel}")

        # In Linux PWM sysfs, duty_cycle must never exceed period
        if cur_period != self.period_ns:
            if cur_duty > self.period_ns:
                _write_text(duty_path, "0")
            _write_text(period_path, str(self.period_ns))
            changed_attrs.append(f"period={self.period_ns}ns ({self.frequency_hz}Hz)")

        # Polarity can only be modified while disabled
        if cur_pol != self.polarity:
            if _read_text(enable_path) == "1":
                _write_text(enable_path, "0")
            _write_text(pol_path, self.polarity)
            changed_attrs.append(f"polarity={self.polarity}")

        if _read_text(enable_path) != "1":
            _write_text(enable_path, "1")
            if cur_enable != "1":
                changed_attrs.append("enable=1")

        if changed_attrs:
            logging.info("[AUTO-CONFIG] Sysfs %s: %s", self.pwm_dir, ", ".join(changed_attrs))
        else:
            logging.log(
                self._ready_lvl,
                "[READY] Sysfs %s: period=%dns (%dHz), polarity=%s, enable=1",
                self.pwm_dir,
                self.period_ns,
                self.frequency_hz,
                self.polarity,
            )

    def set_duty(self, duty_percent: float) -> float:
        clamped = max(0.0, min(100.0, duty_percent))
        duty_ns = round(self.period_ns * (clamped / 100.0))
        # Keep enable=1 even at 0% so GPIO18 is actively driven LOW (4-wire PWM fans pull up when floating!)
        _write_text(os.path.join(self.pwm_dir, "duty_cycle"), str(duty_ns))
        if _read_text(os.path.join(self.pwm_dir, "enable")) != "1":
            _write_text(os.path.join(self.pwm_dir, "enable"), "1")
        return clamped


class GpioTachometer:
    """Zero-dependency Linux GPIO v2 character device tachometer reader (hardware edge interrupts)."""

    WINDOW_NS = 1_200_000_000  # 1.2s sliding timestamp window
    STALL_TIMEOUT_NS = 1_500_000_000  # 1.5s without falling edges => 0 RPM

    def __init__(
        self,
        gpio_pin: int,
        pulses_per_rev: int = 2,
        debounce_us: int = 250,
        quiet_ready: bool = False,
    ) -> None:
        self.gpio_pin = gpio_pin
        self.pulses_per_rev = pulses_per_rev
        self.debounce_us = debounce_us
        self.min_edge_interval_ns = max(debounce_us, 100) * 1000
        self.chip_path, self.chip_label = self.find_soc_gpiochip(gpio_pin)
        self.line_fd: int | None = None
        self._kernel_debounce: bool = False
        self._samples: deque[tuple[int, int]] = deque()
        self._sw_seq: int = 0
        self.has_seen_pulses: bool = False

        self._open_line()
        ready_lvl = logging.DEBUG if quiet_ready else logging.INFO
        logging.log(
            ready_lvl,
            "[READY] Tachometer input: %s (%s) GPIO%d (3.3V pull-up, %d pulses/rev, debounce=%dus)",
            self.chip_path,
            self.chip_label,
            self.gpio_pin,
            self.pulses_per_rev,
            self.debounce_us,
        )

    @staticmethod
    def find_soc_gpiochip(gpio_pin: int) -> tuple[str, str]:
        candidates: list[tuple[str, str, int]] = []
        perm_err: PermissionError | None = None
        for path in sorted(glob.glob("/dev/gpiochip*")):
            try:
                fd = os.open(path, os.O_RDONLY | os.O_CLOEXEC)
            except PermissionError as exc:
                perm_err = exc
                continue
            except OSError:
                continue
            try:
                info = _GpioChipInfo()
                fcntl.ioctl(fd, _GPIO_GET_CHIPINFO_IOCTL, info)
                label = info.label.decode("utf-8", errors="replace").rstrip("\x00")
                lines = int(info.lines)
                if lines > gpio_pin:
                    candidates.append((path, label, lines))
            except OSError:
                pass
            finally:
                os.close(fd)

        for path, label, _ in candidates:
            if any(k in label for k in ("pinctrl-bcm2711", "pinctrl-bcm2835", "pinctrl-rp1")):
                return path, label
        for path, label, _ in candidates:
            if "exp-gpio" not in label:
                return path, label
        if candidates:
            return candidates[0][0], candidates[0][1]
        if perm_err is not None:
            raise perm_err
        raise RuntimeError(f"No /dev/gpiochip* device found for BCM GPIO {gpio_pin}")

    def _build_request(self, with_debounce: bool) -> _GpioV2LineRequest:
        req = _GpioV2LineRequest()
        req.offsets[0] = self.gpio_pin
        req.consumer = b"raspi-pwm-fan"
        req.num_lines = 1
        req.event_buffer_size = 512
        req.config.flags = (
            _GPIO_V2_LINE_FLAG_INPUT
            | _GPIO_V2_LINE_FLAG_EDGE_FALLING
            | _GPIO_V2_LINE_FLAG_BIAS_PULL_UP
        )
        if with_debounce and self.debounce_us > 0:
            req.config.num_attrs = 1
            req.config.attrs[0].attr.id = _GPIO_V2_LINE_ATTR_ID_DEBOUNCE
            req.config.attrs[0].attr.debounce_period_us = self.debounce_us
            req.config.attrs[0].mask = 1
        else:
            req.config.num_attrs = 0
        return req

    def _open_line(self) -> None:
        chip_fd = os.open(self.chip_path, os.O_RDONLY | os.O_CLOEXEC)
        try:
            req = self._build_request(with_debounce=self.debounce_us > 0)
            try:
                fcntl.ioctl(chip_fd, _GPIO_V2_GET_LINE_IOCTL, req)
                self._kernel_debounce = self.debounce_us > 0
            except OSError as exc:
                if self.debounce_us > 0 and exc.errno in (errno.EINVAL, errno.ENOTSUP):
                    req = self._build_request(with_debounce=False)
                    fcntl.ioctl(chip_fd, _GPIO_V2_GET_LINE_IOCTL, req)
                    self._kernel_debounce = False
                else:
                    raise
        finally:
            os.close(chip_fd)

        if req.fd < 0:
            raise RuntimeError(f"GPIO_V2_GET_LINE_IOCTL returned invalid fd {req.fd}")
        os.set_blocking(req.fd, False)
        self.line_fd = req.fd

    def drain(self) -> None:
        if self.line_fd is None:
            return
        while True:
            try:
                buf = os.read(self.line_fd, _GPIO_V2_EVENT_SIZE * 256)
            except BlockingIOError:
                break
            except OSError:
                break
            if not buf:
                break
            limit = (len(buf) // _GPIO_V2_EVENT_SIZE) * _GPIO_V2_EVENT_SIZE
            for off in range(0, limit, _GPIO_V2_EVENT_SIZE):
                ts_ns, _ev_id, _line_off, _seq, line_seq = struct.unpack_from(
                    _GPIO_V2_EVENT_FMT, buf, off
                )
                if self._kernel_debounce:
                    self._samples.append((ts_ns, int(line_seq)))
                else:
                    if self._samples and (ts_ns - self._samples[-1][0]) < self.min_edge_interval_ns:
                        continue
                    self._sw_seq += 1
                    self._samples.append((ts_ns, self._sw_seq))

        # Bound memory while preserving at least 2 recent samples for very low RPM
        if len(self._samples) > 2:
            cutoff = self._samples[-1][0] - self.WINDOW_NS
            while len(self._samples) > 2 and self._samples[0][0] < cutoff:
                self._samples.popleft()

    def reset_samples(self) -> None:
        self.drain()
        self._samples.clear()

    def read_rpm(self) -> int:
        self.drain()
        if len(self._samples) < 2:
            return 0
        now_ns = time.monotonic_ns()
        last_ts, last_seq = self._samples[-1]
        if (now_ns - last_ts) > self.STALL_TIMEOUT_NS:
            self._samples.clear()
            return 0

        cutoff = last_ts - self.WINDOW_NS
        while len(self._samples) > 2 and self._samples[0][0] < cutoff:
            self._samples.popleft()

        first_ts, first_seq = self._samples[0]
        if (now_ns - first_ts) > (self.STALL_TIMEOUT_NS * 2):
            return 0
        dt_ns = last_ts - first_ts
        intervals = last_seq - first_seq
        if dt_ns <= 0 or intervals <= 0:
            return 0

        freq_hz = intervals / (dt_ns / 1_000_000_000.0)
        rpm = round((freq_hz * 60.0) / self.pulses_per_rev)
        if rpm > 0:
            self.has_seen_pulses = True
        return rpm

    def sample_live_rpm(self, max_wait_sec: float = 0.75) -> int:
        """Actively sample falling edges for up to max_wait_sec to measure live standalone RPM."""
        self.reset_samples()
        start = time.monotonic()
        deadline = start + max_wait_sec
        while True:
            now = time.monotonic()
            if now >= deadline:
                break
            time.sleep(min(0.05, max(0.01, deadline - now)))
            self.drain()
            elapsed = time.monotonic() - start
            # Fast exit when plenty of edges have arrived (>= 8 intervals over >= 0.35s)
            if len(self._samples) >= 9 and elapsed >= 0.35:
                if (self._samples[-1][0] - self._samples[0][0]) >= 300_000_000:
                    break
            # Fast exit when rotor is stopped (0 edges after 0.45s)
            if len(self._samples) == 0 and elapsed >= 0.45:
                return 0
        return self.read_rpm()

    def close(self) -> None:
        if self.line_fd is not None:
            try:
                os.close(self.line_fd)
            except OSError:
                pass
            self.line_fd = None


def open_tachometer_optional(cfg: FanConfig, quiet_ready: bool = False) -> GpioTachometer | None:
    if cfg.tach_gpio_pin is None:
        return None
    try:
        return GpioTachometer(
            cfg.tach_gpio_pin,
            pulses_per_rev=cfg.tach_pulses_per_rev,
            debounce_us=cfg.tach_debounce_us,
            quiet_ready=quiet_ready,
        )
    except Exception as exc:
        logging.warning(
            "[WARN] Tachometer on BCM GPIO %d unavailable (%s); continuing without RPM telemetry",
            cfg.tach_gpio_pin,
            exc,
        )
        return None


def ensure_environment_ready(cfg: FanConfig, quiet_ready: bool = False) -> HardwarePWM:
    """Validate thermal sensor + prepare all hardware PWM prerequisites."""
    if not os.path.isfile(cfg.thermal_path):
        raise RuntimeError(f"CPU thermal sensor not found at {cfg.thermal_path}")
    temp_c = read_cpu_temp(cfg.thermal_path)
    if not (-20.0 <= temp_c <= 125.0):
        raise RuntimeError(f"Abnormal CPU temperature reading from {cfg.thermal_path}: {temp_c}C")
    logging.log(
        logging.DEBUG if quiet_ready else logging.INFO,
        "[READY] Thermal sensor (%s): %.2fC",
        cfg.thermal_path,
        temp_c,
    )

    return HardwarePWM(
        cfg.gpio_pin,
        cfg.frequency_hz,
        cfg.polarity,
        persist_boot=cfg.auto_persist_boot_config,
        quiet_ready=quiet_ready,
    )


class SteplessController:
    """Maps temperature to PWM duty cycle with hysteresis, smooth curve, slew limit, and RPM check."""

    STALL_ALARM_SEC = 5.0

    def __init__(
        self,
        cfg: FanConfig,
        pwm: HardwarePWM,
        tach: GpioTachometer | None = None,
    ) -> None:
        self.cfg = cfg
        self.pwm = pwm
        self.tach = tach
        self.ema_temp: float | None = None
        self.spinning: bool = False
        self.applied_duty: float = 0.0
        self.start_ts: float = time.time()
        self._stall_sec: float = 0.0
        self.stalled: bool = False
        self._logged_tach_lock: bool = False

    def _shape_curve(self, ratio: float) -> float:
        x = max(0.0, min(1.0, ratio))
        if self.cfg.curve == "quadratic":
            return x * x
        if self.cfg.curve == "scurve":
            return x * x * (3.0 - 2.0 * x)
        return x

    def compute_target_duty(self, temp_c: float) -> float:
        if not self.spinning:
            if temp_c < self.cfg.temp_start:
                return 0.0
            self.spinning = True
            logging.info(
                "CPU %.1fC >= start threshold %.1fC -> starting fan",
                temp_c,
                self.cfg.temp_start,
            )
        else:
            if temp_c <= self.cfg.temp_off:
                self.spinning = False
                logging.info(
                    "CPU %.1fC <= stop threshold %.1fC -> stopping fan (0%%)",
                    temp_c,
                    self.cfg.temp_off,
                )
                return 0.0

        if temp_c <= self.cfg.temp_start:
            return self.cfg.min_duty
        if temp_c >= self.cfg.temp_max:
            return self.cfg.max_duty

        ratio = (temp_c - self.cfg.temp_start) / (self.cfg.temp_max - self.cfg.temp_start)
        shaped = self._shape_curve(ratio)
        return self.cfg.min_duty + shaped * (self.cfg.max_duty - self.cfg.min_duty)

    def step(self, dt: float) -> dict[str, float | int | bool | str | None]:
        raw_temp = read_cpu_temp(self.cfg.thermal_path)
        if self.ema_temp is None:
            self.ema_temp = raw_temp
        else:
            a = self.cfg.ema_alpha
            self.ema_temp = a * raw_temp + (1.0 - a) * self.ema_temp

        was_stopped = self.applied_duty <= 0.01
        target = self.compute_target_duty(self.ema_temp)

        # Kick-start boost from dead stop to overcome static rotor friction
        if was_stopped and target > 0.0:
            if self.cfg.kickstart_ms > 0 and target < self.cfg.kickstart_duty:
                self.pwm.set_duty(self.cfg.kickstart_duty)
                time.sleep(self.cfg.kickstart_ms / 1000.0)
                if self.tach is not None:
                    self.tach.drain()
            next_duty = target
        elif target == 0.0 or self.ema_temp >= self.cfg.temp_max:
            next_duty = target
        else:
            max_delta = self.cfg.max_step_per_sec * max(0.1, dt)
            delta = target - self.applied_duty
            if abs(delta) > max_delta:
                next_duty = self.applied_duty + (max_delta if delta > 0 else -max_delta)
            else:
                next_duty = target

        self.applied_duty = self.pwm.set_duty(next_duty)
        rpm: int | None = self.tach.read_rpm() if self.tach is not None else None
        tach_active = bool(self.tach is not None and self.tach.has_seen_pulses)

        if tach_active and not self._logged_tach_lock and rpm is not None and rpm > 0:
            self._logged_tach_lock = True
            logging.info(
                "Tachometer active on BCM GPIO %d: %d RPM (PWM duty=%.1f%%)",
                self.cfg.tach_gpio_pin,
                rpm,
                self.applied_duty,
            )

        if tach_active and self.spinning and self.applied_duty >= self.cfg.min_duty and rpm == 0:
            self._stall_sec += dt
            if self._stall_sec >= self.STALL_ALARM_SEC and not self.stalled:
                self.stalled = True
                logging.warning(
                    "Fan stall detected on GPIO%d: PWM duty=%.1f%% but tachometer reads 0 RPM!",
                    self.cfg.tach_gpio_pin,
                    self.applied_duty,
                )
        else:
            if self.stalled and rpm is not None and rpm > 0:
                logging.info(
                    "Fan rotation recovered on GPIO%d: %d RPM (PWM duty=%.1f%%)",
                    self.cfg.tach_gpio_pin,
                    rpm,
                    self.applied_duty,
                )
            self._stall_sec = 0.0
            self.stalled = False

        status: dict[str, float | int | bool | str | None] = {
            "pid": os.getpid(),
            "timestamp": round(time.time(), 2),
            "uptime_sec": round(time.time() - self.start_ts, 1),
            "raw_temp_c": round(raw_temp, 2),
            "ema_temp_c": round(self.ema_temp, 2),
            "target_duty_pct": round(target, 2),
            "applied_duty_pct": round(self.applied_duty, 2),
            "spinning": self.spinning,
            "rpm": rpm,
            "tach_gpio_pin": self.cfg.tach_gpio_pin,
            "tach_active": tach_active,
            "stalled": self.stalled,
            "gpio_pin": self.cfg.gpio_pin,
            "frequency_hz": self.cfg.frequency_hz,
            "curve": self.cfg.curve,
            "pwm_dir": self.pwm.pwm_dir,
        }
        self._write_runtime_status(status)
        return status

    @staticmethod
    def _write_runtime_status(status: dict) -> None:
        tmp_path = f"{RUNTIME_STATUS_PATH}.tmp"
        try:
            with open(tmp_path, "w", encoding="utf-8") as f:
                json.dump(status, f, indent=2)
            os.chmod(tmp_path, 0o644)
            os.replace(tmp_path, RUNTIME_STATUS_PATH)
        except OSError:
            pass


def _remove_runtime_status() -> None:
    for path in (RUNTIME_STATUS_PATH, f"{RUNTIME_STATUS_PATH}.tmp"):
        try:
            os.remove(path)
        except OSError:
            pass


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


def _load_active_daemon_status(cfg: FanConfig) -> tuple[dict | None, float]:
    if not os.path.exists(RUNTIME_STATUS_PATH):
        return None, 1e9
    try:
        with open(RUNTIME_STATUS_PATH, "r", encoding="utf-8") as f:
            rt = json.load(f)
        age = time.time() - float(rt.get("timestamp", 0))
        pid = int(rt.get("pid", 0))
    except Exception:
        return None, 1e9
    max_age = max(5.0, cfg.sample_interval * 3.0)
    if pid > 0 and not _is_pid_alive(pid):
        return None, age
    if age >= max_age:
        return None, age
    return rt, age


def _measure_standalone_rpm(
    cfg: FanConfig,
    config_path: str,
    allow_sudo_fallback: bool = True,
) -> int | None:
    if cfg.tach_gpio_pin is None:
        return None
    try:
        tach = GpioTachometer(
            cfg.tach_gpio_pin,
            pulses_per_rev=cfg.tach_pulses_per_rev,
            debounce_us=cfg.tach_debounce_us,
            quiet_ready=True,
        )
        try:
            return tach.sample_live_rpm()
        finally:
            tach.close()
    except PermissionError:
        if not allow_sudo_fallback or os.geteuid() == 0:
            return None
        sudo_bin = shutil.which("sudo")
        if not sudo_bin:
            return None
        res = subprocess.run(
            [
                sudo_bin,
                "-n",
                sys.executable,
                os.path.abspath(__file__),
                "-c",
                config_path,
                "rpm",
                "--raw",
                "--no-sudo",
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        if res.returncode == 0 and res.stdout.strip().isdigit():
            return int(res.stdout.strip())
        return None
    except Exception:
        return None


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


def format_systemd_status(st: dict[str, float | int | bool | str | None], cfg: FanConfig) -> str:
    raw_t = float(st["raw_temp_c"] or 0.0)
    ema_t = float(st["ema_temp_c"] or 0.0)
    applied = float(st["applied_duty_pct"] or 0.0)
    target = float(st["target_duty_pct"] or 0.0)
    spinning = bool(st["spinning"])
    rpm = st.get("rpm")
    tach_active = bool(st.get("tach_active"))
    stalled = bool(st.get("stalled"))
    freq_str = (
        f"{cfg.frequency_hz // 1000}kHz"
        if cfg.frequency_hz >= 1000 and cfg.frequency_hz % 1000 == 0
        else f"{cfg.frequency_hz}Hz"
    )

    rpm_suffix = ""
    if isinstance(rpm, int):
        if stalled:
            rpm_suffix = " (0 RPM STALL!)"
        elif rpm > 0:
            rpm_suffix = f" ({rpm} RPM)"
        elif tach_active:
            rpm_suffix = " (0 RPM)"

    if not spinning or applied <= 0.01:
        if isinstance(rpm, int) and rpm > 0:
            fan_str = f"idle 0% ({rpm} RPM coasting, start >={cfg.temp_start:.0f}C)"
        elif tach_active:
            fan_str = f"idle 0% (0 RPM, start >={cfg.temp_start:.0f}C)"
        else:
            fan_str = f"idle 0% (start >={cfg.temp_start:.0f}C)"
    elif abs(target - applied) >= 0.5:
        fan_str = f"{applied:.1f}% -> {target:.1f}%{rpm_suffix}"
    else:
        fan_str = f"{applied:.1f}%{rpm_suffix}"

    return (
        f"CPU {raw_t:.1f}C (avg {ema_t:.1f}C) | Fan {fan_str} | "
        f"GPIO{cfg.gpio_pin} {freq_str} ({cfg.curve} {cfg.temp_off:.0f}/{cfg.temp_start:.0f}-{cfg.temp_max:.0f}C)"
    )


def cmd_prepare(args: argparse.Namespace) -> int:
    cfg = FanConfig.load(args.config)
    logging.info("Checking hardware PWM prerequisites for BCM GPIO %d...", cfg.gpio_pin)
    ensure_environment_ready(cfg)
    tach = open_tachometer_optional(cfg, quiet_ready=False)
    if tach is not None:
        tach.close()
    logging.info("All hardware PWM prerequisites are ready.")
    return 0


def cmd_run(args: argparse.Namespace) -> int:
    cfg = FanConfig.load(args.config)
    notifier = SystemdNotifier()
    notifier.set_status(f"Preparing hardware PWM on GPIO{cfg.gpio_pin}...")
    pwm = ensure_environment_ready(cfg, quiet_ready=True)
    tach = open_tachometer_optional(cfg, quiet_ready=True)
    ctrl = SteplessController(cfg, pwm, tach=tach)

    running = True

    def handle_signal(signum: int, _frame: object) -> None:
        nonlocal running
        logging.info("Received signal %d, shutting down controller...", signum)
        running = False

    signal.signal(signal.SIGTERM, handle_signal)
    signal.signal(signal.SIGINT, handle_signal)

    tach_desc = f"GPIO{cfg.tach_gpio_pin}" if tach is not None else "disabled"
    logging.info(
        "Started raspi-pwm-fan on BCM GPIO %d (%s, %d Hz, tach=%s, curve=%s, "
        "off=%.1fC, start=%.1fC, max=%.1fC, duty=%.0f%%..%.0f%%)",
        cfg.gpio_pin,
        pwm.pwm_dir,
        cfg.frequency_hz,
        tach_desc,
        cfg.curve,
        cfg.temp_off,
        cfg.temp_start,
        cfg.temp_max,
        cfg.min_duty,
        cfg.max_duty,
    )

    last_ts = time.monotonic()
    last_logged_duty = -999.0
    first_cycle = True
    try:
        while running:
            now = time.monotonic()
            dt = max(0.05, now - last_ts)
            last_ts = now

            st = ctrl.step(dt)
            notifier.set_status(format_systemd_status(st, cfg), ready=first_cycle)
            first_cycle = False

            applied = float(st["applied_duty_pct"] or 0.0)
            if abs(applied - last_logged_duty) >= 5.0:
                rpm_val = st.get("rpm")
                if isinstance(rpm_val, int) and (rpm_val > 0 or bool(st.get("tach_active"))):
                    logging.info(
                        "Temp=%.1fC (EMA=%.1fC) -> PWM duty=%.1f%% (%d RPM)",
                        st["raw_temp_c"],
                        st["ema_temp_c"],
                        applied,
                        rpm_val,
                    )
                else:
                    logging.info(
                        "Temp=%.1fC (EMA=%.1fC) -> PWM duty=%.1f%%",
                        st["raw_temp_c"],
                        st["ema_temp_c"],
                        applied,
                    )
                last_logged_duty = applied

            # Responsive sleep in small increments so SIGTERM exits promptly and tach FIFO stays drained
            deadline = time.monotonic() + cfg.sample_interval
            while running and time.monotonic() < deadline:
                time.sleep(min(0.2, max(0.01, deadline - time.monotonic())))
                if tach is not None:
                    tach.drain()
    except Exception as exc:
        logging.exception("Unhandled error in control loop; engaging 100%% fail-safe speed!")
        notifier.set_status(f"Fail-safe 100% ({type(exc).__name__}: {exc})")
        notifier.close()
        if tach is not None:
            tach.close()
        _remove_runtime_status()
        try:
            pwm.set_duty(100.0)
        except Exception:
            pass
        return 1

    logging.info("Applying safe exit duty cycle: %.1f%%", cfg.exit_duty)
    pwm.set_duty(cfg.exit_duty)
    if tach is not None:
        tach.close()
    _remove_runtime_status()
    notifier.set_status(f"Stopping, fallback duty set to {cfg.exit_duty:.1f}%", stopping=True)
    notifier.close()
    return 0


def cmd_status(args: argparse.Namespace) -> int:
    cfg = FanConfig.load(args.config)
    temp_c = read_cpu_temp(cfg.thermal_path)
    chip = HardwarePWM.find_pwm0_chip()
    alt_func, channel, _, expected_sig = HW_PWM_PINS[cfg.gpio_pin]
    boot_cfg = find_boot_config_path()
    pinmux = get_gpio_pinmux_state(cfg.gpio_pin)
    rt, rt_age = _load_active_daemon_status(cfg)

    print(f"CPU Temperature : {temp_c:.2f} C")
    print(f"Configured GPIO : BCM GPIO {cfg.gpio_pin} (PWM channel {channel}, {cfg.frequency_hz} Hz)")
    if pinmux:
        mux_ok = "READY" if expected_sig in pinmux else "MISMATCH"
        print(f"GPIO Pinmux     : [{mux_ok}] {pinmux}")
    if boot_cfg:
        print(f"Boot Config     : {boot_cfg} (expected dtoverlay=pwm,pin={cfg.gpio_pin},func={alt_func})")
    print(
        f"Thermal Curve   : {cfg.curve} | off<={cfg.temp_off}C, "
        f"start>={cfg.temp_start}C ({cfg.min_duty}%), max>={cfg.temp_max}C ({cfg.max_duty}%)"
    )

    if chip:
        pwm_dir = os.path.join(chip, f"pwm{channel}")
        print(f"Sysfs PWM Chip  : {chip} -> {os.path.realpath(chip)}")
        if os.path.isdir(pwm_dir):
            period = int(_read_text(os.path.join(pwm_dir, "period")) or "0")
            duty = int(_read_text(os.path.join(pwm_dir, "duty_cycle")) or "0")
            enable = _read_text(os.path.join(pwm_dir, "enable"))
            pol = _read_text(os.path.join(pwm_dir, "polarity"))
            freq = (1_000_000_000 / period) if period > 0 else 0.0
            pct = (duty / period * 100.0) if period > 0 else 0.0
            print(
                f"Hardware State  : enable={enable}, polarity={pol}, "
                f"freq={freq:.0f} Hz, duty={pct:.2f}% ({duty}/{period} ns)"
            )
        else:
            print(f"Hardware State  : pwm{channel} not exported yet")
    else:
        print("Sysfs PWM Chip  : NOT LOADED")

    if cfg.tach_gpio_pin is None:
        print("Tachometer      : disabled")
    elif rt is not None and rt.get("tach_gpio_pin") == cfg.tach_gpio_pin and rt.get("rpm") is not None:
        rpm_val = int(rt["rpm"])
        if rt.get("stalled"):
            tach_note = "STALL DETECTED"
        elif rpm_val > 0:
            tach_note = "active"
        elif rt.get("tach_active"):
            tach_note = "stopped"
        else:
            tach_note = "no pulses detected"
        print(
            f"Tachometer      : BCM GPIO {cfg.tach_gpio_pin} | {rpm_val} RPM "
            f"({tach_note}, {cfg.tach_pulses_per_rev} pulses/rev)"
        )
    else:
        sampled_rpm = _measure_standalone_rpm(cfg, args.config)
        if sampled_rpm is not None:
            print(
                f"Tachometer      : BCM GPIO {cfg.tach_gpio_pin} | {sampled_rpm} RPM "
                f"(live sample, {cfg.tach_pulses_per_rev} pulses/rev)"
            )
        else:
            print(
                f"Tachometer      : BCM GPIO {cfg.tach_gpio_pin} "
                f"({cfg.tach_pulses_per_rev} pulses/rev; run with sudo or re-login for gpio/dialout group)"
            )

    if rt is not None:
        pid_str = f" (PID {rt.get('pid')})" if rt.get("pid") else ""
        rpm_field = f", rpm={rt.get('rpm')} RPM" if rt.get("rpm") is not None else ""
        print(
            f"Daemon Status   : active{pid_str} | EMA={rt.get('ema_temp_c')}C, "
            f"target={rt.get('target_duty_pct')}%, applied={rt.get('applied_duty_pct')}%"
            f"{rpm_field}, spinning={rt.get('spinning')} (updated {rt_age:.1f}s ago)"
        )
    else:
        print("Daemon Status   : inactive (service not running)")
    return 0


def cmd_rpm(args: argparse.Namespace) -> int:
    cfg = FanConfig.load(args.config)
    if cfg.tach_gpio_pin is None:
        print("Tachometer is disabled in configuration.", file=sys.stderr)
        return 1
    rt, _ = _load_active_daemon_status(cfg)
    if rt is not None and rt.get("tach_gpio_pin") == cfg.tach_gpio_pin and rt.get("rpm") is not None:
        rpm_val: int | None = int(rt["rpm"])
    else:
        rpm_val = _measure_standalone_rpm(
            cfg,
            args.config,
            allow_sudo_fallback=not args.no_sudo,
        )
    if rpm_val is None:
        print(
            f"Unable to read BCM GPIO {cfg.tach_gpio_pin} tachometer (run with sudo).",
            file=sys.stderr,
        )
        return 1
    if args.raw:
        print(rpm_val)
    else:
        print(f"{rpm_val} RPM")
    return 0


def cmd_set(args: argparse.Namespace) -> int:
    cfg = FanConfig.load(args.config)
    pwm = ensure_environment_ready(cfg)
    applied = pwm.set_duty(args.duty)
    print(f"Set BCM GPIO {cfg.gpio_pin} hardware PWM ({cfg.frequency_hz} Hz) duty cycle to {applied:.1f}%")
    return 0


def cmd_test(args: argparse.Namespace) -> int:
    cfg = FanConfig.load(args.config)
    pwm = ensure_environment_ready(cfg)
    tach = open_tachometer_optional(cfg, quiet_ready=True)
    steps = [30.0, 60.0, 100.0, 40.0]
    print(f"Running PWM fan ramp test on BCM GPIO {cfg.gpio_pin} ({cfg.frequency_hz} Hz)...")
    try:
        for d in steps:
            pwm.set_duty(d)
            if tach is not None:
                time.sleep(1.5)
                tach.reset_samples()
                time.sleep(1.0)
                rpm = tach.read_rpm()
                print(f"  -> Duty cycle: {d:.0f}% (held 2.5s) -> {rpm} RPM")
            else:
                print(f"  -> Duty cycle: {d:.0f}% (holding 2.5s)")
                time.sleep(2.5)
    finally:
        if tach is not None:
            tach.close()
    print("Ramp test finished.")
    return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Raspberry Pi 4B Hardware PWM Stepless Fan Controller")
    p.add_argument(
        "-c",
        "--config",
        default=DEFAULT_CONFIG_PATH,
        help=f"Path to configuration file (default: {DEFAULT_CONFIG_PATH})",
    )
    p.add_argument("-v", "--verbose", action="store_true", help="Enable debug logging")

    sub = p.add_subparsers(dest="command")
    sub.add_parser("prepare", help="Check and auto-configure all hardware PWM prerequisites")
    sub.add_parser("run", help="Run continuous stepless fan control daemon (default)")
    sub.add_parser("status", help="Show live CPU temperature, PWM state, and fan RPM")

    p_rpm = sub.add_parser("rpm", help="Read current live fan speed in RPM")
    p_rpm.add_argument("--raw", action="store_true", help="Print integer RPM only")
    p_rpm.add_argument("--no-sudo", action="store_true", help=argparse.SUPPRESS)

    p_set = sub.add_parser("set", help="Manually set PWM duty cycle percentage (0-100)")
    p_set.add_argument("duty", type=float, help="Duty cycle percentage (0..100)")

    sub.add_parser("test", help="Run a short 30%% -> 60%% -> 100%% -> 40%% speed ramp test")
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
    if cmd == "prepare":
        return cmd_prepare(args)
    if cmd == "run":
        return cmd_run(args)
    if cmd == "status":
        return cmd_status(args)
    if cmd == "rpm":
        return cmd_rpm(args)
    if cmd == "set":
        return cmd_set(args)
    if cmd == "test":
        return cmd_test(args)
    parser.print_help()
    return 2


if __name__ == "__main__":
    sys.exit(main())
