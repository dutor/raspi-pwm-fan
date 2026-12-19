# Hardware PWM Stepless Fan Controllers (Raspberry Pi & x86 NAS)

Zero-dependency Python 3 `systemd` hardware PWM stepless fan control daemons for **Raspberry Pi 4B** (`/sys/class/pwm` + GPIO v2 edge-interrupt tachometer) and **x86 Linux / fnOS NAS** (`/sys/class/hwmon` Super I/O multi-zone CPU + SATA HDD + NVMe thermal management).

## Repository Layout

| Directory | Service / CLI | Target Hardware | Thermal Inputs | PWM & Tachometer Backend |
| :--- | :--- | :--- | :--- | :--- |
| [`raspi/`](./raspi) | `raspi-pwm-fan` | Raspberry Pi 4B (`BCM2711`) | SoC CPU (`thermal_zone0`) | `/sys/class/pwm` (`25 kHz`) + `/dev/gpiochip*` (`GPIO_V2`) |
| [`nas/`](./nas) | `nas-pwm-fan` | x86 Linux / fnOS NAS (e.g., `i3-N305` + `IT8613E`) | Multi-zone `max(CPU, SATA HDD, NVMe)` | Dynamic `/sys/class/hwmon` (`pwmN` + `fanN_input`) |

## Quick Installation (Auto-Detecting)

At the repository root, `install.sh` automatically detects whether it is running on a **Raspberry Pi** or an **x86 / `hwmon` NAS** (you can also pass `raspi` or `nas` explicitly):

```bash
chmod +x install.sh
sudo ./install.sh              # Auto-detects platform (raspi or nas)
sudo ./install.sh raspi        # Explicitly install Raspberry Pi controller
sudo ./install.sh nas          # Explicitly install x86 NAS multi-zone controller
```

Pass `--overwrite-config` to replace an existing `/etc/raspi-pwm-fan.conf` or `/etc/nas-pwm-fan.conf`.

---

## Part A: x86 Linux / fnOS NAS Multi-Zone Controller ([`nas/`](./nas))

Designed for DIY x86 NAS builds (such as Intel `i3-N305` boards with `IT8613E` / `NCT6775` Super I/O chips running Debian / fnOS) where standard `lm-sensors` `fancontrol` breaks across reboots and cannot combine heterogeneous thermal zones.

### Key Capabilities

1. **Dynamic `hwmon` Resolution & Delayed-Driver Self-Healing**: Resolves `/sys/class/hwmon/hwmon*/name` by driver name (`it8613`, `coretemp`/`k10temp`, `drivetemp`, `nvme`) on **every control cycle**. Survives `hwmonX` index shifts after kernel updates as well as late out-of-tree driver reloads (such as fnOS App Center's `ite-it87_driver` unloading and reloading `it87.ko` ~60 seconds after boot).
2. **Independent Multi-Zone Curves (`PWM = max(PWM_cpu_avg, PWM_cpu_hotspot, PWM_hdd, PWM_nvme)`)**:
   - **CPU (`coretemp` / `k10temp`)**: Dual-rule evaluation (`mode = avg_with_hotspot`): primary curve tracks **all-core average temperature** (`48°C .. 80°C` default) reflecting true bulk thermal wattage so single-core turbo spikes stay silent, paired with a high-threshold **single-core hotspot safety guard** (`78°C .. 95°C` default).
   - **SATA/SAS Mechanical HDDs (`drivetemp` + `/dev/sg*` ATA `0xE5`)**: Automatically resolves block device names (`sda`, `sdb`, ...), uses an HDD-optimal thermal window (`40°C .. 52°C` default), and probes per-drive power state (`standby` / `idle` / `active`) via non-waking `SG_IO` `CHECK POWER MODE` (`0xE5`) — reporting standby status directly in `nas-pwm-fan status` and decaying stale pre-sleep cached readings over `standby_cooldown_min`.
   - **NVMe SSD (`nvme`)**: Tracks the `Composite` SMART temperature (`46°C .. 68°C` default), ignoring uncalibrated `Sensor 1` controller die hotspots.
3. **Calibrated Low-Noise Idle & Anti-Stall Protection**: Smooth Hermite S-curve (`scurve`), EMA temperature filtering, fast ramp-up / gentle glide-down stepping, cold-start kickstart boost (`kickstart_pwm`) whenever `fanN_input` drops below `min_running_rpm`, and automatic restoration of hardware SmartGuardian mode (`pwmN_enable=2`) on service shutdown.
4. **Zero-Dependency `systemd` `sd_notify` Integration**: `systemctl status nas-pwm-fan` displays live per-zone temperatures, PWM duty, active zone, and fan RPM.

### Common Operations (`nas-pwm-fan`)

```bash
# Check service status via systemd (Status line shows live CPU/HDD/NVMe temps, PWM, and RPM)
systemctl status nas-pwm-fan

# Inspect all discovered thermal zones, individual drive temperatures, target PWM, and live RPM
nas-pwm-fan status
nas-pwm-fan rpm                # Print current live fan RPM only (add --raw for integer only)

# Follow live service logs
sudo journalctl -u nas-pwm-fan -f

# Tune thermal curves or minimum idle PWM and restart to apply
sudo vim /etc/nas-pwm-fan.conf
sudo systemctl restart nas-pwm-fan

# Manual speed override & stepped ramp calibration (stop the daemon first)
sudo systemctl stop nas-pwm-fan
sudo nas-pwm-fan test          # Stepped PWM ramp test with RPM readout
sudo nas-pwm-fan set 42        # Lock raw PWM at 42/255 (~450 RPM) or percentage e.g. 'set 50%'
sudo nas-pwm-fan restore       # Restore hardware automatic SmartGuardian mode (pwm_enable=2)
sudo systemctl start nas-pwm-fan
```

---

## Part B: Raspberry Pi 4B Hardware PWM Controller ([`raspi/`](./raspi))

A stepless PWM fan control daemon powered by the Raspberry Pi 4B (`BCM2711`) native hardware PWM controller (`fe20c000.pwm` / `/sys/class/pwm`) and Linux GPIO v2 character device (`/dev/gpiochip*`) edge-interrupt **Tachometer (`RPM`) telemetry**, featuring **25 kHz zero-CPU-overhead, whine-free** operation.

### 1. Hardware Wiring

![Raspberry Pi 4B 25 kHz Hardware PWM Fan Wiring](./raspi/rpi4b_pwm_fan_wiring.jpg)

#### 3-Wire / 4-Wire 5V PWM Fan Connection (`GPIO 18` PWM + Optional `GPIO 17` Tach)

Orient the Raspberry Pi 4B with the **USB and Ethernet ports at the bottom** (microSD card slot at the top). On the 40-pin GPIO header along the right edge, power and PWM sit on the **outer even-numbered column**, while the optional 4-wire **Tachometer (`RPM`)** wire plugs into **Pin 11 (`GPIO 17`)** directly across from **Pin 12 (`GPIO 18`)**:

```text
                       40-Pin GPIO Header (Pins 1-14, USB/Ethernet at bottom)
                             Inner (Odd)        Outer (Even, board edge)
                            +------------+----+----+------------+
                      3.3V  |  ( 1 )     |    |    |     ( 2 )  |  5V
                    GPIO 2  |  ( 3 )     |    |    |     [ 4 ]  |  5V POWER   ---> Fan +5V (Red)
                    GPIO 3  |  ( 5 )     |    |    |     [ 6 ]  |  GND        ---> Fan GND (Black)
                    GPIO 4  |  ( 7 )     |    |    |     ( 8 )  |  UART TX    (skip)
                       GND  |  ( 9 )     |    |    |     (10 )  |  UART RX    (skip)
  Fan Tach (Yellow) -> [11] |  GPIO 17   |    |    |     [12 ]  |  GPIO 18    ---> Fan PWM 25 kHz (Blue)
                   GPIO 27  |  (13 )     |    |    |     (14 )  |  GND
                            +------------+----+----+------------+
```

| Fan Wire (Pi 4 / Pi 5 Fans) | Signal | Physical Pin (Pi 4B) | BCM Pin | Connection Notes |
| :--- | :--- | :--- | :--- | :--- |
| **Red** | `+5V` Power | **Pin 4** (or Pin 2) | `5V` | Connect directly to the 5V board power rail |
| **Black** | `GND` Ground | **Pin 6** (or Pin 14) | `GND` | Common ground reference (adjacent to Pin 4) |
| **Blue** | `PWM` Control | **Pin 12** | `GPIO 18` (`PWM0_0`) | Skip Pins 8 & 10; 3.3V 25 kHz hardware PWM output |
| **Yellow / Green** *(4-wire only)* | `Tach` Feedback | **Pin 11** *(or unconnected)* | `GPIO 17` | Optional RPM sense (3.3V internal pull-up enabled) |

> **Tip (Raspberry Pi 5 4-Pin `JST-SH` Fans)**: Fans built for the Raspberry Pi 5 dedicated 4-pin `JST-SH` header (`1:+5V Red`, `2:PWM Blue`, `3:GND Black`, `4:Tach Yellow`) use standard 3.3V-compatible open-collector `Tach` outputs and can be repinned into DuPont terminals directly onto **Pins 4, 6, 12, and 11** as shown above. If using a generic third-party 5V fan, verify with a multimeter that its floating `Tach` wire is open-collector (`<= 3.3V`) and does not internally pull up to `5V` before connecting to `GPIO 17`. For 3-wire fans without a `Tach` wire, leave **Pin 11** unconnected (or set `tach_gpio_pin = none`).

#### Alternative Supported Hardware PWM0 Pins

If **Pin 12 (`GPIO 18`)** is occupied by another peripheral (such as I2S audio), BCM2711 `PWM0` supports four hardware PWM pins. Change `gpio_pin` in `/etc/raspi-pwm-fan.conf` and restart the service (`ExecStartPre` automatically updates `dtoverlay=pwm` and switches the GPIO alternate function):

| `gpio_pin` (BCM) | Physical Pin | Hardware Channel | Alt Function | Header Location |
| :--- | :--- | :--- | :--- | :--- |
| `18` *(default)* | **Pin 12** | `PWM0_0` (Channel 0) | `Alt5` (`func=2`) | Outer even column (recommended) |
| `12` | **Pin 32** | `PWM0_0` (Channel 0) | `Alt0` (`func=4`) | Outer even column |
| `13` | **Pin 33** | `PWM0_1` (Channel 1) | `Alt0` (`func=4`) | Inner odd column |
| `19` | **Pin 35** | `PWM0_1` (Channel 1) | `Alt5` (`func=2`) | Inner odd column |

#### Note on Standard 2-Wire DC Fans

> **Warning**: Do **not** connect the power leads of a standard **2-wire DC fan** directly to any GPIO pin. Raspberry Pi GPIO pins are 3.3V logic outputs rated for at most **16 mA**, and powering a fan motor from a GPIO pin will permanently damage the board.
>
> To drive a 2-wire 5V fan, connect fan `+` to **Pin 4 (`5V`)**, switch fan `-` to **Pin 6 (`GND`)** through a low-side N-channel MOSFET (e.g., `AO3400`, `2N7002`) or NPN transistor (e.g., `S8050` with a `1 kOhm` base resistor) controlled by **Pin 12 (`GPIO 18`)**, place a flyback diode (e.g., `1N4148` / `SS14`) across the fan terminals, and set `frequency_hz = 100` in `/etc/raspi-pwm-fan.conf`.

### 2. Startup Self-Check (`raspi-pwm-fan`)

On every startup (`ExecStartPre=... prepare`), `raspi-pwm-fan.service` automatically performs a 7-step hardware readiness check and self-repair:
1. Verifies the CPU thermal sensor (`/sys/class/thermal/thermal_zone0/temp`).
2. Checks whether `/boot/firmware/config.txt` persists `dtoverlay=pwm,pin=...,func=...` for the configured pin (automatically adds or updates it if missing or if `gpio_pin` changed).
3. Checks whether the `pwm_bcm2835` kernel module is loaded (runs `modprobe` automatically if not).
4. Checks whether the BCM2711 `PWM0` controller (`fe20c000.pwm`) is active (hot-loads `dtoverlay pwm` automatically if inactive, with no reboot required).
5. Verifies the target GPIO pinmux state via `pinctrl` (e.g., ensuring `GPIO18` is set to `a5 / PWM0_0`, switching the alternate function automatically if needed).
6. Ensures the `/sys/class/pwm/pwmchip*/pwm*` channel is exported and configured with the target period (`25 kHz`), polarity, and enabled state.
7. Configures the optional tachometer GPIO line (`GPIO17` by default) via `/dev/gpiochip*` (`GPIO_V2_GET_LINE_IOCTL`) with internal `3.3V` pull-up bias, `250 us` glitch debounce, and falling-edge interrupt timestamps for real-time RPM and stall detection.

### 3. Common Operations (`raspi-pwm-fan`)

```bash
# Check service status via systemd (Status line shows live CPU temp, smoothed temp, PWM duty, and RPM)
systemctl status raspi-pwm-fan

# Inspect live CPU temperature, hardware PWM sysfs state, and live fan RPM
# (works whether raspi-pwm-fan.service is running or stopped)
raspi-pwm-fan status
raspi-pwm-fan rpm                # Print current live fan RPM only

# Follow live service logs
sudo journalctl -u raspi-pwm-fan -f

# Edit thermal curve or tachometer settings and restart to apply
sudo vim /etc/raspi-pwm-fan.conf
sudo systemctl restart raspi-pwm-fan

# Manually test fan speeds and measure RPM at each step (stop the daemon first)
sudo systemctl stop raspi-pwm-fan
sudo raspi-pwm-fan test          # Automatic step ramp test: 30% -> 60% -> 100% -> 40% with RPM readout
sudo raspi-pwm-fan set 80        # Lock PWM duty cycle at 80%
sudo systemctl start raspi-pwm-fan
```
