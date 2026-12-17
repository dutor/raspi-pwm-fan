# Raspberry Pi 4B Hardware PWM Stepless Fan Controller

A stepless PWM fan control daemon powered by the Raspberry Pi 4B (BCM2711) native hardware PWM controller (`fe20c000.pwm` / `/sys/class/pwm`), featuring **25 kHz zero-CPU-overhead, whine-free** operation with zero third-party Python dependencies.

## 1. Hardware Wiring

![Raspberry Pi 4B 25 kHz Hardware PWM Fan Wiring](./rpi4b_pwm_fan_wiring.jpg)

### 3-Wire / 4-Wire 5V PWM Fan Connection (Default: `GPIO 18` / Pin 12)

Orient the Raspberry Pi 4B with the **USB and Ethernet ports at the bottom** (microSD card slot at the top). On the 40-pin GPIO header along the right edge, **all three required connections sit on the outer even-numbered column** closest to the board edge:

```text
               40-Pin GPIO Header (Pins 1-14, USB/Ethernet at bottom)
                    Inner (Odd)        Outer (Even, board edge)
                   +------------+----+----+------------+
             3.3V  |  ( 1 )     |    |    |     ( 2 )  |  5V
           GPIO 2  |  ( 3 )     |    |    |     [ 4 ]  |  5V POWER   ---> Fan +5V (Red)
           GPIO 3  |  ( 5 )     |    |    |     [ 6 ]  |  GND        ---> Fan GND (Black)
           GPIO 4  |  ( 7 )     |    |    |     ( 8 )  |  UART TX    (skip)
              GND  |  ( 9 )     |    |    |     (10 )  |  UART RX    (skip)
          GPIO 17  |  (11 )     |    |    |     [12 ]  |  GPIO 18    ---> Fan PWM 25 kHz (Blue)
          GPIO 27  |  (13 )     |    |    |     (14 )  |  GND
                   +------------+----+----+------------+
```

| Fan Wire | Signal | Physical Pin (Pi 4B) | BCM Pin | Connection Notes |
| :--- | :--- | :--- | :--- | :--- |
| **Red** | `+5V` Power | **Pin 4** (or Pin 2) | `5V` | Connect directly to the 5V board power rail |
| **Black** | `GND` Ground | **Pin 6** (or Pin 14) | `GND` | Common ground reference (adjacent to Pin 4) |
| **Blue** | `PWM` Control | **Pin 12** | `GPIO 18` (`PWM0_0`) | Skip Pins 8 & 10; 3.3V 25 kHz hardware PWM output |
| **Yellow / Green** *(4-wire only)* | `Tach` Feedback | **Leave unconnected** | -- | RPM tachometer output is not required for PWM control |

> **Tip (Connector Layout)**: **Pin 4 (`5V`)** and **Pin 6 (`GND`)** are adjacent, whereas **Pin 12 (`GPIO 18`)** is two pins further down (skipping Pins 8 and 10). If your fan uses a single 3-pin or 4-pin DuPont housing, gently lift the plastic retention tab on the **Blue (`PWM`)** wire terminal to slide it into a single-pin housing for **Pin 12**, while plugging **Red (`+5V`)** and **Black (`GND`)** onto **Pin 4** and **Pin 6**. Always double-check your fan vendor's wire color pinout before powering on.

### Alternative Supported Hardware PWM0 Pins

If **Pin 12 (`GPIO 18`)** is occupied by another peripheral (such as I2S audio), BCM2711 `PWM0` supports four hardware PWM pins. Change `gpio_pin` in `/etc/raspi-pwm-fan.conf` and restart the service (`ExecStartPre` automatically updates `dtoverlay=pwm` and switches the GPIO alternate function):

| `gpio_pin` (BCM) | Physical Pin | Hardware Channel | Alt Function | Header Location |
| :--- | :--- | :--- | :--- | :--- |
| `18` *(default)* | **Pin 12** | `PWM0_0` (Channel 0) | `Alt5` (`func=2`) | Outer even column (recommended) |
| `12` | **Pin 32** | `PWM0_0` (Channel 0) | `Alt0` (`func=4`) | Outer even column |
| `13` | **Pin 33** | `PWM0_1` (Channel 1) | `Alt0` (`func=4`) | Inner odd column |
| `19` | **Pin 35** | `PWM0_1` (Channel 1) | `Alt5` (`func=2`) | Inner odd column |

### Note on Standard 2-Wire DC Fans

> **Warning**: Do **not** connect the power leads of a standard **2-wire DC fan** directly to any GPIO pin. Raspberry Pi GPIO pins are 3.3V logic outputs rated for at most **16 mA**, and powering a fan motor from a GPIO pin will permanently damage the board.
>
> To drive a 2-wire 5V fan, connect fan `+` to **Pin 4 (`5V`)**, switch fan `-` to **Pin 6 (`GND`)** through a low-side N-channel MOSFET (e.g., `AO3400`, `2N7002`) or NPN transistor (e.g., `S8050` with a `1 kOhm` base resistor) controlled by **Pin 12 (`GPIO 18`)**, place a flyback diode (e.g., `1N4148` / `SS14`) across the fan terminals, and set `frequency_hz = 100` in `/etc/raspi-pwm-fan.conf`.

## 2. Installation & Deployment

```bash
chmod +x install.sh
sudo ./install.sh
```

The installer deploys the executable, configuration file, and systemd unit, then enables and starts `raspi-pwm-fan.service`. **On every startup (`ExecStartPre=... prepare`), the service automatically performs a 6-step hardware readiness check and self-repair**:
1. Verifies the CPU thermal sensor (`/sys/class/thermal/thermal_zone0/temp`).
2. Checks whether `/boot/firmware/config.txt` persists `dtoverlay=pwm,pin=...,func=...` for the configured pin (automatically adds or updates it if missing or if `gpio_pin` changed).
3. Checks whether the `pwm_bcm2835` kernel module is loaded (runs `modprobe` automatically if not).
4. Checks whether the BCM2711 `PWM0` controller (`fe20c000.pwm`) is active (hot-loads `dtoverlay pwm` automatically if inactive, with no reboot required).
5. Verifies the target GPIO pinmux state via `pinctrl` (e.g., ensuring `GPIO18` is set to `a5 / PWM0_0`, switching the alternate function automatically if needed).
6. Ensures the `/sys/class/pwm/pwmchip*/pwm*` channel is exported and configured with the target period (`25 kHz`), polarity, and enabled state.

## 3. Common Operations

```bash
# Check service status via systemd (the Status line shows live CPU temp, smoothed temp, and PWM duty cycle)
systemctl status raspi-pwm-fan

# Or inspect detailed hardware PWM sysfs and pinmux state directly
raspi-pwm-fan status

# Follow live service logs
sudo journalctl -u raspi-pwm-fan -f

# Edit thermal curve settings and restart to apply
sudo vim /etc/raspi-pwm-fan.conf
sudo systemctl restart raspi-pwm-fan

# Manually test fan speeds (stop the daemon first)
sudo systemctl stop raspi-pwm-fan
sudo raspi-pwm-fan test          # Automatic step ramp test: 30% -> 60% -> 100% -> 40%
sudo raspi-pwm-fan set 80        # Lock PWM duty cycle at 80%
sudo systemctl start raspi-pwm-fan
```
