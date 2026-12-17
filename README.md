# Raspberry Pi 4B Hardware PWM Stepless Fan Controller

A stepless PWM fan control daemon powered by the Raspberry Pi 4B (BCM2711) native hardware PWM controller (`fe20c000.pwm` / `/sys/class/pwm`), featuring **25 kHz zero-CPU-overhead, whine-free** operation with zero third-party Python dependencies.

## 1. Hardware Wiring (40-Pin Header Outer Even Row)

![Raspberry Pi 4B 25 kHz Hardware PWM Fan Wiring](./rpi4b_pwm_fan_wiring.jpg)

| Fan Wire | Function | Physical Pin (Pi 4B) | BCM Pin | Description |
| :--- | :--- | :--- | :--- | :--- |
| **Red** | `+5V` Power | **Pin 4** (or Pin 2) | `5V` | 5V board power rail |
| **Black** | `GND` Ground | **Pin 6** (or Pin 14) | `GND` | Common ground |
| **Blue** | `PWM` Control | **Pin 12** | `GPIO 18` (`PWM0_0`) | 3.3V 25 kHz hardware PWM output |
| **Yellow/Green** *(4-wire only)* | `Tach` Feedback | **Leave unconnected** | -- | Not required for PWM speed control |

> **Note**: Do **not** connect the power leads of a standard **2-wire fan** directly to a GPIO pin (GPIO pins only source up to 16 mA, and direct connection will damage the pin). To drive a 2-wire fan, switch the ground path through an N-channel MOSFET (e.g., AO3400 / 2N7002) or NPN transistor (e.g., S8050) controlled by Pin 12, and set `frequency_hz` to `100`.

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
