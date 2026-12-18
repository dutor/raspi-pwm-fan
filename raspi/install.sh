#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [[ "${EUID}" -ne 0 ]]; then
    echo "Re-running with sudo..."
    exec sudo bash "${BASH_SOURCE[0]}" "$@"
fi

# Install binary, config, and systemd unit
# (Hardware PWM overlay, boot config.txt persistence, GPIO pinmux, and sysfs
#  export are all checked & auto-configured by the service's ExecStartPre!)
install -m 0755 "${SCRIPT_DIR}/raspi_pwm_fan.py" /usr/local/bin/raspi-pwm-fan

if [[ ! -f /etc/raspi-pwm-fan.conf ]] || [[ "${1:-}" == "--overwrite-config" ]]; then
    install -m 0644 "${SCRIPT_DIR}/raspi-pwm-fan.conf" /etc/raspi-pwm-fan.conf
else
    echo "Keeping existing /etc/raspi-pwm-fan.conf (pass --overwrite-config to replace)."
fi

install -m 0644 "${SCRIPT_DIR}/raspi-pwm-fan.service" /etc/systemd/system/raspi-pwm-fan.service

# Grant invoking user direct access to /dev/gpiochip* (gpio on RPi OS, dialout on Ubuntu)
# so 'raspi-pwm-fan status' and 'raspi-pwm-fan rpm' work without sudo when the service is stopped.
if [[ -n "${SUDO_USER:-}" && "${SUDO_USER}" != "root" ]]; then
    for grp in gpio dialout; do
        if getent group "${grp}" >/dev/null 2>&1 && ! id -nG "${SUDO_USER}" | tr ' ' '\n' | grep -qx "${grp}"; then
            usermod -aG "${grp}" "${SUDO_USER}"
            echo "Added ${SUDO_USER} to '${grp}' group for direct /dev/gpiochip* access."
        fi
    done
fi

systemctl daemon-reload
systemctl enable raspi-pwm-fan.service
systemctl restart raspi-pwm-fan.service

echo "=== Service Status ==="
systemctl --no-pager --full status raspi-pwm-fan.service
