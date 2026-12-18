#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [[ "${EUID}" -ne 0 ]]; then
    echo "Re-running with sudo..."
    exec sudo bash "${BASH_SOURCE[0]}" "$@"
fi

# Stop and disable legacy lm-sensors fancontrol.service if present to prevent PWM conflicts
if systemctl list-unit-files fancontrol.service >/dev/null 2>&1; then
    if systemctl is-active --quiet fancontrol.service || systemctl is-enabled --quiet fancontrol.service 2>/dev/null; then
        echo "Disabling legacy fancontrol.service to avoid hwmon PWM conflicts..."
        systemctl disable --now fancontrol.service 2>/dev/null || true
    fi
    systemctl reset-failed fancontrol.service 2>/dev/null || true
fi

install -m 0755 "${SCRIPT_DIR}/nas_pwm_fan.py" /usr/local/bin/nas-pwm-fan

if [[ ! -f /etc/nas-pwm-fan.conf ]] || [[ "${1:-}" == "--overwrite-config" ]]; then
    install -m 0644 "${SCRIPT_DIR}/nas-pwm-fan.conf" /etc/nas-pwm-fan.conf
else
    echo "Keeping existing /etc/nas-pwm-fan.conf (pass --overwrite-config to replace)."
fi

install -m 0644 "${SCRIPT_DIR}/nas-pwm-fan.service" /etc/systemd/system/nas-pwm-fan.service

systemctl daemon-reload
systemctl enable nas-pwm-fan.service
systemctl restart nas-pwm-fan.service

echo "=== Service Status ==="
systemctl --no-pager --full status nas-pwm-fan.service
