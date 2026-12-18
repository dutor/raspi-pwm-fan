#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

detect_target() {
    local model=""
    if [[ -r /proc/device-tree/model ]]; then
        model="$(tr -d '\0' </proc/device-tree/model 2>/dev/null || true)"
    elif [[ -r /sys/firmware/devicetree/base/model ]]; then
        model="$(tr -d '\0' </sys/firmware/devicetree/base/model 2>/dev/null || true)"
    fi

    if [[ "${model}" == *"Raspberry Pi"* ]]; then
        echo "raspi"
        return 0
    fi

    local arch
    arch="$(uname -m)"
    if [[ "${arch}" == "x86_64" || "${arch}" == "i686" ]]; then
        echo "nas"
        return 0
    fi

    if compgen -G "/sys/class/hwmon/hwmon*/name" >/dev/null 2>&1; then
        if grep -qE '^(coretemp|k10temp|zenpower|it8613|nct6775|drivetemp)$' /sys/class/hwmon/hwmon*/name 2>/dev/null; then
            echo "nas"
            return 0
        fi
    fi

    return 1
}

usage() {
    cat <<EOF
Usage: sudo ./install.sh [auto|raspi|nas] [--overwrite-config]

Targets:
  auto   Auto-detect Raspberry Pi vs x86/hwmon NAS (default)
  raspi  Install Raspberry Pi 4B Hardware PWM controller (raspi-pwm-fan)
  nas    Install x86 NAS Multi-Zone hwmon PWM controller (nas-pwm-fan)
EOF
}

TARGET="auto"
EXTRA_ARGS=()

for arg in "$@"; do
    case "${arg}" in
        auto|raspi|nas)
            TARGET="${arg}"
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            EXTRA_ARGS+=("${arg}")
            ;;
    esac
done

if [[ "${TARGET}" == "auto" ]]; then
    if ! TARGET="$(detect_target)"; then
        echo "Error: Unable to auto-detect hardware platform." >&2
        usage >&2
        exit 1
    fi
    echo "Auto-detected platform target: ${TARGET}"
fi

case "${TARGET}" in
    raspi)
        exec bash "${SCRIPT_DIR}/raspi/install.sh" "${EXTRA_ARGS[@]+"${EXTRA_ARGS[@]}"}"
        ;;
    nas)
        exec bash "${SCRIPT_DIR}/nas/install.sh" "${EXTRA_ARGS[@]+"${EXTRA_ARGS[@]}"}"
        ;;
esac
