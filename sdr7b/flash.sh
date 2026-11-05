#!/usr/bin/env bash
# Build + flash sdr7b, picking the firmware that matches the board's ESP32-P4
# silicon revision (rev3.x and rev1.x images are not interchangeable).
#
#   ./flash.sh /dev/ttyACM0          # build if needed, flash, open monitor
#   ./flash.sh /dev/ttyACM0 --no-monitor
#
# Use the Type-C port labelled "USB to UART" (CH343). If the port is not
# detected, hold BOOT, tap RESET, release BOOT and run again.
set -euo pipefail

PORT="${1:-}"
if [[ -z "$PORT" ]]; then
    echo "usage: $0 <serial-port> [--no-monitor]" >&2
    exit 1
fi
MONITOR=1
[[ "${2:-}" == "--no-monitor" ]] && MONITOR=0

cd "$(dirname "$0")"
if ! command -v idf.py >/dev/null 2>&1; then
    # shellcheck disable=SC1091
    source "${IDF_PATH:-$HOME/esp/esp-idf-v5.5.6}/export.sh" >/dev/null
fi

echo ">> reading chip revision on $PORT"
INFO="$(python -m esptool --chip esp32p4 --port "$PORT" chip_id 2>&1 || true)"
REV="$(grep -oE 'revision v[0-9]+\.[0-9]+' <<<"$INFO" | head -1 | grep -oE '[0-9]+\.[0-9]+' || true)"
if [[ -z "$REV" ]]; then
    echo "$INFO" >&2
    echo "!! could not read the chip revision - check the port / BOOT mode" >&2
    exit 1
fi
MAJOR="${REV%%.*}"
echo ">> ESP32-P4 revision v$REV"

if (( MAJOR >= 3 )); then
    BUILD=(-B build)
else
    BUILD=(-B build-rev1 -D SDKCONFIG=build-rev1/sdkconfig
           -D "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.defaults.rev1")
fi

idf.py "${BUILD[@]}" build
idf.py "${BUILD[@]}" -p "$PORT" flash
if (( MONITOR )); then
    idf.py "${BUILD[@]}" -p "$PORT" monitor
fi
