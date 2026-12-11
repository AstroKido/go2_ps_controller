#!/usr/bin/env bash
# Read-only SSH-side monitor for Unitree Go2 Pro SBUS receiver diagnostics:
#   1. sbus_handle process/service status & logs
#   2. Kernel UART RX / framing / parity / overrun counters (/proc/tty/driver/*)
#   3. Decoded remote-control / wirelesscontroller stream (if ROS2/DDS tools present)
#
# Usage:
#   ./tools/go2_ssh_monitor.sh <user>@<go2-ip> [watch_seconds]
# Example:
#   ./tools/go2_ssh_monitor.sh unitree@192.168.123.161 15

set -euo pipefail

if [[ $# -lt 1 ]]; then
    echo "Usage: $0 <user>@<go2-ip> [watch_seconds]"
    exit 1
fi

TARGET="$1"
WATCH_SEC="${2:-10}"

ssh -o ConnectTimeout=5 "$TARGET" bash -s -- "$WATCH_SEC" <<'EOF'
set -u
WATCH_SEC="$1"

echo "=== 1. sbus_handle & Control Processes ==="
ps -ef | grep -E "sbus|wireless|sport|unitree" | grep -v grep || true

if command -v systemctl >/dev/null 2>&1; then
    echo "=== systemd units (sbus / unitree) ==="
    systemctl list-units --all --no-pager | grep -Ei "sbus|unitree|sport" || true
fi

echo "=== 2. Serial / UART Devices & Driver Counters (Snapshot T0) ==="
ls -l /dev/ttyS* /dev/ttyTHS* /dev/ttyAMA* /dev/ttyUSB* 2>/dev/null || true
for f in /proc/tty/driver/*; do
    if [[ -r "$f" ]]; then
        echo "--- $f ---"
        cat "$f"
    fi
done

echo "=== 3. Decoded Remote-Control / DDS Check ==="
if command -v ros2 >/dev/null 2>&1; then
    echo "ROS2 topics matching wireless/joy/sbus:"
    ros2 topic list 2>/dev/null | grep -Ei "wireless|joy|sbus|remote" || true
    timeout 2 ros2 topic echo --once /wirelesscontroller 2>/dev/null || \
    timeout 2 ros2 topic echo --once rt/wirelesscontroller 2>/dev/null || \
        echo "(no live /wirelesscontroller topic read)"
else
    echo "(ros2 CLI not found; check dmesg / journalctl / /unitree logs)"
fi

if [[ "$WATCH_SEC" -gt 0 ]]; then
    echo "=== 4. Watching UART RX Counters for ${WATCH_SEC}s ==="
    for ((i=1; i<=WATCH_SEC; i++)); do
        sleep 1
        echo "--- t=${i}s ---"
        grep -H "" /proc/tty/driver/* 2>/dev/null | grep -E "rx:|tx:|fe:|pe:|oe:" || true
    done
fi
EOF
