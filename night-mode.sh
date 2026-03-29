#!/bin/bash
# Night mode: low fan + low CPU power for silent 24/7 operation
# Usage: sudo night-mode.sh [on|off]

set -e

case "${1:-on}" in
    on)
        echo "=== Enabling Night Mode ==="
        # CPU: disable boost, lock to 3.6GHz, powersave
        echo 0 > /sys/devices/system/cpu/cpufreq/boost
        cpupower frequency-set -u 3.6GHz -g powersave > /dev/null 2>&1
        # Power profile
        powerprofilesctl set power-saver 2>/dev/null || true
        # Fan daemon
        systemctl start clevo-quiet.service 2>/dev/null || true
        echo "Night mode ON: boost=off, freq<=3.6GHz, powersave, quiet fan daemon"
        clevo-fanctl status
        ;;
    off)
        echo "=== Disabling Night Mode ==="
        # Restore fan to auto
        systemctl stop clevo-quiet.service 2>/dev/null || true
        clevo-fanctl auto
        # CPU: restore boost and performance
        echo 1 > /sys/devices/system/cpu/cpufreq/boost
        cpupower frequency-set -u 4.43GHz -g schedutil > /dev/null 2>&1
        powerprofilesctl set balanced 2>/dev/null || true
        echo "Night mode OFF: boost=on, freq<=4.43GHz, schedutil, auto fan"
        clevo-fanctl status
        ;;
    *)
        echo "Usage: $0 [on|off]"
        exit 1
        ;;
esac
