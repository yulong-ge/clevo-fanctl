#!/bin/bash
# Night mode: low fan (sleep profile) + low CPU power, or restore daytime adaptive cooling
# Usage: sudo night-mode [on|off|auto]

set -e

case "${1:-on}" in
    on)
        echo "=== Enabling Night Quiet Mode ==="
        echo 0 > /sys/devices/system/cpu/cpufreq/boost
        cpupower frequency-set -u 3.6GHz -g powersave > /dev/null 2>&1
        powerprofilesctl set power-saver 2>/dev/null || true
        systemctl start clevo-quiet.service 2>/dev/null || true
        clevo-fanctl mode sleep
        echo "Night mode ON: boost=off, freq<=3.6GHz, powersave, fan=sleep"
        clevo-fanctl status
        ;;
    off)
        echo "=== Enabling Daytime Performance + Cooling Mode ==="
        echo 1 > /sys/devices/system/cpu/cpufreq/boost
        cpupower frequency-set -u 4.43GHz -g schedutil > /dev/null 2>&1
        powerprofilesctl set balanced 2>/dev/null || true
        systemctl start clevo-quiet.service 2>/dev/null || true
        clevo-fanctl mode auto
        echo "Daytime mode ON: boost=on, freq<=4.43GHz, schedutil, fan=auto-schedule"
        clevo-fanctl status
        ;;
    auto)
        echo "=== Returning Fan Daemon to Scheduled Mode ==="
        systemctl start clevo-quiet.service 2>/dev/null || true
        clevo-fanctl mode auto
        clevo-fanctl status
        ;;
    *)
        echo "Usage: $0 [on|off|auto]"
        exit 1
        ;;
esac
