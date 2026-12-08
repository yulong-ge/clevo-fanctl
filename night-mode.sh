#!/bin/bash
# Unified thermal + CPU power mode helper (single control plane via clevo-fanctl)
# Usage: sudo night-mode [on|off|auto]

set -euo pipefail

case "${1:-on}" in
    on)
        systemctl start clevo-quiet.service
        clevo-fanctl mode sleep
        clevo-fanctl status
        ;;
    off)
        systemctl start clevo-quiet.service
        clevo-fanctl mode day
        clevo-fanctl status
        ;;
    auto)
        systemctl start clevo-quiet.service
        clevo-fanctl mode auto
        clevo-fanctl status
        ;;
    *)
        echo "Usage: $0 [on|off|auto]"
        exit 1
        ;;
esac
