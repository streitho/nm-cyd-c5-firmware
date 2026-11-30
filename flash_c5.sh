#!/data/data/com.termux/files/usr/bin/bash
set -euo pipefail
BIN="${1:-/data/data/com.termux/files/home/nm-cyd-c5-firmware/build/nm_cyd_c5_merged.bin}"
FLASHER="/data/data/com.termux/files/home/jc4880p443c-firmware/tools/termux_flash.py"
PY="/data/data/com.termux/files/home/.venv/bin/python"

DEV=$(termux-usb -l | python3 -c 'import json,sys; d=json.load(sys.stdin); print(d[0] if d else "")')
if [ -z "$DEV" ]; then
    echo "No USB device found via termux-usb -l. Plug in the NM-CYD-C5 USB-C cable and retry."
    exit 1
fi
echo "Flashing NM-CYD-C5 on $DEV ..."
termux-usb -r "$DEV"
exec termux-usb -E -e "$PY $FLASHER --chip esp32c5 --bin $BIN" "$DEV"
