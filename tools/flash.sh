#!/bin/sh
# Flash a .bin onto the collar board through the uart header (J6).
# usage: tools/flash.sh build/posture.bin [/dev/cu.usbserial-XXXX]
#
# The chip has to be in its built in bootloader for this to work. It gets there:
#   - on its own, if the chip is blank (first ever flash)
#   - if you hold the button while switching power on
#   - on its own, if our firmware is running: the first attempt below "knocks"
#     and the firmware reboots into the bootloader, then the retry flashes it

BIN="$1"
PORT="$2"

if [ ! -f "$BIN" ]; then
    echo "flash: no such file: $BIN"
    exit 1
fi

if ! command -v stm32flash >/dev/null 2>&1; then
    echo "flash: stm32flash is not installed. run: brew install stm32flash"
    exit 1
fi

if [ -z "$PORT" ]; then
    PORT=$(ls /dev/cu.usbserial* /dev/cu.PL2303* /dev/cu.usbmodem* /dev/cu.SLAB_USBtoUART* /dev/cu.wchusbserial* 2>/dev/null | head -1)
fi
if [ -z "$PORT" ]; then
    echo "flash: no usb serial adapter found. plug it in, or pass PORT=/dev/cu.xxxx"
    echo "       adapters seen right now:"
    ls /dev/cu.* 2>/dev/null | sed 's/^/         /'
    exit 1
fi

echo "flash: $BIN -> $PORT"
for attempt in 1 2 3 4; do
    # -v verify, -g 0x0 start the new firmware when done
    if stm32flash -b 115200 -w "$BIN" -v -g 0x0 "$PORT"; then
        echo "flash: done. if nothing happens, switch the board off and on once."
        exit 0
    fi
    echo "flash: attempt $attempt did not connect, retrying..."
    sleep 1
done

echo
echo "flash: could not reach the bootloader. things to check:"
echo "  1. wiring: adapter RX -> J6 pin 3 (TX), adapter TX -> J6 pin 4 (RX), GND -> J6 pin 2"
echo "  2. nothing else has the port open (close 'make monitor' first)"
echo "  3. force the bootloader: power off, hold the button, power on, release, run again"
echo "  4. last resort: power off, bridge BOOT0 (R10, the pad not on ground) to 3V3 (TP2),"
echo "     power on, remove the bridge, run again"
exit 1
