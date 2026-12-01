#!/usr/bin/env bash
# Back up or restore the stock ELEGOO Tumbller application firmware through the
# Optiboot bootloader. ELEGOO's firmware is not redistributed here: back up your
# own board before the first `make flash`, and restore from that backup.
#
# Usage: scripts/stock.sh backup|restore [serial-port]
#
# backup   reads the 32 KB flash twice, requires the reads to match, and checks
#          app.bin, optiboot.bin and flash-full.bin (then a flash-full.hex
#          read) against SHA256SUMS, the hashes of the image read from the bench robot
#          (2026-11-16). On a match they go into firmware/stock/; otherwise the
#          board runs other firmware (a newer ELEGOO build, or ours) and they go
#          into firmware/stock/unverified-<time>/, leaving any backup in place.
# restore  checks firmware/stock/ against SHA256SUMS and writes app.bin. Lift
#          the robot or switch the motors off first: the firmware starts
#          balancing as soon as the write finishes.
set -euo pipefail

CMD="${1:-}"
PORT="${2:-/dev/cu.usbserial-1420}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
STOCK="$ROOT/firmware/stock"
APP_BYTES=20992   # 0x0000-0x51FF, the stock application
BOOT_BYTES=512    # 0x7E00-0x7FFF, Optiboot

AVRDUDE="${AVRDUDE:-$(command -v avrdude || true)}"
CONF=()
if [[ -z "$AVRDUDE" ]]; then
  TOOL_DIR="$(ls -d "$HOME"/Library/Arduino15/packages/arduino/tools/avrdude/*/ 2>/dev/null | sort | tail -1)"
  [[ -n "$TOOL_DIR" ]] || { echo "avrdude not found; set AVRDUDE=/path/to/avrdude" >&2; exit 1; }
  AVRDUDE="${TOOL_DIR}bin/avrdude"
  CONF=(-C "${TOOL_DIR}etc/avrdude.conf")
fi
avr() { "$AVRDUDE" ${CONF[@]+"${CONF[@]}"} -p atmega328p -c arduino -P "$PORT" -b 115200 "$@"; }

case "$CMD" in
  backup)
    TMP="$(mktemp -d)"
    trap 'rm -rf "$TMP"' EXIT
    avr -U "flash:r:$TMP/read1.bin:r"
    avr -U "flash:r:$TMP/read2.bin:r"
    cmp -s "$TMP/read1.bin" "$TMP/read2.bin" || { echo "the two flash reads differ; nothing written" >&2; exit 1; }
    mv "$TMP/read1.bin" "$TMP/flash-full.bin"
    head -c "$APP_BYTES" "$TMP/flash-full.bin" > "$TMP/app.bin"
    tail -c "$BOOT_BYTES" "$TMP/flash-full.bin" > "$TMP/optiboot.bin"
    grep '\.bin$' "$STOCK/SHA256SUMS" > "$TMP/bin.sums"
    grep '\.hex$' "$STOCK/SHA256SUMS" > "$TMP/hex.sums"
    FILES=(app.bin optiboot.bin flash-full.bin flash-full.hex)
    # The verdict rests on the two agreeing binary reads. The .hex is a third
    # read in avrdude's own format; re-read it until it matches, so a glitch
    # on that read alone is not mistaken for other firmware.
    if (cd "$TMP" && shasum -a 256 -c bin.sums); then
      for attempt in 1 2 3; do
        avr -U "flash:r:$TMP/flash-full.hex:i"
        (cd "$TMP" && shasum -a 256 -c hex.sums) && break
        [[ $attempt -lt 3 ]] || { echo "flash-full.hex read did not match in 3 tries; nothing written" >&2; exit 1; }
      done
      (cd "$TMP" && cp "${FILES[@]}" "$STOCK/")
      echo "backup matches the recorded stock image; written to $STOCK"
    else
      # Never overwrite a good backup with an image of other firmware.
      avr -U "flash:r:$TMP/flash-full.hex:i"
      OUT="$STOCK/unverified-$(date +%Y%m%d-%H%M%S)"
      mkdir -p "$OUT"
      (cd "$TMP" && cp "${FILES[@]}" "$OUT/")
      echo "warning: the board is not running the recorded stock firmware; saved to $OUT" >&2
      exit 2
    fi
    ;;
  restore)
    [[ -f "$STOCK/app.bin" ]] || { echo "no $STOCK/app.bin; run '$0 backup' on a stock board first" >&2; exit 1; }
    (cd "$STOCK" && shasum -a 256 -c SHA256SUMS)
    # Writes and verifies the application section only; the bootloader is untouched.
    avr -U "flash:w:$STOCK/app.bin:r"
    ;;
  *)
    echo "usage: $0 backup|restore [serial-port]" >&2
    exit 64
    ;;
esac
