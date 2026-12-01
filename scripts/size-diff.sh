#!/usr/bin/env bash
# Compare the firmware image built from the working tree with the one built
# from another commit: the total flash delta, the symbols whose size changed,
# and the bytes left below the bootloader.
#
# Usage: scripts/size-diff.sh BASE NEW_ELF
#
# BASE     a commit, branch or tag. Its tree is exported with `git archive`
#          into a temporary directory and built there with its own Makefile,
#          so nothing in the repository or its worktree list changes.
# NEW_ELF  the working tree's image, build/fw/tumbller.elf.
#
# Run it through `make size-diff BASE=...`, which builds NEW_ELF and sets
# AVR_GCC, AVR_NM, AVR_OBJCOPY and APP_MAX. Flash use is the size of the image
# as `make fw` writes it (.text and .data, not .eeprom); a .bss or .noinit
# symbol uses RAM only.
set -euo pipefail

BASE="${1:?usage: size-diff.sh BASE NEW_ELF}"
NEW_ELF="${2:?usage: size-diff.sh BASE NEW_ELF}"
: "${AVR_GCC:?set AVR_GCC to the avr-gcc binary}"
: "${AVR_NM:?set AVR_NM to the avr-nm binary}"
: "${AVR_OBJCOPY:?set AVR_OBJCOPY to the avr-objcopy binary}"
: "${APP_MAX:?set APP_MAX to the flash limit in bytes}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"

rev="$(git -C "$ROOT" rev-parse --verify --quiet "$BASE^{commit}")" ||
  { echo "size-diff: $BASE is not a commit" >&2; exit 1; }

tmp="$(mktemp -d "${TMPDIR:-/tmp}/tumbller-size.XXXXXX")"
trap 'rm -rf "$tmp"' EXIT

mkdir "$tmp/src"
git -C "$ROOT" archive "$rev" | tar -x -C "$tmp/src"
# The base's own rules, and only the ELF: an image over the limit still has
# symbols to compare.
make -C "$tmp/src" --no-print-directory BUILD="$tmp/build" AVR_GCC="$AVR_GCC" \
  "$tmp/build/fw/tumbller.elf" > "$tmp/base.log" 2>&1 ||
  { echo "size-diff: building $BASE failed; end of its log:" >&2; tail -n 20 "$tmp/base.log" >&2; exit 1; }
BASE_ELF="$tmp/build/fw/tumbller.elf"

flash() {
  "$AVR_OBJCOPY" -O binary -R .eeprom "$1" "$tmp/image.bin"
  wc -c < "$tmp/image.bin" | tr -d ' '
}

# One line per symbol with a size: "type name size". Same-named local
# symbols are summed, and a compiler-numbered suffix becomes ".N" (the PSTR
# literals __c.3089, __c.3092, ... are one row), since the numbers shift with
# any edit.
symbols() {
  "$AVR_NM" -S --size-sort --radix=d "$1" |
    awk 'NF == 4 { n = $4; sub(/\.[0-9]+$/, ".N", n); s[tolower($3) " " n] += $2 }
      END { for (k in s) print k, s[k] }'
}

base_size="$(flash "$BASE_ELF")"
new_size="$(flash "$NEW_ELF")"
delta=$((new_size - base_size))
left=$((APP_MAX - new_size))

short="$(git -C "$ROOT" rev-parse --short "$rev")"
echo "size-diff: $BASE ($short) -> working tree"
printf 'firmware: %s of %s bytes (base %s, %+d)\n' "$new_size" "$APP_MAX" "$base_size" "$delta"
if [ "$left" -ge 0 ]; then
  echo "headroom: $left bytes"
else
  echo "headroom: over the limit by $((0 - left)) bytes"
fi

symbols "$BASE_ELF" > "$tmp/base.sym"
symbols "$NEW_ELF" > "$tmp/new.sym"
awk '
  FNR == NR { base[$1 " " $2] = $3; next }
  { new[$1 " " $2] = $3 }
  END {
    for (k in base) if (!(k in new)) new[k] = 0
    for (k in new) {
      b = (k in base) ? base[k] : 0
      if (new[k] != b) {
        split(k, f, " ")
        d = new[k] - b
        printf "%d %+7d %7d %7d  %s  %s\n", (d < 0 ? -d : d), d, b, new[k], f[1], f[2]
      }
    }
  }' "$tmp/base.sym" "$tmp/new.sym" |
  sort -k1,1nr -k6 | cut -d' ' -f2- > "$tmp/changed"

if [ -s "$tmp/changed" ]; then
  echo
  printf '%7s %7s %7s  %s  %s\n' delta base new t symbol
  cat "$tmp/changed"
else
  echo "symbols: no size changes"
fi
