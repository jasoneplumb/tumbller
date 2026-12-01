#!/usr/bin/env bash
# Download ELEGOO's published Tumbller V1.1 reference material into
# firmware/elegoo-v1.1/ and check every file against SHA256SUMS. The material is
# ELEGOO's and its suppliers'; it is not redistributed in this repository.
#
# Usage: scripts/fetch-elegoo.sh
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DEST="$ROOT/firmware/elegoo-v1.1"
BUNDLE_URL="https://download.elegoo.com/02%20Robot%20Car%20Kits/06%20TumbllerV1.1/ELEGOO%20TumbllerV1.1%20Self-Balancing%20Car%20Tutorial%202024.03.01.zip"
BUNDLE_SHA256="be6f9737178787b39c06177efcdd534df74f7920001b584e967213db5e003dc0"
BUNDLE_DIR="ELEGOO TumbllerV1.1 Self-Balancing Car Tutorial 2024.03.01"
SCHEMATIC_URL="https://raw.githubusercontent.com/elegooofficial/ELEGOO-TumbllerV1.1-Self-Balancing-Car-Tutorial/main/Schematic%20diagram.zip"

TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

echo "downloading the tutorial bundle (145 MB)"
curl -fL --retry 3 -o "$TMP/bundle.zip" "$BUNDLE_URL"
echo "$BUNDLE_SHA256  $TMP/bundle.zip" | shasum -a 256 -c -
curl -fsSL --retry 3 -o "$TMP/schematic.zip" "$SCHEMATIC_URL"

unzip -q "$TMP/bundle.zip" -d "$TMP/bundle"
unzip -q "$TMP/schematic.zip" -d "$TMP/schematic"

# Copy only the files SHA256SUMS lists; the manuals and the driver stay out.
while IFS= read -r line; do
  rel="${line#*  ./}"
  case "$rel" in
    Schematic/*) src="$TMP/schematic/Schematic diagram/${rel#Schematic/}" ;;
    *)           src="$TMP/bundle/$BUNDLE_DIR/$rel" ;;
  esac
  [[ -f "$src" ]] || { echo "missing from the download: $rel" >&2; exit 1; }
  mkdir -p "$DEST/$(dirname "$rel")"
  cp "$src" "$DEST/$rel"
done < "$DEST/SHA256SUMS"

(cd "$DEST" && shasum -a 256 -c --quiet SHA256SUMS)
echo "fetched $(wc -l < "$DEST/SHA256SUMS" | tr -d ' ') files into $DEST"
