#!/bin/bash
# Download and unpack the prebuilt Unity players (README "Installation" step 3) into <dest>/Build.
# Usage: fetch_build.sh <dest dir, e.g. /UniLace/UniLace>
# The README link is a OneDrive share; appending &download=1 makes it serve Build.zip (234,952,393 bytes).
set -euo pipefail
DEST=${1:?dest}
URL='https://1drv.ms/u/c/ff232397a18bbe91/EVao1qGjYFVPkw2sxmOxkBkBBgmLOGvA0kBKSFg_SM26gw?e=yyg40U&download=1'
TMP=$(mktemp -d)
# OneDrive sometimes cuts the transfer (curl exit 18): retry, checking the size and the zip.
for try in 1 2 3 4 5; do
  rm -f "$TMP/Build.zip" "$TMP/cj"
  curl -fsSL -c "$TMP/cj" -b "$TMP/cj" -A "Mozilla/5.0 (X11; Linux x86_64)" -o "$TMP/Build.zip" "$URL" \
    && [ "$(stat -c %s "$TMP/Build.zip")" = 234952393 ] && unzip -tq "$TMP/Build.zip" >/dev/null && break
  echo "download attempt $try failed, retrying" >&2; sleep 10
done
ls -l "$TMP/Build.zip"
mkdir -p "$DEST"
unzip -q "$TMP/Build.zip" -d "$DEST"
chmod +x "$DEST"/Build/*.x86_64
rm -rf "$TMP"
