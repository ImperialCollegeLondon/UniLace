#!/bin/bash
# Replace each prebuilt player <Scene>.x86_64 by unity_wrapper.sh (see that file).
set -e
B=${1:-/UniLace/UniLace/Build}
for exe in "$B"/*.x86_64; do
  n=$(basename "$exe" .x86_64)
  [ -f "$B/$n.real" ] && continue
  mv "$exe" "$B/$n.real"; ln -s "${n}_Data" "$B/$n.real_Data"
  cp "$(dirname "$0")/unity_wrapper.sh" "$exe"; chmod +x "$exe" "$B/$n.real"
done
ls -la "$B"
