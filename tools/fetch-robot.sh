#!/bin/sh
# Brings the XLeRobot shapes (Apache-2.0, 34 files, 19 MB) into robots/xlerobot, from one fixed commit, and checks every file.
set -eu
cd "$(dirname "$0")/.."
FROM=https://raw.githubusercontent.com/Vector-Wangel/XLeRobot/7af6d56384391a04f5e9ec4978639eb59c0bf113/simulation/mujoco
TO=robots/xlerobot
sum() { if command -v sha256sum >/dev/null; then sha256sum "$1"; else shasum -a 256 "$1"; fi | cut -d' ' -f1; }
got=0
while read -r want file; do
  if [ ! -f "$TO/$file" ] || [ "$(sum "$TO/$file")" != "$want" ]; then
    mkdir -p "$(dirname "$TO/$file")"
    curl -fsSL "$FROM/$file" -o "$TO/$file"
    [ "$(sum "$TO/$file")" = "$want" ] || { echo "wrong checksum: $file" >&2; exit 1; }
    got=$((got + 1))
  fi
done < robots/xlerobot.sha256
echo "robots/xlerobot is complete ($got files downloaded)"
