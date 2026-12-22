#!/bin/bash
set -e
cd "$(dirname "$0")"
export MOBILE_OUT="$(cd ../android-results && pwd)"
mkdir -p "$MOBILE_OUT/profile"
python3 -m http.server 5594 --bind 127.0.0.1 --directory dist > "$MOBILE_OUT/http.log" 2>&1 &
server=$!
trap 'kill "$server" 2>/dev/null || true' EXIT
sleep .4
kill -0 "$server"
../desktop/runtime-clean/Electron.app/Contents/MacOS/Electron "$PWD/harness" > "$MOBILE_OUT/touch.log" 2>&1
