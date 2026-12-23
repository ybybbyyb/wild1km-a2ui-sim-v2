#!/bin/bash
# Accept an existing unpacked macOS Electron runtime. Never download a runtime or overwrite an app.
set -eu
cd "$(dirname "$0")/.."
runtime="${1:?pass an absolute path to Electron.app}"
target="${2:?pass an unused absolute .app output path}"
[[ "$target" = /*.app && "$runtime" = /*.app && -x "$runtime/Contents/MacOS/Electron" && ! -e "$target" && ! -L "$target" ]]
test -f dist/index.html
test -f dist/assets/indoor-scans/indoor_kosmo1124/mesh.glb
ditto "$runtime" "$target"
contents="$target/Contents"
root="$contents/Resources/app"
mkdir -p "$root/dist/assets/indoor-scans" "$root/dist/assets/models"
cp electron/main.cjs electron/agent-*.cjs electron/kosmoctl.cjs electron/package.json "$root/"
cp dist/index.html dist/trench_candidate.html "$root/dist/"
for f in dist/assets/*.js dist/assets/*.css dist/assets/*.woff* dist/assets/*.svg; do
 if [ -f "$f" ];then cp "$f" "$root/dist/assets/";fi
done
for dir in indoor-scans/indoor_kosmo1124 models/go2 models/lidar isaac45 rsi-campaigns; do
 if [ -d "dist/assets/$dir" ];then ditto "dist/assets/$dir" "$root/dist/assets/$dir";fi
done
for f in evaluator.svg stop.worker.js;do
 if [ -f "dist/$f" ];then cp "dist/$f" "$root/dist/";fi
done
if [ -n "${3:-}" ];then shasum -a 256 "$3" | cut -c1-64 > "$root/manifest.sha256";fi
plutil -replace CFBundleName -string Kosmo "$contents/Info.plist"
plutil -replace CFBundleDisplayName -string Kosmo "$contents/Info.plist"
plutil -replace CFBundleIdentifier -string local.kosmo.offline "$contents/Info.plist"
codesign --force --deep --sign - "$target"
codesign --verify --deep --strict "$target"
