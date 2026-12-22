#!/bin/zsh
cd -- "${0:A:h}" || exit 1
echo 'http://127.0.0.1:5594/  ·  Mac 本地浏览器，按 Ctrl+C 停止'
exec python3 -m http.server 5594 --bind 127.0.0.1 --directory dist
