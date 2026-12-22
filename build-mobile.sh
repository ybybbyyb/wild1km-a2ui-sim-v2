#!/bin/bash
set -eu
cd "$(dirname "$0")"
npm run build
# Exclude the full-size and alternate visual layers from the touch package.
python3 - <<'PY'
from pathlib import Path
d=Path('dist/assets/indoor-scans/indoor_kosmo1124')
for name in ['solid.glb','solid_trench_candidate.glb']:
 (d/name).unlink(missing_ok=True)
assert (d/'solid_trench_cpu.glb').is_file()
PY
