"""Load the private run config from outside the checkout."""
import os, json, hashlib, struct
from pathlib import Path as P
import numpy as np
import cv2

cfg = P(os.environ["T11_CONFIG"]).resolve()
repo = P(__file__).resolve().parents[2]
settings = json.loads(cfg.read_bytes())
HD, X, R = [P(settings[k]).resolve() for k in ("geometry", "dataset", "output")]
if (
    cfg.is_relative_to(repo)
    or R.is_relative_to(repo)
    or any(R.is_relative_to(d) or d.is_relative_to(R) for d in (HD, X))
):
    raise ValueError(
        "Use separate inputs and a new output directory outside the checkout"
    )
shift = settings["atlasOffset"]
limits = settings["panelBounds"]
fx, fy, cx, cy = settings["intrinsics"]
M = json.loads((HD / "manifest.json").read_bytes())
D = json.loads((X / "transforms.json").read_bytes())
cv2.setNumThreads(3)


def sha(f):
    return hashlib.sha256(f.read_bytes()).hexdigest()


def geom(c):
    b = (HD / c["file"]).read_bytes()
    n, k = struct.unpack_from("<II", b)
    return (
        np.frombuffer(b, "<f4", n * 3, 8).reshape(-1, 3),
        np.frombuffer(b, "<u4", k, 8 + 16 * n).reshape(-1, 3),
        np.frombuffer(b, "u1", n * 4, 8 + 12 * n).reshape(-1, 4),
    )


def dump(name, d):
    (R / name).write_text(json.dumps(d, ensure_ascii=False, indent=2), encoding="utf8")


if len(M["chunks"]) != 279 or sum(c["triangles"] for c in M["chunks"]) != 27612918:
    raise ValueError("Full source mesh required")
