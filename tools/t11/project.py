from inputs import np, cv2, M, D, geom, X, R, sha, dump, shift, limits, fx, fy, cx, cy
from scipy.spatial import cKDTree
import sys

kind = sys.argv[1]
data, meta = {
    "apron": ("fusion", "charts"),
    "facade": ("vertical", "walls"),
    "horizontal": ("top", "lids"),
}[kind]
top = kind == "horizontal"
tiles = []
charts = []
if kind == "apron":
    v, t, col = geom(M["chunks"][-1])
    step = 64
    dims = [(4096, 4096), (128, 2048)]
    for j, p in enumerate(v.reshape(-1, 8, 3)[:-2]):
        lo = p[4, :2]
        hi = p[6, :2]
        sw, sh = np.rint((hi - lo) * step).astype(int)
        assert sw in (32, 64) and sh == sw
        tiles.append(
            (
                p[4],
                p[5],
                p[6],
                p[7],
                0,
                int(round((lo[0] + shift[0]) * step)),
                int(round((lo[1] + shift[1]) * step)),
                sw,
                sh,
                j,
            )
        )
else:
    a = np.load(R / "planes.npy")
    a = a[
        (abs(a[:, 4]) < limits[0])
        & (abs(a[:, 5]) < limits[1])
        & (a[:, 6] > limits[2])
        & (a[:, 6] < limits[3])
        & ((a[:, 2] == 2) if top else (a[:, 2] < 2))
        & (a[:, 3] > (0.06 if top else 0.09))
    ]
    for ci in np.unique(a[:, 0]).astype(int):
        V, F, C = geom(M["chunks"][ci])
        for fi in a[a[:, 0] == ci, 1].astype(int):
            pts = V[F[fi]]
            if np.ptp(C[F[fi], :3].astype(float), axis=0).max() > 20:
                continue
            k = np.argmin(np.ptp(pts, axis=0))
            ax = 1 - k
            if (k == 2) != top or np.ptp(pts[:, k]) > 0.032:
                continue
            coords = pts[:, [0, 1] if top else [ax, 2]]
            uv = (coords - coords.min(0)) / np.ptp(coords, axis=0)
            A = np.c_[uv, np.ones(3)]
            if abs(np.linalg.det(A)) < 0.3:
                continue
            p = np.float32([[0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]]) @ np.float32(
                np.linalg.solve(A, pts)
            )
            n = len(charts)
            if top and n >= 1344:
                break
            x = (n % 32) * 96 + 4
            y = n // 32 * 96 + 4
            wh = np.clip(np.rint(np.ptp(coords, axis=0) * 96), 12, 88).astype(int)
            tiles.append((*p, 1, x, y, *wh, n))
            charts.append(
                dict(
                    chunk=int(ci),
                    faces=[int(fi)],
                    corner=uv.tolist(),
                    rect=[x, y, *wh.tolist()],
                    rgb=C[F[fi, 0], :3].tolist(),
                )
            )
    dims = [(1, 1), (max(128, ((len(charts) + 31) // 32) * 96), 3072)]

if not tiles:
    raise ValueError("No charts in selection")


def buffers(dt, channels=()):
    return [np.zeros((h, w) + channels, dt) for h, w in dims]


best = buffers("f")
second = buffers("f")
pix = buffers("u1", (3,))
pix2 = buffers("u1", (3,))
fid = buffers("uint16")
fid2 = buffers("uint16")
gap = buffers("u1")
centers = []
N = []
xyz = []
indexes = []
for p, q, h, s, m, x, y, w, l, j in tiles:
    Y, U = np.mgrid[0:l, 0:w]
    u = ((U.ravel() + 0.5) / w).astype("f")[:, None]
    v0 = ((Y.ravel() + 0.5) / l).astype("f")[:, None]
    xyz.append(p + (q - p) * u + (s - p) * v0 + (p + h - s - q) * np.minimum(u, v0))
    centers.append((p + h) * 0.5)
    n = np.cross(q - p, s - p)
    N.append(n / np.linalg.norm(n))
    indexes.append(((Y.ravel() + y) * dims[m][1] + x + U.ravel() + m).astype("i"))
centers = np.float32(centers)
N = np.float32(N)


def flat(z):
    return np.concatenate([k.reshape((-1,) + k.shape[2:]) for k in z])


best, second, pix, pix2, fid, fid2, gap = map(
    flat, (best, second, pix, pix2, fid, fid2, gap)
)
frames = []
prev = None
for f in D["frames"]:
    if f["split"] != "train":
        continue
    pose = np.float32(f["c2w"])
    w2c = np.float32(f["w2c"])
    o = pose[:3, 3]
    if (
        prev is not None
        and np.linalg.norm(prev[:3, 3] - o) < 0.32
        and np.dot(prev[:3, 2], pose[:3, 2]) > 0.985
    ):
        continue
    prev = pose
    d = centers - o
    z = d @ pose[:3, 2]
    r = np.linalg.norm(d, axis=1)
    cs = abs((N * d).sum(1)) / np.maximum(r, 0.001)
    take = np.flatnonzero(
        (z > 0.45)
        & (r < 6)
        & (cs > 0.26)
        & (abs(d @ pose[:3, 0]) < 0.73 * z + 0.65)
        & (abs(d @ pose[:3, 1]) < 0.98 * z + 0.65)
    )
    if not len(take):
        continue
    Q = np.concatenate([xyz[i] for i in take])
    I = np.concatenate([indexes[i] for i in take])
    cos = np.repeat(cs[take], [len(xyz[i]) for i in take])
    Xc, Yc, Zc = ((Q - o) @ w2c[:3, :3].T).T
    u = fx * Xc / np.maximum(0.1, Zc) + cx
    v = fy * Yc / np.maximum(0.1, Zc) + cy
    ix = np.flatnonzero((u > 55) & (u < 1144) & (v > 60) & (v < 1510) & (Zc > 0.45))
    if not len(ix):
        continue
    dep = np.load(X / f["depth_file"]).astype("f")
    dep[(~np.isfinite(dep)) | (dep < 0)] = 0
    if not dep.any():
        continue
    Y = (v[ix] * 0.5).astype("i")
    U = (u[ix] * 0.5).astype("i")
    # Nearest measured depth, plus foreground veto.
    dist, lab = cv2.distanceTransformWithLabels(
        (dep == 0).astype("u1"), cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL
    )
    near = dep[dep > 0][lab[Y, U] - 1]
    mn = cv2.erode(np.where(dep > 0, dep, 1000).astype("f"), np.ones((3, 3), "u1"))[
        Y, U
    ]
    dz = abs(near - Zc[ix])
    planeGap = dz * cos[ix] * np.linalg.norm(Q[ix] - o, axis=1) / Zc[ix]
    ok = (dist[Y, U] <= 3.2) & (dz < 0.12) & (planeGap < 0.048) & (mn > Zc[ix] - 0.12)
    if ok.sum() < 45:
        continue
    # Same tile, interior neighbourhood bounded to 16 texels; reject measured occluders.
    stride = dims[m][1]
    localI = I[ix] - m
    faceId = np.repeat(np.arange(len(take)), [len(xyz[i]) for i in take])[ix]
    pts = np.c_[localI % stride, localI // stride, faceId * 40]
    # Cull to observed tiles.
    count = np.bincount(faceId[ok], minlength=len(take))
    cand = np.flatnonzero(
        (count[faceId] >= 8) & (mn > Zc[ix] - 0.12) & ((dist[Y, U] > 1.4) | (dz < 0.16))
    )
    if not len(cand):
        continue
    dd, nn = cKDTree(pts[ok]).query(pts[cand], k=4, distance_upper_bound=16)
    keep = dd[:, -1] < 16
    ii = cand[keep]
    nn = nn[keep]
    dd = dd[keep]
    if not len(ii):
        continue
    resid = np.median(planeGap[ok][nn], axis=1)
    proximity = 0.55 + 0.45 * np.exp(-dd[:, 0] / 6)
    ix = ix[ii]
    ind = I[ix]
    photo = cv2.imdecode(np.frombuffer((X / f["file"]).read_bytes(), np.uint8), 1)
    if photo is None or photo.shape[:2] != (1600, 1200) or dep.shape != (800, 600):
        raise ValueError("Wrong camera pyramid")
    rgb = np.concatenate(
        [
            cv2.remap(photo, u[L, None], v[L, None], cv2.INTER_LINEAR)[:, 0]
            for L in np.array_split(ix, len(ix) // 30000 + 1)
        ]
    )
    score = (
        proximity
        * cos[ix] ** 1.4
        / (0.55 + Zc[ix])
        * (1 - resid * 11)
        * np.minimum(1, (cx - abs(u[ix] - cx)) / 220)
    )
    score[(rgb.max(1) > 250) | (rgb.min(1) < 17)] = 0
    first = score > best[ind]
    sub = (score > second[ind]) & ~first
    a1 = ind[first]
    a2 = ind[sub]
    for b, c, val in [
        (second, best, score),
        (pix2, pix, rgb),
        (fid2, fid, f["id"] + 1),
    ]:
        b[a1] = c[a1]
        b[a2] = val[sub] if not np.isscalar(val) else val
        c[a1] = val[first] if not np.isscalar(val) else val
    gap[a1] = np.rint(resid[first] * 1000)
    frames.append(dict(id=f["id"], accepted=int(len(ind)), hash=sha(X / f["file"])))
    if len(frames) % 80 == 0:
        print(len(frames), f["id"], flush=True)
dump("used_" + kind + ".json", frames)
np.savez(
    R / ("dense_" + data + ".npz"),
    pix=pix,
    pix2=pix2,
    best=best,
    second=second,
    gap=gap,
    fid=fid,
    fid2=fid2,
)
dump(meta + ".json", dict(dims=dims, charts=charts))
