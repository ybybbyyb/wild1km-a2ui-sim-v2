from inputs import np, cv2, json, R, M, geom, dump, sha, shift

out = R / "maps"
parts = {}
stats = {}
table = {}


def save(n, a):
    (out / n).write_bytes(
        cv2.imencode(".png", a, [cv2.IMWRITE_PNG_COMPRESSION, 5])[1].tobytes()
    )


def process(name, src, index):
    meta = json.loads((R / index).read_bytes())
    road = name == "apron"
    h, w = meta["dims"][int(not road)]
    A = np.load(R / ("dense_" + src + ".npz"))

    def get(k):
        a = A[k][int(not road) : int(not road) + h * w]
        return a.reshape((h, w) + a.shape[1:])

    q = get("second") > 0
    y, x = np.nonzero(q)
    p = get("pix")[q].astype("f")
    p2 = get("pix2")[q].astype("f")
    u = get("fid")[q]
    u2 = get("fid2")[q]
    good = (
        (np.abs(p - p2).max(1) < 46)
        & (np.ptp((p + p2) * 0.5, axis=1) < (54 if road else 80))
        & (u != u2)
    )
    q[y, x] = good
    selected = np.zeros((h, w), np.uint8)

    def add(i, indices, uv):
        key = (i, name)
        if key not in parts:
            parts[key] = ([], [])
        l, r = parts[key]
        l.extend(indices)
        r.extend(uv)

    if road:
        v, t, col = geom(M["chunks"][-1])
        for j, tile in enumerate(v.reshape(-1, 8, 3)[:-2]):
            lo, hi = np.rint((tile[[4, 6], :2] + shift) * 64).astype(int)
            a = np.s_[lo[1] : hi[1], lo[0] : hi[0]]
            if q[a].mean() < 0.05:
                continue
            selected[a] = 1
            idx = [j * 12 + 2, j * 12 + 3]
            add(278, idx, (v[t[idx].ravel(), :2] + shift) / 64)
    else:
        for c in meta["charts"]:
            X0, Y0, W, H = c["rect"]
            a = np.s_[Y0 : Y0 + H, X0 : X0 + W]
            poly = np.asarray(c["corner"]) * [W, H]
            mask = np.zeros((H, W), "u1")
            cv2.fillConvexPoly(mask, np.int32(poly), 1)
            if (q[a] * mask).sum() < max(15, mask.sum() * 0.10):
                continue
            selected[a] = mask
            add(c["chunk"], c["faces"], (poly + [X0, Y0]) / [w, h])
    q &= selected > 0
    assert q.any(), name
    yy, xx = np.nonzero(q)
    b = np.float32(get("pix")[q]) * 0.55 + np.float32(get("pix2")[q]) * 0.45
    # Supported detail only. Neutral sRGB gain at all other positions.
    lum = b @ np.float32([0.114, 0.587, 0.299])
    V = np.zeros((h, w), "f")
    V[q] = lum
    weight = q.astype("f")

    def blur(a):
        return cv2.GaussianBlur(a, (31, 31), 5)[q]

    local = blur(V) / np.maximum(0.0001, blur(weight))
    density = cv2.boxFilter(weight, -1, (5, 5))[q]
    blend = np.minimum(1, density * 1.25) ** 1.2
    sig = np.clip(229 + 1.60 * (lum - local) + 0.30 * (local - 150), 136, 255)
    gain = np.clip(sig[:, None] + 0.5 * (b - lum[:, None]), 145, 255)
    im = np.full((h, w, 3), 255, "u1")
    im[q] = np.rint(255 + (gain - 255) * blend[:, None]).astype("u1")
    save(name + ".png", im)
    save(name + "_support.png", np.uint8(q) * 255)
    ids = np.unique(np.r_[get("fid")[q], get("fid2")[q]]) - 1
    cnt = cv2.boxFilter(weight, -1, (96, 96))
    j, k = np.unravel_index(cnt.argmax(), cnt.shape)
    stats[name] = dict(
        texels=int(q.sum()),
        faces=sum(len(t[0]) for k0, t in parts.items() if k0[1] == name),
        frames=len(ids),
        size=[w, h],
        p95NormalProxyMM=float(np.percentile(get("gap")[q], 95)),
        peak=[int(k), int(j)],
        peakDensity=float(cnt[j, k]),
        hash=sha(out / (name + ".png")),
    )
    dump(name + "_frames.json", ids.tolist())
    print(name, stats[name], flush=True)


for args in [
    ("apron", "fusion", "charts.json"),
    ("facade", "vertical", "walls.json"),
    ("horizontal", "top", "lids.json"),
]:
    process(*args)
for (i, n), (l, r) in parts.items():
    c = M["chunks"][i]
    file = f"{i}_{n}.bin"
    buf = np.uint32([len(l), *l]).tobytes() + np.float32(r).tobytes()
    (out / file).write_bytes(buf)
    table.setdefault(c["file"], []).append(
        dict(file=file, count=len(l), map=n, hash=sha(out / file))
    )
dump("maps/atlas.json", dict(parts=table, maps=stats))
print("groups", len(table))
