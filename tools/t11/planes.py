from inputs import np, M, geom, R

A = []
n = 0
for i, c in enumerate(M["chunks"]):
    if (
        c["name"] in M["vehicles"]["parts"]
        or c["file"] == "aprons.bin"
        or c["lo"][2] > 4
    ):
        continue
    v, t, col = geom(c)
    for j in range(0, len(t), 150000):
        p = v[t[j : j + 150000]]
        a = np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0])
        area = np.linalg.norm(a, axis=1) * 0.5
        ok = (
            (area > 0.04)
            & (p[:, :, 2].min(1) < 3.6)
            & (p[:, :, 2].max(1) > 0.0)
            & (area < 12)
        )
        n += ok.sum()
        for q in np.flatnonzero(ok):
            ar = area[q]
            z = a[q] / (2 * ar)
            k = np.argmax(abs(z))
            if abs(z[k]) < 0.998:
                continue
            A.append(
                [
                    i,
                    j + int(q),
                    int(k),
                    round(float(ar), 3),
                    *p[q].mean(0).round(3).tolist(),
                    *col[t[j + q, 0], :3].tolist(),
                ]
            )
np.save(R / "planes.npy", np.array(A))
print("large planes", n, len(A))
