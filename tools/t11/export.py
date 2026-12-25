from inputs import np, R, M, json, struct, geom
import shutil

out = R / "maps"
atlas = json.loads((out / "atlas.json").read_bytes())


def chunks():
    for c in M["chunks"]:
        v, t, col = geom(c)
        name = c["name"]
        rig = M["rig"]
        if name in M["vehicles"]["parts"]:
            v = v.copy()
            v[:, 2] += rig["craneAdjustmentZ"][name]
            if name in rig["slewing"]:
                pivot = np.array(rig["pivot"][:2])
                a = -np.pi / 180
                v[:, :2] = (v[:, :2] - pivot) @ np.array(
                    [[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]]
                ) + pivot
            if name.startswith("trike_"):
                wh = ["trike_frontWheel", "trike_rearLeft", "trike_rearRight"]
                z = np.array(M["wheelZ"])[:, 0]
                v[:, 2] += z[wh.index(name)] if name in wh else z.mean()
        keep = np.ones(len(t), bool)
        layers = []
        for e in atlas["parts"].get(c["file"], []):
            buf = (out / e["file"]).read_bytes()
            n = e["count"]
            f = np.frombuffer(buf, "<u4", n, 4)
            uv = np.frombuffer(buf, "<f4", 6 * n, 4 + n * 4).reshape(-1, 2)
            assert (
                keep[f].all()
                and np.isfinite(uv).all()
                and uv.min() >= 0
                and uv.max() <= 1
            )
            keep[f] = False
            layers.append((e["map"], t[f], uv))
        yield name, v, t[keep], col, layers


if __name__ == "__main__":
    temp = R / "buffers.tmp"
    fp = temp.open("wb")
    L = list(atlas["maps"])
    J = dict(
        asset=dict(version="2.0", generator="Kosmo local T11"),
        scene=0,
        scenes=[dict(nodes=[])],
        meshes=[],
        nodes=[],
        bufferViews=[],
        accessors=[],
        materials=[],
        images=[],
        textures=[],
        samplers=[dict(wrapS=33071, wrapT=33071)],
    )

    def view(b):
        i = len(J["bufferViews"])
        J["bufferViews"].append(dict(buffer=0, byteOffset=fp.tell(), byteLength=len(b)))
        fp.write(b)
        fp.write(bytes((-len(b)) % 4))
        return i

    def acc(a, position=False):
        a = np.ascontiguousarray(a)
        dt = a.dtype.str
        d = dict(
            bufferView=view(a.tobytes()),
            componentType={"<f4": 5126, "<u4": 5125, "|u1": 5121}[dt],
            count=len(a),
            type="VEC" + str(a.shape[1]) if a.ndim == 2 else "SCALAR",
        )
        if position:
            d.update(min=a.min(0).tolist(), max=a.max(0).tolist())
        if dt == "|u1":
            d["normalized"] = True
        i = len(J["accessors"])
        J["accessors"].append(d)
        return i

    for i, n in enumerate(["HD10"] + L):
        pbr = dict(roughnessFactor=0.8, metallicFactor=0.06)
        if i:
            pbr["baseColorTexture"] = dict(index=i - 1)
            J["images"].append(
                dict(
                    name=n,
                    bufferView=view((out / (n + ".png")).read_bytes()),
                    mimeType="image/png",
                )
            )
            J["textures"].append(dict(source=i - 1, sampler=0))
        J["materials"].append(dict(name=n, doubleSided=True, pbrMetallicRoughness=pbr))
    total = 0
    for i, (n, v, t, col, layers) in enumerate(chunks()):
        v = v[:, [0, 2, 1]].copy()
        v[:, 2] *= -1
        primitives = [
            dict(
                attributes=dict(POSITION=acc(v, True), COLOR_0=acc(col)),
                indices=acc(t.ravel()),
                material=0,
            )
        ]
        total += len(t)
        for name, tr, uv in layers:
            ii = tr.ravel()
            total += len(tr)
            primitives.append(
                dict(
                    attributes=dict(
                        POSITION=acc(v[ii], True),
                        COLOR_0=acc(col[ii]),
                        TEXCOORD_0=acc(uv),
                    ),
                    material=L.index(name) + 1,
                )
            )
        J["meshes"].append(dict(name=n, primitives=primitives))
        J["nodes"].append(dict(mesh=i, name=n))
        J["scenes"][0]["nodes"].append(i)
    assert total == 27612918
    sz = fp.tell()
    fp.close()
    J["buffers"] = [dict(byteLength=sz)]
    js = json.dumps(J, separators=(",", ":")).encode()
    js += b" " * ((-len(js)) % 4)
    with (R / "Kosmo_T11.glb").open("wb") as g, temp.open("rb") as src:
        g.write(
            struct.pack("<4sIII4s", b"glTF", 2, 28 + len(js) + sz, len(js), b"JSON")
        )
        g.write(js)
        g.write(struct.pack("<I4s", sz, b"BIN\0"))
        shutil.copyfileobj(src, g, 8 << 20)
    temp.unlink()
    print("export", total, sz)
