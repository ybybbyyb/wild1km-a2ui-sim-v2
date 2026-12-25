from export import R, np, atlas, chunks
from pxr import Usd, UsdGeom, UsdShade, Sdf, Vt, Tf

p = R / "Kosmo_T11.usdc"
stage = Usd.Stage.CreateNew(str(p))
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1)
stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/Station").GetPrim())
T = Sdf.ValueTypeNames


def material(n):
    path = "/Station/Materials/" + n
    m = UsdShade.Material.Define(stage, path)

    def shader(a, b):
        s = UsdShade.Shader.Define(stage, path + "/" + a)
        s.CreateIdAttr(b)
        return s

    s = shader("Surface", "UsdPreviewSurface")
    s.CreateInput("roughness", T.Float).Set(0.8)
    s.CreateInput("metallic", T.Float).Set(0.06)
    m.CreateSurfaceOutput().ConnectToSource(s.CreateOutput("surface", T.Token))

    def reader(name, key, typ):
        sub = shader(name, "UsdPrimvarReader_" + typ)
        sub.CreateInput("varname", T.String).Set(key)
        return sub.CreateOutput("result", getattr(T, typ.capitalize()))

    if n == "HD10":
        color = reader("Color", "displayColor", "float3")
    else:
        tx = shader("Detail", "UsdUVTexture")
        tx.CreateInput("file", T.Asset).Set(Sdf.AssetPath("./maps/" + n + ".png"))
        tx.CreateInput("sourceColorSpace", T.Token).Set("sRGB")
        tx.CreateInput("st", T.Float2).ConnectToSource(reader("UV", "st", "float2"))
        tx.CreateInput("scale", T.Float4).ConnectToSource(
            reader("Gain", "baseRGBA", "float4")
        )
        color = tx.CreateOutput("rgb", T.Float3)
    s.CreateInput("diffuseColor", T.Color3f).ConnectToSource(color)
    return m


mats = {n: material(n) for n in ["HD10", *atlas["maps"]]}


def mesh(path, v, t, col, name, uv=None):
    g = UsdGeom.Mesh.Define(stage, path)
    g.CreateSubdivisionSchemeAttr("none")
    g.CreateDoubleSidedAttr(True)
    g.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(v, "f")))
    g.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(t), 3, "i")))
    g.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(t.ravel().astype("i")))
    g.CreateExtentAttr(Vt.Vec3fArray.FromNumpy(np.float32([v.min(0), v.max(0)])))
    g.CreateDisplayColorPrimvar("vertex").Set(
        Vt.Vec3fArray.FromNumpy(np.float32(col[:, :3]) / 255)
    )
    if uv is not None:
        api = UsdGeom.PrimvarsAPI(g.GetPrim())
        api.CreatePrimvar("st", T.TexCoord2fArray, "vertex").Set(
            Vt.Vec2fArray.FromNumpy(np.float32(uv * [1, -1] + [0, 1]))
        )
        api.CreatePrimvar("baseRGBA", T.Float4Array, "vertex").Set(
            Vt.Vec4fArray.FromNumpy(np.float32(col) / 255)
        )
    UsdShade.MaterialBindingAPI.Apply(g.GetPrim()).Bind(mats[name])


for i, (n, v, t, col, layers) in enumerate(chunks()):
    path = "/Station/Block_%03d_" % i + Tf.MakeValidIdentifier(n)
    mesh(path, v, t, col, "HD10")
    for name, tr, uv in layers:
        ii = tr.ravel()
        mesh(
            path + "_" + name,
            v[ii],
            np.arange(len(ii)).reshape(-1, 3),
            col[ii],
            name,
            uv,
        )
stage.GetRootLayer().Save()
stage = None
s = Usd.Stage.Open(str(p))
num = sum(
    len(UsdGeom.Mesh(x).GetFaceVertexCountsAttr().Get())
    for x in s.Traverse()
    if x.IsA(UsdGeom.Mesh)
)
assert num == 27612918
print("USD triangles", num)
