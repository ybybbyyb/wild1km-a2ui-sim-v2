import bpy, json, os
from pathlib import Path

r = Path(json.loads(Path(os.environ["T11_CONFIG"]).read_bytes())["output"]).resolve()
if (
    r.is_relative_to(Path(__file__).resolve().parents[2])
    or (r / "Kosmo_T11.blend").exists()
):
    raise ValueError("Use a fresh external target")
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.gltf(
    filepath=str(r / "Kosmo_T11.glb"), import_shading="FLAT", merge_vertices=False
)
scene = bpy.context.scene
m = [o for o in scene.objects if o.type == "MESH"]
faces = sum(len(o.data.polygons) for o in m)
print("Imported", len(m), faces, flush=True)
assert faces == 27612918 and len(m) == 279
for ob in m:
    ob.select_set(False)
sun = bpy.data.lights.new("Afternoon", "SUN")
sun.energy = 2.3
sun.angle = 0.09
s = bpy.data.objects.new("Afternoon", sun)
scene.collection.objects.link(s)
s.rotation_euler = (0.58, -0.42, 0.36)
scene.world = bpy.data.worlds.new("Sky")
scene.world.color = (0.63, 0.72, 0.85)
scene.render.engine = "CYCLES"
scene.cycles.device = "CPU"
scene.cycles.samples = 12
scene[
    "note"
] = "T11 | 27,612,918 triangles | mixed albedo detail. Vehicles parked at t=0. Simulation external."
for a in bpy.context.screen.areas:
    if a.type == "VIEW_3D":
        sp = a.spaces.active
        sp.clip_end = 1000
        sp.region_3d.view_distance = 76
        sp.region_3d.view_location = (0, 0, 2)
        sp.overlay.show_overlays = False
        sp.shading.color_type = "VERTEX"
bpy.ops.file.pack_all()
rep = dict(
    faces=faces,
    meshes=len(m),
    uvMeshes=sum(bool(o.data.uv_layers) for o in m),
    images={im.name: [list(im.size), bool(im.packed_file)] for im in bpy.data.images},
    materials=[ma.name for ma in bpy.data.materials],
)
print(rep, flush=True)
(r / "import.json").write_text(json.dumps(rep, indent=2))
bpy.ops.wm.save_as_mainfile(filepath=str(r / "Kosmo_T11.blend"), compress=False)
