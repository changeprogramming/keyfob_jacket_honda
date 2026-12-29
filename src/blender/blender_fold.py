"""
Builds the folding animation from build/fold_data.npz (run src/jacket/make_jacket.py first).

    /Applications/Blender.app/Contents/MacOS/Blender -b --python src/blender/blender_fold.py -- [--render] [--stills]

Creates models/blender/keyfob_jacket_fold.blend (open it and press Space to play),
models/stl/jacket_folded.stl + fob_in_jacket.stl, with --render media/keyfob_jacket_fold.mp4,
and with --stills preview PNGs in build/stills (plus media/preview.png).
The sheet is one mesh whose fold states are baked as shape keys (true bend radii,
computed by make_jacket.py), so the .blend has no external dependencies.
"""
import json, math, os, sys
import bpy
import numpy as np
from mathutils import Matrix, Vector

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
BUILD = os.path.join(ROOT, "build")
MEDIA = os.path.join(ROOT, "media")
BLEND_DIR = os.path.join(ROOT, "models", "blender")
STL_DIR = os.path.join(ROOT, "models", "stl")
for _d in (BUILD, MEDIA, BLEND_DIR, STL_DIR):
    os.makedirs(_d, exist_ok=True)
args = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []

D = np.load(os.path.join(BUILD, "fold_data.npz"))
states, tris, frames = D["states"], D["tris"], D["frames"]
t, Wi, Ti, Lo, yc = float(D["t"]), float(D["Wi"]), float(D["Ti"]), float(D["Lo"]), float(D["yc"])
captions = json.loads(str(D["captions"]))
FOLD_END = int(D["fold_end"])
FLIP0, FLIP1 = FOLD_END + 8, FOLD_END + 50
SLIDE0, SLIDE1 = FLIP1 + 12, FLIP1 + 72
END = SLIDE1 + 40

bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.context.preferences.edit.keyframe_new_interpolation_type = "LINEAR"
sc = bpy.context.scene
sc.unit_settings.system = "METRIC"
sc.unit_settings.scale_length = 0.001
sc.unit_settings.length_unit = "MILLIMETERS"
sc.render.fps = 24
sc.frame_start, sc.frame_end = 0, END


def material(name, color, metallic, rough, emission=None):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    b = m.node_tree.nodes.get("Principled BSDF")
    b.inputs["Base Color"].default_value = (*color, 1)
    b.inputs["Metallic"].default_value = metallic
    b.inputs["Roughness"].default_value = rough
    if emission:
        b.inputs["Emission Color"].default_value = (*emission, 1)
        b.inputs["Emission Strength"].default_value = 1.0
    return m


# ---------------------------------------------------------------- jacket mesh + shape keys
flat = states[0]
a, b, c = flat[tris[:, 0], :2], flat[tris[:, 1], :2], flat[tris[:, 2], :2]
cw = ((b - a)[:, 0] * (c - a)[:, 1] - (b - a)[:, 1] * (c - a)[:, 0]) < 0
tris[cw] = tris[cw][:, ::-1]                     # all normals -> inside face (+Z in flat)
me = bpy.data.meshes.new("JacketSheet")
me.from_pydata([tuple(v) for v in flat], [], [tuple(f) for f in tris])
me.update()
jacket = bpy.data.objects.new("Jacket", me)
outlined = bpy.data.collections.new("Outlined")       # objects that get Freestyle edge lines
sc.collection.children.link(outlined)
outlined.objects.link(jacket)
# three materials so the faces read apart: inside face (warm satin), outside face (steel),
# and the 0.5 mm cut edges (dark) – assigned by the Solidify modifier below
jacket.data.materials.append(material("Inside", (0.88, 0.80, 0.66), 0.55, 0.40))
jacket.data.materials.append(material("Outside", (0.74, 0.76, 0.80), 0.75, 0.34))
jacket.data.materials.append(material("CutEdge", (0.04, 0.04, 0.05), 0.0, 0.55))
sk0 = jacket.shape_key_add(name="Basis", from_mix=False)
keys = []
for i in range(1, len(frames)):
    k = jacket.shape_key_add(name=f"fold_{int(frames[i]):03d}", from_mix=False)
    k.data.foreach_set("co", states[i].ravel())
    keys.append((i, k))
for i, k in keys:
    fprev = int(frames[i - 1]); fcur = int(frames[i])
    k.value = 0.0; k.keyframe_insert("value", frame=fprev)
    k.value = 1.0; k.keyframe_insert("value", frame=fcur)
    if i + 1 < len(frames):
        k.value = 0.0; k.keyframe_insert("value", frame=int(frames[i + 1]))
sol = jacket.modifiers.new("Thickness", "SOLIDIFY")
sol.thickness = t; sol.offset = 0.0; sol.use_even_offset = True
sol.material_offset = 1          # new shell = outside face (mesh normals point to the inside face)
sol.material_offset_rim = 2      # cut edges

# ---------------------------------------------------------------- keyfob
bpy.ops.wm.stl_import(filepath=os.path.join(ROOT, "scan", "keyfob.stl"))
fob = bpy.context.selected_objects[0]
fob.name = "Keyfob"
fob.matrix_world = Matrix([list(r) for r in D["fob_mat"]])
dec = fob.modifiers.new("Decimate", "DECIMATE"); dec.ratio = 0.03
bpy.context.view_layer.objects.active = fob
bpy.ops.object.modifier_apply(modifier=dec.name)
for p in fob.data.polygons: p.use_smooth = True
fob.data.materials.append(material("FobPlastic", (0.06, 0.06, 0.065), 0.0, 0.38))
for c in list(fob.users_collection):
    c.objects.unlink(fob)
outlined.objects.link(fob)

# ---------------------------------------------------------------- assembly flip + slide in
pivot = Vector((Lo / 2, yc, t / 2 + Ti / 2))
asm = bpy.data.objects.new("Assembly", None)
sc.collection.objects.link(asm)
asm.location = pivot
bpy.context.view_layer.update()
for ob in (jacket, fob):
    mw = ob.matrix_world.copy()
    ob.parent = asm
    ob.matrix_parent_inverse = asm.matrix_world.inverted()
    ob.matrix_world = mw
asm.rotation_euler = (0, 0, 0); asm.keyframe_insert("rotation_euler", frame=FLIP0)
asm.rotation_euler = (math.pi, 0, 0); asm.keyframe_insert("rotation_euler", frame=FLIP1)

x_home = fob.location.x
fob.location.x = x_home + 80; fob.keyframe_insert("location", index=0, frame=SLIDE0)
fob.location.x = x_home; fob.keyframe_insert("location", index=0, frame=SLIDE1)
for f, hide in ((0, True), (FLIP1, True), (FLIP1 + 1, False)):
    fob.hide_render = hide; fob.hide_viewport = hide
    fob.keyframe_insert("hide_render", frame=f); fob.keyframe_insert("hide_viewport", frame=f)

# ---------------------------------------------------------------- stage, lights, camera
bpy.ops.mesh.primitive_plane_add(size=2000, location=(0, 0, -1.8))
ground = bpy.context.active_object; ground.name = "Ground"
ground.data.materials.append(material("Ground", (0.11, 0.115, 0.125), 0.0, 0.85))
# world: the camera sees a darker backdrop, while reflections and ambient light still see a
# brighter studio grey (keeps the metal from going dull)
world = bpy.data.worlds.new("World"); sc.world = world; world.use_nodes = True
wn, wl = world.node_tree.nodes, world.node_tree.links
bg_cam = wn["Background"]; bg_cam.inputs[0].default_value = (0.13, 0.135, 0.15, 1); bg_cam.inputs[1].default_value = 1.0
bg_env = wn.new("ShaderNodeBackground"); bg_env.inputs[0].default_value = (0.50, 0.53, 0.58, 1); bg_env.inputs[1].default_value = 0.45
lp = wn.new("ShaderNodeLightPath"); mix = wn.new("ShaderNodeMixShader")
out = wn["World Output"]
wl.new(lp.outputs["Is Camera Ray"], mix.inputs[0])
wl.new(bg_env.outputs[0], mix.inputs[1]); wl.new(bg_cam.outputs[0], mix.inputs[2])
wl.new(mix.outputs[0], out.inputs["Surface"])

target = bpy.data.objects.new("CamTarget", None); sc.collection.objects.link(target)
target.location = (22, yc, 4)
# three-point lighting with large soft area lights; the rim light sits behind the part, low,
# so the folded edges and the far walls pick up bright highlights against the dark backdrop
for name, loc, size, E, col, spread in (
        ("Key",  (60, yc - 170, 190), 140, 1.1, (1.00, 0.95, 0.88), 70),
        ("Fill", (200, yc + 90, 70), 180, 0.45, (0.82, 0.88, 1.00), 90),
        ("Rim",  (-150, yc + 110, 60), 80, 3.0, (1.00, 1.00, 1.00), 40),
        ("Top",  (25, yc, 260), 110, 0.35, (1.00, 1.00, 1.00), 60)):
    d = (Vector(loc) - target.location).length
    ld = bpy.data.lights.new(name, "AREA"); ld.shape = "DISK"; ld.size = size
    ld.energy = E * 4 * math.pi * d * d / 4.0; ld.color = col
    ld.spread = math.radians(spread)          # keep the light on the part, off the floor
    lo = bpy.data.objects.new(name, ld); lo.location = loc; sc.collection.objects.link(lo)
    tl = lo.constraints.new("TRACK_TO"); tl.target = target
    tl.track_axis = "TRACK_NEGATIVE_Z"; tl.up_axis = "UP_Y"
cd = bpy.data.cameras.new("Camera"); cd.lens = 38; cd.clip_start = 1; cd.clip_end = 5000
cam = bpy.data.objects.new("Camera", cd); sc.collection.objects.link(cam); sc.camera = cam
cam.location = (150, yc - 120, 125)
tc = cam.constraints.new("TRACK_TO"); tc.target = target
tc.track_axis = "TRACK_NEGATIVE_Z"; tc.up_axis = "UP_Y"
# slow push-in on the final slide
for f, loc in ((0, (150, yc - 120, 125)), (FLIP1, (150, yc - 120, 125)), (END, (125, yc - 95, 85))):
    cam.location = loc; cam.keyframe_insert("location", frame=f)

# ---------------------------------------------------------------- captions (parented to camera)
txt_mat = material("Caption", (1, 1, 1), 0.0, 1.0, emission=(1, 1, 1))
caps = [(0, 14, "Flat blank: 0.5 mm 304 stainless, inside face up")] + captions + [
    (FLIP0, SLIDE0 - 2, "Finished jacket – flip upright"),
    (SLIDE0, END, "Keyfob slides in: 0.15 mm/side clearance + spring fingers")]
for i, (f0, f1, s) in enumerate(caps):
    cu = bpy.data.curves.new(f"cap{i}", "FONT"); cu.body = s; cu.size = 2.6
    ob = bpy.data.objects.new(f"Caption_{i}", cu); ob.data.materials.append(txt_mat)
    sc.collection.objects.link(ob); ob.parent = cam
    ob.location = (-44, -24, -100)
    for f, hide in ((0, True), (f0, False), (f1 + 1, True)):
        if f == 0 and f0 == 0: hide = False
        ob.hide_render = hide; ob.hide_viewport = hide
        ob.keyframe_insert("hide_render", frame=f); ob.keyframe_insert("hide_viewport", frame=f)

# ---------------------------------------------------------------- render settings
for eng in ("BLENDER_EEVEE_NEXT", "BLENDER_EEVEE"):
    try:
        sc.render.engine = eng; break
    except TypeError:
        pass
sc.render.resolution_x, sc.render.resolution_y = 1280, 720
# dark outlines on every sheet edge, fold crease and silhouette (jacket + fob only)
sc.render.use_freestyle = True
sc.render.line_thickness_mode = "ABSOLUTE"; sc.render.line_thickness = 1.1
fs = bpy.context.view_layer.freestyle_settings
fs.crease_angle = math.radians(120)
ls = fs.linesets[0] if fs.linesets else fs.linesets.new("Edges")
ls.select_by_collection = True; ls.collection = outlined
ls.select_silhouette = ls.select_border = ls.select_crease = True
if ls.linestyle is None:
    ls.linestyle = bpy.data.linestyles.new("Outline")
ls.linestyle.color = (0.02, 0.02, 0.025); ls.linestyle.thickness = 1.1
try:                                              # a little more tonal contrast
    sc.view_settings.view_transform = "AgX"
    sc.view_settings.look = "AgX - Medium High Contrast"
except TypeError:
    pass
sc.render.resolution_percentage = 100
try:
    sc.render.image_settings.media_type = "VIDEO"
except Exception:
    pass
sc.render.image_settings.file_format = "FFMPEG"
sc.render.ffmpeg.format = "MPEG4"
sc.render.ffmpeg.codec = "H264"
sc.render.ffmpeg.constant_rate_factor = "HIGH"
sc.render.filepath = os.path.join(MEDIA, "keyfob_jacket_fold.mp4")

# ---------------------------------------------------------------- exports (final, upright state)
sc.frame_set(END)
for ob, fn in ((jacket, "jacket_folded.stl"), (fob, "fob_in_jacket.stl")):
    bpy.ops.object.select_all(action="DESELECT")
    ob.hide_viewport = False; ob.select_set(True); bpy.context.view_layer.objects.active = ob
    bpy.ops.wm.stl_export(filepath=os.path.join(STL_DIR, fn), export_selected_objects=True, apply_modifiers=True)
sc.frame_set(0)
bpy.context.preferences.filepaths.save_version = 0   # no .blend1 backups
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(BLEND_DIR, "keyfob_jacket_fold.blend"))
print("saved blend")

if "--render" in args:
    bpy.ops.render.render(animation=True)
if "--stills" in args:
    try:
        sc.render.image_settings.media_type = "IMAGE"
    except Exception:
        pass
    sc.render.image_settings.file_format = "PNG"
    for f in (0, 40, 80, 128, 170, 230, 262, FLIP1 - 15, SLIDE0 + 30, END):
        sc.frame_set(f)
        sc.render.filepath = os.path.join(BUILD, "stills", f"frame_{f:03d}.png")
        bpy.ops.render.render(write_still=True)
        if f == SLIDE0 + 30:
            import shutil; shutil.copy(sc.render.filepath, os.path.join(MEDIA, "preview.png"))
