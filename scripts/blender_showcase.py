"""Blender (bpy) side of scripts/render_showcase.py - run inside Blender:

    blender -b --factory-startup -P scripts/blender_showcase.py -- scene.json

Builds the scene from the exported PLY groups (metres, fixed frame: +X from the
LED to the screen, +Z up), one point light of the emitter's radius at the LED
die inside its snoot, a dim room, and renders every camera with Cycles.
"""
import json
import math
import sys

import bpy
from mathutils import Vector

scene_json = json.load(open(sys.argv[sys.argv.index("--") + 1]))

bpy.ops.wm.read_factory_settings(use_empty=True)
sc = bpy.context.scene
sc.render.engine = "CYCLES"
sc.cycles.device = "CPU"
sc.cycles.samples = int(scene_json["samples"])
sc.cycles.use_adaptive_sampling = True
sc.cycles.adaptive_threshold = 0.01
sc.cycles.use_denoising = False
sc.cycles.max_bounces = 6
sc.cycles.diffuse_bounces = 2
sc.cycles.glossy_bounces = 3
sc.cycles.transmission_bounces = 2
sc.cycles.sample_clamp_indirect = 4.0
sc.cycles.blur_glossy = 1.0
sc.render.resolution_x, sc.render.resolution_y = scene_json["resolution"]
sc.render.resolution_percentage = 100
sc.render.image_settings.file_format = "PNG"
try:
    sc.view_settings.view_transform = "AgX"
    sc.view_settings.look = "AgX - Medium High Contrast"
except TypeError:
    sc.view_settings.view_transform = "Filmic"
sc.view_settings.exposure = float(scene_json.get("exposure", 0.0))

# ---- a dim room: faint ambient so the unlit sides read, the LED does the rest
world = bpy.data.worlds.new("room")
sc.world = world
world.use_nodes = True
bg = world.node_tree.nodes["Background"]
bg.inputs[0].default_value = (0.012, 0.013, 0.016, 1.0)
bg.inputs[1].default_value = 1.0


def material(name, base, rough, metallic=0.0, spec=0.5):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    p = m.node_tree.nodes["Principled BSDF"]
    p.inputs["Base Color"].default_value = (*base, 1.0)
    p.inputs["Roughness"].default_value = rough
    p.inputs["Metallic"].default_value = metallic
    for key in ("Specular IOR Level", "Specular"):          # 4.0 renamed the input
        if key in p.inputs:
            p.inputs[key].default_value = spec
            break
    return m


MATS = {
    "black": material("black PETG", (0.012, 0.012, 0.013), 0.32, spec=0.5),
    "white": material("white PLA+", (0.78, 0.78, 0.76), 0.45, spec=0.4),
    "metal": material("steel", (0.62, 0.62, 0.64), 0.28, metallic=1.0),
    "alu": material("aluminium", (0.80, 0.80, 0.82), 0.38, metallic=1.0),
    "card": material("matte card", (0.86, 0.86, 0.84), 0.95, spec=0.2),
    "table": material("table", (0.055, 0.052, 0.05), 0.65, spec=0.3),
}

for group, path in scene_json["meshes"].items():
    bpy.ops.wm.ply_import(filepath=path)
    obj = bpy.context.selected_objects[0]
    obj.name = group
    obj.data.materials.clear()
    obj.data.materials.append(MATS[group])
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.shade_smooth()
    obj.data.use_auto_smooth = True                    # keep CAD edges crisp, curved faces smooth
    obj.data.auto_smooth_angle = math.radians(32.0)

bpy.ops.mesh.primitive_plane_add(size=4.0, location=(0.0, 0.0, scene_json["table_z"]))
table = bpy.context.active_object
table.name = "table"
table.data.materials.append(MATS["table"])

# ---- soft fill so the mechanism reads; light-linked so it never reaches the card
receivers = bpy.data.collections.new("fill receivers")
for ob in list(sc.collection.all_objects):
    if ob.type == "MESH" and ob.name != "card":
        receivers.objects.link(ob)
fd = bpy.data.lights.new("fill", type="AREA")
fd.shape = "DISK"
fd.size = 1.2
fd.energy = float(scene_json.get("fill_watts", 30.0))
fd.color = (0.85, 0.9, 1.0)
fo = bpy.data.objects.new("fill", fd)
fo.location = Vector((-0.35, -0.55, 0.9))
fo.rotation_euler = (Vector((0.0, 0.0, 0.0)) - fo.location).to_track_quat("-Z", "Y").to_euler()
sc.collection.objects.link(fo)
try:
    fo.light_linking.receiver_collection = receivers        # Blender >= 4.0, Cycles
except AttributeError:
    pass

# ---- optional haze along the light path: makes the beam and the shadow inside it visible
if float(scene_json.get("haze", 0.0)) > 0.0:
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(-0.02, 0.0, 0.07))
    hz = bpy.context.active_object
    hz.name = "haze"
    hz.scale = (0.56, 0.36, 0.25)
    hm = bpy.data.materials.new("haze")
    hm.use_nodes = True
    hn = hm.node_tree
    hn.nodes.remove(hn.nodes["Principled BSDF"])
    pv = hn.nodes.new("ShaderNodeVolumePrincipled")
    pv.inputs["Density"].default_value = float(scene_json["haze"])
    pv.inputs["Anisotropy"].default_value = 0.35
    hn.links.new(pv.outputs[0], hn.nodes["Material Output"].inputs["Volume"])
    hz.data.materials.append(hm)
    for attr in ("visible_shadow",):
        setattr(hz, attr, False)

# ---- the single light source: a 3 mm sphere light at the LED die (inside the snoot)
led = Vector(scene_json["led"])
ld = bpy.data.lights.new("LED", type="POINT")
ld.energy = float(scene_json.get("led_watts", 6.0))
ld.shadow_soft_size = float(scene_json["led_radius"])
ld.color = (1.0, 0.96, 0.90)
lo = bpy.data.objects.new("LED", ld)
lo.location = led
sc.collection.objects.link(lo)
# what the camera sees of the LED: a small glowing bead (camera rays only, casts nothing)
bpy.ops.mesh.primitive_uv_sphere_add(radius=float(scene_json["led_radius"]) * 1.2, location=led)
bead = bpy.context.active_object
em = bpy.data.materials.new("LED glow")
em.use_nodes = True
nt = em.node_tree
nt.nodes.clear()
e = nt.nodes.new("ShaderNodeEmission")
e.inputs[0].default_value = (1.0, 0.95, 0.88, 1.0)
e.inputs[1].default_value = 400.0
o = nt.nodes.new("ShaderNodeOutputMaterial")
nt.links.new(e.outputs[0], o.inputs[0])
bead.data.materials.append(em)
for attr in ("visible_diffuse", "visible_glossy", "visible_transmission", "visible_volume_scatter", "visible_shadow"):
    setattr(bead, attr, False)

# ---- glare on the LED (compositor)
sc.use_nodes = True
tree = sc.node_tree
for n in list(tree.nodes):
    tree.nodes.remove(n)
rl = tree.nodes.new("CompositorNodeRLayers")
gl = tree.nodes.new("CompositorNodeGlare")
gl.glare_type = "FOG_GLOW"
gl.quality = "HIGH"
gl.threshold = 1.2
gl.size = 7
comp = tree.nodes.new("CompositorNodeComposite")
tree.links.new(rl.outputs["Image"], gl.inputs["Image"])
tree.links.new(gl.outputs["Image"], comp.inputs["Image"])

# ---- cameras
for view in scene_json["views"]:
    cd = bpy.data.cameras.new(view["name"])
    cd.lens = float(view["lens"])
    cd.sensor_width = 36.0
    cd.clip_start = 0.01
    cam = bpy.data.objects.new(view["name"], cd)
    sc.collection.objects.link(cam)
    cam.location = Vector(view["location"])
    direction = Vector(view["target"]) - cam.location
    cam.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
    sc.camera = cam
    sc.render.filepath = f"{scene_json['outdir']}/{scene_json['prefix']}_{view['name']}.png"
    bpy.ops.render.render(write_still=True)
