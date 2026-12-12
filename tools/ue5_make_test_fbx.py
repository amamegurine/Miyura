# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: MPL-2.0
import bpy, sys, os, math, json
from mathutils import Vector, Euler

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
out_dir = os.path.abspath(argv[0] if argv else "build/ue5_test/assets")
os.makedirs(out_dir, exist_ok=True)

# sanity: the rule file must still contain the tokens we rely on
rules_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "rig", "presets", "naming_rules.json")
with open(rules_path, encoding="utf-8") as f:
    rules = json.load(f)
pats = {r["name"]: r["patterns"] for r in rules["rules"]}
assert "tok:hair" in pats["hair"] and "tok:skirt" in pats["skirt"], "naming rules changed; update tools/ue5_make_test_fbx.py"

bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.unit_settings.system = 'METRIC'
scene.unit_settings.scale_length = 0.01   # 1 BU = 1 cm, matches UE
scene.render.fps = 30
scene.frame_start, scene.frame_end = 1, 61

arm_data = bpy.data.armatures.new("TestArm")
arm = bpy.data.objects.new("TestArm", arm_data)
scene.collection.objects.link(arm)
bpy.context.view_layer.objects.active = arm
arm.select_set(True)
bpy.ops.object.mode_set(mode='EDIT')
eb = arm_data.edit_bones

def add(name, head, tail, parent=None):
    b = eb.new(name)
    b.head, b.tail = Vector(head), Vector(tail)
    if parent:
        b.parent = eb[parent]
    return b

add("Root", (0, 0, 0), (0, 0, 10))
add("Hips", (0, 0, 90), (0, 0, 100), "Root")
add("Spine", (0, 0, 100), (0, 0, 130), "Hips")
add("Head", (0, 0, 140), (0, 0, 165), "Spine")
# hair: 3 chains x 4 nodes, hanging down from the head (side/back)
for ci, (name, x, y) in enumerate((("A", -8, 6), ("B", 8, 6), ("C", 0, 10))):
    prev = "Head"
    for k in range(1, 5):
        nm = "Hair_%s_%d" % (name, k)
        z0 = 150 - (k - 1) * 8
        add(nm, (x, y, z0), (x, y, z0 - 8), prev)
        prev = nm
# skirt: 4 chains x 3 nodes around the hips
for ci, (name, x, y) in enumerate((("A", 12, 0), ("B", -12, 0), ("C", 0, 12), ("D", 0, -12))):
    prev = "Hips"
    for k in range(1, 4):
        nm = "Skirt_%s_%d" % (name, k)
        z0 = 88 - (k - 1) * 10
        add(nm, (x, y, z0), (x, y, z0 - 10), prev)
        prev = nm
bpy.ops.object.mode_set(mode='OBJECT')

# skinned mesh: three boxes, weights set by hand (Hips / Spine / Head)
def box(name, center, size, bone):
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=center)
    o = bpy.context.active_object
    o.name = name
    o.scale = size
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    vg = o.vertex_groups.new(name=bone)
    vg.add([v.index for v in o.data.vertices], 1.0, 'REPLACE')
    return o

parts = [box("MeshHips", (0, 0, 90), (28, 18, 20), "Hips"),
         box("MeshSpine", (0, 0, 118), (24, 14, 36), "Spine"),
         box("MeshHead", (0, 0, 152), (16, 16, 22), "Head")]
bpy.ops.object.select_all(action='DESELECT')
for p in parts:
    p.select_set(True)
bpy.context.view_layer.objects.active = parts[0]
bpy.ops.object.join()
mesh = bpy.context.active_object
mesh.name = "TestBody"
mod = mesh.modifiers.new("Armature", 'ARMATURE')
mod.object = arm
mesh.parent = arm

# animation: Hips translate + Head rotate over 60 frames
bpy.context.view_layer.objects.active = arm
bpy.ops.object.mode_set(mode='POSE')
act = bpy.data.actions.new("TestMove")
arm.animation_data_create().action = act
hips, head, spine = arm.pose.bones["Hips"], arm.pose.bones["Head"], arm.pose.bones["Spine"]
for b in (hips, head, spine):
    b.rotation_mode = 'XYZ'
for f in range(1, 62):
    t = (f - 1) / 60.0
    s = math.sin(t * 2 * math.pi)
    hips.location = (30 * s, 20 * t, 0)
    hips.keyframe_insert("location", frame=f)
    head.rotation_euler = Euler((0.0, 0.0, math.radians(35) * s), 'XYZ')
    head.keyframe_insert("rotation_euler", frame=f)
    spine.rotation_euler = Euler((math.radians(8) * s, 0.0, 0.0), 'XYZ')
    spine.keyframe_insert("rotation_euler", frame=f)
bpy.ops.object.mode_set(mode='OBJECT')

def export(path, types, anim):
    bpy.ops.object.select_all(action='DESELECT')
    for o in bpy.context.scene.objects:
        if o.type in types:
            o.select_set(True)
    bpy.ops.export_scene.fbx(filepath=path, use_selection=True, object_types=types,
        add_leaf_bones=False, bake_anim=anim, bake_anim_use_all_actions=False,
        bake_anim_use_nla_strips=False, bake_anim_simplify_factor=0.0, bake_anim_step=1.0,
        bake_anim_force_startend_keying=True, armature_nodetype='NULL',
        axis_forward='-Y', axis_up='Z', apply_scale_options='FBX_SCALE_NONE',
        mesh_smooth_type='FACE', use_armature_deform_only=False)

export(os.path.join(out_dir, "TestChar.fbx"), {'ARMATURE', 'MESH'}, False)
export(os.path.join(out_dir, "TestChar_Move.fbx"), {'ARMATURE'}, True)
print("MIYURA_FBX_OK", out_dir)
