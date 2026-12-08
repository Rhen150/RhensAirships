"""
Builds the placeholder art for the Airships mod, headless:

    blender --background --factory-startup --python blender/build_placeholders.py

Writes src/Airships/Meshes/Airships_MeshAtlas.glb and src/Airships/Textures/*.png, and prints
the envelope's measured volume so EnvelopeMath.ShapeFill can be checked against it.

KSA's atlas contract (see KSArmory docs/KSA-MODDING-NOTES.md): the glTF MESH name is the global
asset Id, node transforms are ignored so geometry is baked, file axes are part axes (export with
Y-up OFF), and +X is the part's forward axis. These are placeholders the owner will replace.
"""
import json
import math
import os
import sys

import bmesh
import bpy
import mathutils

HERE = os.path.dirname(os.path.abspath(__file__))
MOD = os.path.normpath(os.path.join(HERE, "..", "src", "Airships"))
MESHES = os.path.join(MOD, "Meshes")
TEXTURES = os.path.join(MOD, "Textures")

LENGTH = 20.0      # must match EnvelopeMath.BaseLengthM
DIAMETER = 5.0     # must match EnvelopeMath.BaseDiameterM
NOSE = 0.4         # share of the length ahead of the widest station


def envelope_radius(x):
    """Classic airship hull: an elliptical nose, a long tapering tail. x runs -L/2 (tail) to +L/2."""
    r = DIAMETER / 2.0
    widest = LENGTH / 2.0 - NOSE * LENGTH
    if x >= widest:
        a = LENGTH / 2.0 - widest
        u = (x - widest) / a
        return r * math.sqrt(max(0.0, 1.0 - u * u))
    a = widest + LENGTH / 2.0
    u = (widest - x) / a
    return r * max(0.0, 1.0 - u ** 1.8) ** 0.5


def build_envelope(name, stations=48, segments=32, points=12):
    bm = bmesh.new()
    rings = []
    xs = [LENGTH / 2.0 - LENGTH * (1 - math.cos(math.pi * i / stations)) / 2.0 for i in range(stations + 1)]
    nose = bm.verts.new((xs[0], 0.0, 0.0))
    tail = bm.verts.new((xs[-1], 0.0, 0.0))
    for x in xs[1:-1]:
        r = envelope_radius(x)
        rings.append([bm.verts.new((x, r * math.cos(2 * math.pi * j / segments),
                                    r * math.sin(2 * math.pi * j / segments))) for j in range(segments)])
    for j in range(segments):
        k = (j + 1) % segments
        bm.faces.new((nose, rings[0][k], rings[0][j]))
        bm.faces.new((tail, rings[-1][j], rings[-1][k]))
    for a, b in zip(rings, rings[1:]):
        for j in range(segments):
            k = (j + 1) % segments
            bm.faces.new((a[j], a[k], b[k], b[j]))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    volume = bm.calc_volume()

    # The four tail fins, baked into the same mesh; their control surfaces are separate meshes
    # the mod swings (see ENVELOPE_FINS below and EnvelopeFlaps.cs).
    add_fins(bm)

    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    for p in me.polygons:
        p.use_smooth = True
    obj = bpy.data.objects.new(name, me)
    bpy.context.collection.objects.link(obj)
    return obj, volume


# Tail fins and their control surfaces: the owner's shapes from LTAK_Parts_001.blend, saved to
# blender/source/EnvelopeFins.blend at envelope scale 1 in part axes. LTAK_Fin is the fixed fin
# (swept leading edge, span along -Z), baked into the envelope four times, turned 90 degrees apart
# about +X. LTAK_Flap is the control surface with its hinge at the origin (leading edge, root end)
# and its span along +Y; the mod swings it about FIN_HINGE (EnvelopeFlaps.cs Hinge).
ENVELOPE_FINS = os.path.join(HERE, "source", "EnvelopeFins.blend")
FIN_HINGE = (-9.2366, 0.6373, 0.0)
_fin_meshes = {}


def fin_mesh(key):
    if not _fin_meshes:
        with bpy.data.libraries.load(ENVELOPE_FINS) as (src, dst):
            dst.meshes = ["LTAK_Fin", "LTAK_Flap"]
        _fin_meshes.update(zip(("Fin", "Flap"), dst.meshes))
    return _fin_meshes[key]


def add_fins(bm):
    """Joins the four fixed fins into bm."""
    for ang in (0, 90, 180, 270):
        tmp = bmesh.new()
        tmp.from_mesh(fin_mesh("Fin"))
        bmesh.ops.rotate(tmp, verts=tmp.verts, cent=(0, 0, 0),
                         matrix=mathutils.Matrix.Rotation(math.radians(ang), 3, "X"))
        me = bpy.data.meshes.new("fin_tmp")
        tmp.to_mesh(me)
        tmp.free()
        bm.from_mesh(me)
        bpy.data.meshes.remove(me)


def build_flap(name, points=12):
    me = fin_mesh("Flap").copy()
    me.name = name
    obj = bpy.data.objects.new(name, me)
    bpy.context.collection.objects.link(obj)
    return obj



GONDOLA = (3.0, 1.6, 1.4)   # length X, width Y, height Z; must match AirshipsGameData.xml


def build_box(name, size):
    bm = bmesh.new()
    res = bmesh.ops.create_cube(bm, size=1.0)
    for v in res["verts"]:
        v.co = (v.co.x * size[0], v.co.y * size[1], v.co.z * size[2])
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    obj = bpy.data.objects.new(name, me)
    bpy.context.collection.objects.link(obj)
    uv = me.uv_layers.new(name="UVMap")
    for loop in me.loops:
        co = me.vertices[loop.vertex_index].co
        uv.data[loop.index].uv = (co.x / size[0] + 0.5, co.z / size[2] + 0.5)
    return obj


FANS = {"Airships_FanE120": 1.25, "Airships_FanE460": 4.66}   # duct inner diameter, m


def build_fan(name, diameter, segments=32):
    """A duct ring, a hub and three struts, axis along X. Thrust is +X, so the hub's cone faces +X."""
    r = diameter / 2.0
    wall = max(0.04, 0.06 * diameter)
    length = 0.55 * diameter
    bm = bmesh.new()

    def ring(radius, x):
        return [bm.verts.new((x, radius * math.cos(2 * math.pi * j / segments),
                              radius * math.sin(2 * math.pi * j / segments))) for j in range(segments)]

    def band(a, b, flip=False):
        for j in range(segments):
            k = (j + 1) % segments
            quad = (a[j], a[k], b[k], b[j])
            bm.faces.new(tuple(reversed(quad)) if flip else quad)

    x0, x1 = -length / 2.0, length / 2.0
    outer0, outer1 = ring(r + wall, x0), ring(r + wall, x1)
    inner0, inner1 = ring(r, x0), ring(r, x1)
    band(outer0, outer1)
    band(inner0, inner1, flip=True)
    band(inner0, outer0, flip=True)
    band(inner1, outer1)

    hub_r = 0.18 * r
    h0, h1 = ring(hub_r, x0 * 0.8), ring(hub_r, x1 * 0.6)
    band(h0, h1)
    tip = bm.verts.new((x1 * 0.6 + hub_r * 1.5, 0.0, 0.0))
    tail = bm.verts.new((x0 * 0.8, 0.0, 0.0))
    for j in range(segments):
        k = (j + 1) % segments
        bm.faces.new((h1[j], h1[k], tip))
        bm.faces.new((h0[k], h0[j], tail))

    for ang in (90, 210, 330):
        c, sn = math.cos(math.radians(ang)), math.sin(math.radians(ang))
        res = bmesh.ops.create_cube(bm, size=1.0)
        for v in res["verts"]:
            lx, ly, lz = v.co
            radial = hub_r + (ly + 0.5) * (r - hub_r)
            tang = lz * wall
            v.co = (lx * wall * 2.0, radial * c - tang * sn, radial * sn + tang * c)

    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    obj = bpy.data.objects.new(name, me)
    bpy.context.collection.objects.link(obj)
    uv = me.uv_layers.new(name="UVMap")
    for loop in me.loops:
        co = me.vertices[loop.vertex_index].co
        uv.data[loop.index].uv = (co.x / length + 0.5, (math.atan2(co.z, co.y) / (2 * math.pi)) + 0.5)
    return obj


WINGS = os.path.join(HERE, "wings.json")


def naca_half_thickness(x, t):
    """NACA four-digit symmetric section, closed trailing edge: half thickness at chord fraction x."""
    return 5.0 * t * (0.2969 * math.sqrt(x) - 0.1260 * x - 0.3516 * x ** 2 + 0.2843 * x ** 3 - 0.1036 * x ** 4)


def build_wing(name, w, points=24):
    """
    Lofts a NACA 00xx section from root to tip of one trapezoidal panel. Root at y=0, span along +Y,
    chord along X with the leading edge toward +X, the root chord centred on the origin.
    """
    span, cr, ct = w["span"], w["rootChord"], w["tipChord"]
    tan_le = math.tan(math.radians(w["sweepDeg"]))
    t = w["thickness"]
    xs = [(1 - math.cos(math.pi * i / points)) / 2 for i in range(points + 1)]   # 0 = LE, 1 = TE

    bm = bmesh.new()
    stations = []
    for y, c in ((0.0, cr), (span, ct)):
        le = cr / 2.0 - y * tan_le
        upper = [bm.verts.new((le - x * c, y, naca_half_thickness(x, t) * c)) for x in xs]
        lower = [bm.verts.new((le - x * c, y, -naca_half_thickness(x, t) * c)) for x in xs[1:-1]]
        stations.append(upper + list(reversed(lower)))   # LE -> TE on top, back along the bottom
    a, b = stations
    n = len(a)
    for j in range(n):
        k = (j + 1) % n
        bm.faces.new((a[j], a[k], b[k], b[j]))
    bm.faces.new(list(reversed(a)))
    bm.faces.new(b)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    for poly in me.polygons:
        poly.use_smooth = len(poly.vertices) == 4
    obj = bpy.data.objects.new(name, me)
    bpy.context.collection.objects.link(obj)
    uv = me.uv_layers.new(name="UVMap")
    for loop in me.loops:
        co = me.vertices[loop.vertex_index].co
        uv.data[loop.index].uv = (co.x / cr + 0.5, co.y / span)
    return obj


SLOTS = 32   # must match ProcWing.SlotCount


def build_slot(name, segments=16):
    """
    Spare capacity for one procedural wing: a flat grid the mod overwrites at runtime with the
    real wing, so only its vertex and index counts matter (>= WingMesh.VertexCount / IndexCount).
    """
    bm = bmesh.new()
    bmesh.ops.create_grid(bm, x_segments=segments, y_segments=segments, size=1.0)
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    obj = bpy.data.objects.new(name, me)
    bpy.context.collection.objects.link(obj)
    uv = me.uv_layers.new(name="UVMap")
    for loop in me.loops:
        co = me.vertices[loop.vertex_index].co
        uv.data[loop.index].uv = (co.x * 0.5 + 0.5, co.y * 0.5 + 0.5)
    return obj


def build_tank(name, length=1.3, diameter=1.25, segments=24):
    """A capped cylinder along X."""
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, segments=segments, radius1=diameter / 2, radius2=diameter / 2,
                          depth=length)
    bmesh.ops.rotate(bm, verts=bm.verts, cent=(0, 0, 0),
                     matrix=__import__("mathutils").Matrix.Rotation(math.radians(90), 3, "Y"))
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    obj = bpy.data.objects.new(name, me)
    bpy.context.collection.objects.link(obj)
    uv = me.uv_layers.new(name="UVMap")
    for loop in me.loops:
        co = me.vertices[loop.vertex_index].co
        uv.data[loop.index].uv = (co.x / length + 0.5, (math.atan2(co.z, co.y) / (2 * math.pi)) + 0.5)
    return obj


def box_uv(me, scale=0.25):
    """Replaces a mesh's UVs with a box projection: each face mapped on the plane its normal is
    most nearly along. The textures are flat colours, so the layout does not matter, but KSA's
    shader builds each pixel's normal-map frame from UV derivatives and a face with zero UV area
    gets a garbage frame (see cylinder_uv): the owner's models came with many such faces (no
    unwrap, or collapsed islands), up to every face of the gondola cap and the struts."""
    while me.uv_layers:
        me.uv_layers.remove(me.uv_layers[0])
    uv = me.uv_layers.new(name="UVMap")
    for poly in me.polygons:
        nx, ny, nz = (abs(c) for c in poly.normal)
        for li in poly.loop_indices:
            x, y, z = me.vertices[me.loops[li].vertex_index].co
            u, v = (y, z) if nx >= ny and nx >= nz else (x, z) if ny >= nz else (x, y)
            uv.data[li].uv = (u * scale + 0.5, v * scale + 0.5)


def cylinder_uv(obj):
    """Wraps the envelope's UVs around X; the texture is a flat colour, so any sane layout will do.

    Replaces any UV layer already there. The baked-in fins bring their own layer, and with the hull's
    added as a second one the exported TEXCOORD_0 was the fins' map, with every hull triangle at
    (0, 0). KSA builds the normal-map frame from UV derivatives (SharedFrag.glsl cotangent_frame,
    which warns it fails without UVs): zero-area UVs gave each pixel a garbage frame, and the hull
    shimmered with speckles and crawling stripes from 2026-10-04 on. The fins' own UVs go too; the
    flat texture does not need them."""
    me = obj.data
    while me.uv_layers:
        me.uv_layers.remove(me.uv_layers[0])
    uv = me.uv_layers.new(name="UVMap")
    for loop in me.loops:
        x, y, z = me.vertices[loop.vertex_index].co
        uv.data[loop.index].uv = ((x / LENGTH) + 0.5, (math.atan2(z, y) / (2 * math.pi)) + 0.5)


LIFT_POD = os.path.join(HERE, "source", "LiftPod.blend")
LIFT_POD_PIECES = ("Strut", "Nacelle", "LiftSpinner", "LiftBlade", "PropSpinner", "PropBlade")

# The owner halved the whole pod after the first flight (2026-10-04), strut included. Strut,
# nacelle and spinners are baked about the tilt pivot and each blade about its own hinge, so
# scaling every one about its origin, with LiftPodPart halving the hinge offsets, shrinks the pod
# about the pivot. Tip radii printed below feed LiftPodSpec.
POD_SCALE = 0.375  # the owner's model is at twice game size, and the pod at 75% of that
POD_SCALED = ("Strut", "Nacelle", "LiftSpinner", "LiftBlade", "PropSpinner", "PropBlade")
BLADE_HINGE = {"LiftBlade": (-0.0106, -1.1227, -2.1622), "PropBlade": (0.3661, 0.0, 2.1156)}


def load_lift_pod():
    """
    The owner's LTAK lift pod, one mesh per moving piece. blender/source/LiftPod.blend holds them
    already baked into part axes (+X forward, +Z up, strut toward -Y): the tilt pivot is the origin
    for the strut, nacelle and spinners, and each blade sits on its own hinge. lift_pod.json beside
    it records the hinges and axes LiftPodPart.cs uses.
    """
    with bpy.data.libraries.load(LIFT_POD) as (src, dst):
        dst.meshes = ["LTAK_" + k for k in LIFT_POD_PIECES]
    objs = []
    for key, me in zip(LIFT_POD_PIECES, dst.meshes):
        if key in POD_SCALED:
            for v in me.vertices:
                v.co *= POD_SCALE
            if key in BLADE_HINGE:
                hx, hy, _ = (POD_SCALE * c for c in BLADE_HINGE[key])
                tip = max(math.hypot(hx + v.co.x, hy + v.co.y) for v in me.vertices)
                print(f"AIRSHIPS {key} at {POD_SCALE}, tip radius {tip:.3f} m")
        for suffix in ("", "_VM"):
            m = me.copy()
            m.name = "Airships_LiftPod_" + key + suffix
            obj = bpy.data.objects.new(m.name, m)
            bpy.context.collection.objects.link(obj)
            objs.append(obj)
    return objs


NEW_PARTS_SCALE = 0.5  # the owner models at twice game size
NEW_PARTS = {
    # file in blender/source: (source mesh, game mesh) pairs. Baked in LTAK_Parts_001.blend from the
    # owner's 2026-10-05 layout (new_parts.json beside them records hinges and axes):
    # - lift rotor: origin on the shaft at the blades' hinge height, +X forward, +Z up (thrust);
    #   the blade sits in part orientation on its own hinge, the others 120 deg on about Z.
    # - pusher: origin on the swing pivot at the strut's end, +X the shaft (thrust), +Z the swing
    #   axis; the blade sits in part orientation on its own hinge, the others 60 deg on about X.
    # - strut: in its pusher's axes, the pusher end at the origin, the hull end at far_end.
    "LiftRotor.blend": (("LTAK_LR_Motor", "Airships_LiftRotor_Motor"), ("LTAK_LR_Spinner", "Airships_LiftRotor_Spinner"),
                        ("LTAK_LR_Blade", "Airships_LiftRotor_Blade")),
    "PusherProp.blend": (("LTAK_PP_Nacelle", "Airships_Pusher_Nacelle"), ("LTAK_PP_Spinner", "Airships_Pusher_Spinner"),
                         ("LTAK_PP_Blade", "Airships_Pusher_Blade")),
    "PropStruts.blend": (("LTAK_Strut_Front", "Airships_PropStrut"),),
    # The owner's wing panels: origin at the root's mid-chord, +X the root chord toward the
    # leading edge, +Z up off the panel; the left spans +Y, the right -Y.
    "LtakWings.blend": (("LTAK_Wing_L", "Airships_LtakWing_L"), ("LTAK_Wing_R", "Airships_LtakWing_R")),
    # The owner's navigation lights (LTAK_Parts_002.blend, blender/extract_navlights.py): each in
    # its own axes, +Z the way the lens faces; housing and lens apart so the lens can glow.
    "NavLights.blend": (("LTAK_NavRed_Housing", "Airships_NavRed_Housing"), ("LTAK_NavRed_Lens", "Airships_NavRed_Lens"), ("LTAK_NavGreen_Housing", "Airships_NavGreen_Housing"), ("LTAK_NavGreen_Lens", "Airships_NavGreen_Lens"), ("LTAK_NavWhiteFwd_Housing", "Airships_NavWhiteFwd_Housing"), ("LTAK_NavWhiteFwd_Lens", "Airships_NavWhiteFwd_Lens"), ("LTAK_NavWhiteAft_Housing", "Airships_NavWhiteAft_Housing"), ("LTAK_NavWhiteAft_Lens", "Airships_NavWhiteAft_Lens"), ("LTAK_Beacon_Housing", "Airships_Beacon_Housing"), ("LTAK_Beacon_Lens", "Airships_Beacon_Lens")),
}


def load_new_parts():
    """The owner's separate lift rotor, pusher propeller and its strut, at game size."""
    objs = []
    for fn, pairs in NEW_PARTS.items():
        with bpy.data.libraries.load(os.path.join(HERE, "source", fn)) as (src, dst):
            dst.meshes = [s for s, _ in pairs]
        for (_, game), me in zip(pairs, dst.meshes):
            for v in me.vertices:
                v.co *= NEW_PARTS_SCALE
            for suffix in ("", "_VM"):
                m = me.copy()
                m.name = game + suffix
                obj = bpy.data.objects.new(m.name, m)
                bpy.context.collection.objects.link(obj)
                objs.append(obj)
    return objs


LANDING_GEAR = os.path.join(HERE, "source", "LandingGear.blend")
# FloodLens: the owner's floodlight on the fairing's front (LTAK_Parts_002.blend, 2026-10-06;
# blender/extract_gear_flood.py), its own mesh so it can glow.
LANDING_GEAR_PIECES = ("Fairing", "HydSleeve", "Rod", "Carriage", "WheelF", "WheelR", "Door", "SuspSleeve", "SuspRod",
                       "FloodLens")
GEAR_SCALE = 0.5  # as the pod: the owner models at twice game size


def load_landing_gear():
    """
    The owner's LTAK landing gear, one mesh per moving piece, in part axes about each piece's own
    pivot (blender/source/LandingGear.blend, from the GearRig in LTAK_Parts_001.blend). Where the
    pieces sit and how they move is in landing_gear.json, baked to KSA's animation format by
    build_gear_anim.py.
    """
    with bpy.data.libraries.load(LANDING_GEAR) as (src, dst):
        dst.meshes = ["LTAK_Gear_" + k for k in LANDING_GEAR_PIECES]
    objs = []
    for key, me in zip(LANDING_GEAR_PIECES, dst.meshes):
        for v in me.vertices:
            v.co *= GEAR_SCALE
        for suffix in ("", "_VM"):
            m = me.copy()
            m.name = "Airships_Gear_" + key + suffix
            obj = bpy.data.objects.new(m.name, m)
            bpy.context.collection.objects.link(obj)
            objs.append(obj)
    return objs


GONDOLA_PIECES = os.path.join(HERE, "source", "GondolaPieces.blend")
GONDOLA_KINDS = ("Cockpit", "Fuselage1x2", "Fuselage1x6", "Adapter1to2", "Fuselage2x6", "Fuselage2x2", "Cap")


def load_gondola():
    """The owner's gondola pieces, in part axes about their own origins, halved like the gear."""
    with bpy.data.libraries.load(GONDOLA_PIECES) as (src, dst):
        dst.meshes = ["LTAK_Gondola_" + k for k in GONDOLA_KINDS]
    objs = []
    for key, me in zip(GONDOLA_KINDS, dst.meshes):
        for v in me.vertices:
            v.co *= GEAR_SCALE
        for suffix in ("", "_VM"):
            m = me.copy()
            m.name = "Airships_Gondola" + key + suffix
            obj = bpy.data.objects.new(m.name, m)
            bpy.context.collection.objects.link(obj)
            objs.append(obj)
    return objs


TRIM_TANK = os.path.join(HERE, "source", "TrimTank.blend")


def load_trim_tank():
    """The owner's trim ballast tank (BallastTrimTank in LTAK_Parts_001.blend), part axes, halved."""
    with bpy.data.libraries.load(TRIM_TANK) as (src, dst):
        dst.meshes = ["LTAK_TrimTank"]
    me = dst.meshes[0]
    for v in me.vertices:
        v.co *= GEAR_SCALE
    objs = []
    for suffix in ("", "_VM"):
        m = me.copy()
        m.name = "Airships_TrimTank" + suffix
        obj = bpy.data.objects.new(m.name, m)
        bpy.context.collection.objects.link(obj)
        objs.append(obj)
    return objs


def solid_png(path, rgba, data=False):
    """A 4 x 4 solid texture. data=True (normal and ORM maps) marks it Non-Color, so the PNG carries
    no sRGB tag: KSA reading a tagged flat normal map as colour decoded 128 as 0.22, tilting the
    hull's normals into the per-pixel noise its derivative-built tangent frame then scattered."""
    img = bpy.data.images.new(os.path.basename(path), 4, 4, alpha=True)
    if data:
        img.colorspace_settings.name = "Non-Color"
    img.pixels = list(rgba) * 16
    img.filepath_raw = path
    img.file_format = "PNG"
    img.save()


def main():
    os.makedirs(MESHES, exist_ok=True)
    os.makedirs(TEXTURES, exist_ok=True)
    for o in list(bpy.data.objects):
        bpy.data.objects.remove(o, do_unlink=True)

    env, volume = build_envelope("Airships_Envelope")
    cylinder_uv(env)
    view, _ = build_envelope("Airships_Envelope_VM", stations=16, segments=12, points=6)
    cylinder_uv(view)

    gondola = build_box("Airships_Gondola", GONDOLA)
    gondola_view = build_box("Airships_Gondola_VM", GONDOLA)

    fans = []
    for fan_name, dia in FANS.items():
        fans.append(build_fan(fan_name, dia))
        fans.append(build_fan(fan_name + "_VM", dia, segments=12))

    with open(WINGS, encoding="utf-8") as f:
        planforms = json.load(f)["planforms"]
    extras = []
    for w in planforms:
        extras.append(build_wing("Airships_Wing" + w["id"], w))
        extras.append(build_wing("Airships_Wing" + w["id"] + "_VM", w, points=8))
    extras += [build_slot(f"Airships_WingSlot_{k:02d}") for k in range(SLOTS)]
    extras += [build_tank("Airships_WaterTank"), build_tank("Airships_WaterTank_VM", segments=10)]
    extras += [build_tank("Airships_DieselTank"), build_tank("Airships_DieselTank_VM", segments=10),
               build_tank("Airships_H2Tank", length=1.6, diameter=1.0),
               build_tank("Airships_H2Tank_VM", length=1.6, diameter=1.0, segments=10)]
    extras += [build_tank("Airships_LH2Cryotank", length=10.0, diameter=3.8),
               build_tank("Airships_LH2Cryotank_VM", length=10.0, diameter=3.8, segments=10)]
    for box_name, size in (("Airships_GensetA03", (1.4, 0.9, 0.9)), ("Airships_FuelCellPS200", (1.0, 0.8, 0.6)),
                           ("Airships_FuelCellStack", (1.6, 0.9, 0.9))):
        extras += [build_box(box_name, size), build_box(box_name + "_VM", size)]

    extras += load_lift_pod()
    extras += load_new_parts()
    extras += load_landing_gear()
    extras += load_gondola()
    extras += load_trim_tank()
    extras += [build_flap("Airships_EnvelopeFlap"), build_flap("Airships_EnvelopeFlap_VM", points=6)]
    print(f"AIRSHIPS fin hinge {FIN_HINGE[0]:.4f} {FIN_HINGE[1]:.4f}")

    mat = bpy.data.materials.new("Airships_Material")
    for o in [env, view, gondola, gondola_view] + fans + extras:
        o.data.materials.clear()
        o.data.materials.append(mat)

    solid_png(os.path.join(TEXTURES, "Airships_Diffuse.png"), (0.78, 0.76, 0.70, 1.0))
    solid_png(os.path.join(TEXTURES, "Airships_Normal.png"), (0.5, 0.5, 1.0, 1.0), data=True)
    # glTF ORM: R occlusion, G roughness, B metalness.
    solid_png(os.path.join(TEXTURES, "Airships_PBR.png"), (1.0, 0.75, 0.0, 1.0), data=True)
    # Navigation light lenses: colour and glow (Emissive), and the beacon's lens between flashes.
    for name, rgb in (("NavRed", (1.0, 0.05, 0.03)), ("NavGreen", (0.05, 1.0, 0.1)), ("NavWhite", (1.0, 1.0, 0.95)),
                      ("BeaconOff", (0.25, 0.03, 0.03))):
        solid_png(os.path.join(TEXTURES, f"Airships_{name}_Diffuse.png"), (*rgb, 1.0))
        if name != "BeaconOff":
            solid_png(os.path.join(TEXTURES, f"Airships_{name}_Emissive.png"), (*rgb, 1.0))
    # The gear floodlight's lens glows faintly: at full glow it dazzled, and the spot light does the lighting.
    solid_png(os.path.join(TEXTURES, "Airships_FloodLens_Emissive.png"), (0.12, 0.118, 0.11, 1.0))

    done = {env.data.name, view.data.name}
    for o in [gondola, gondola_view] + fans + extras:
        if o.type == "MESH" and o.data.name not in done:
            box_uv(o.data)
            done.add(o.data.name)

    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.export_scene.gltf(
        filepath=os.path.join(MESHES, "Airships_MeshAtlas.glb"),
        export_format="GLB",
        use_selection=True,
        export_yup=False,
        export_apply=True,
        export_materials="PLACEHOLDER",
        export_texcoords=True,
        export_normals=True,
    )
    fill = volume / (LENGTH * DIAMETER * DIAMETER)
    print(f"AIRSHIPS envelope volume {volume:.2f} m3, ShapeFill {fill:.4f}")


main()
sys.stdout.flush()
