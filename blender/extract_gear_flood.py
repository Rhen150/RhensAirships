"""
Takes the owner's landing gear fairing with its floodlight (LTAK_Parts_002.blend, 2026-10-06) into
blender/source/LandingGear.blend: LTAK_Gear_Fairing replaced by the new fairing without its lens,
and LTAK_Gear_FloodLens added (the faces with the FloodLight material), both turned into part axes
(+X forward: the scene's +Y) like the other gear pieces. The other gear meshes are kept as they are.

    blender --background "<copy of LTAK_Parts_002.blend>" --python blender/extract_gear_flood.py

Prints the lens's centre and facing in part axes (model scale) for AirshipsGameData.xml's spot light.
"""
import math
import os

import bmesh
import bpy
import mathutils

HERE = os.path.dirname(os.path.abspath(__file__))
GEAR = os.path.join(HERE, "source", "LandingGear.blend")
TURN = mathutils.Matrix.Rotation(-math.pi / 2.0, 4, "Z")   # scene +Y forward -> part +X


def part(src, slot, lens, name):
    bm = bmesh.new()
    bm.from_mesh(src.data)
    bmesh.ops.delete(bm, geom=[f for f in bm.faces if (f.material_index == slot) != lens], context="FACES")
    bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context="VERTS")
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    me.materials.clear()
    me.transform(TURN)
    return me


def main():
    src = bpy.data.objects["LandingGear_Fairing"]
    slot = [s.material.name if s.material else None for s in src.material_slots].index("FloodLight")
    fairing = part(src, slot, False, "LTAK_Gear_Fairing_new")
    lens = part(src, slot, True, "LTAK_Gear_FloodLens")
    c = sum((p.center * p.area for p in lens.polygons), mathutils.Vector()) / sum(p.area for p in lens.polygons)
    n = sum((p.normal * p.area for p in lens.polygons), mathutils.Vector()).normalized()

    with bpy.data.libraries.load(GEAR) as (s, d):
        d.meshes = [m for m in s.meshes if m != "LTAK_Gear_Fairing" and m != "LTAK_Gear_FloodLens"]
    kept = [m for m in d.meshes if m is not None]
    fairing.name = "LTAK_Gear_Fairing"
    bpy.data.libraries.write(GEAR, set(kept + [fairing, lens]), fake_user=True)
    print(f"GEARFLOOD wrote {len(kept) + 2} meshes; lens centre {[round(x, 4) for x in c]} facing {[round(x, 3) for x in n]}")
    # The owner's marker for the spot light (an empty), in the fairing's part axes, model scale:
    # AirshipsGameData.xml's Light Position is this halved with the gear.
    if (spot := bpy.data.objects.get("SpotlightPosition")) is not None:
        rel = TURN @ (src.matrix_world.inverted() @ spot.matrix_world)
        print(f"GEARFLOOD SpotlightPosition {[round(x, 4) for x in rel.translation]} model, "
              f"{[round(x * 0.5, 5) for x in rel.translation]} game (a position only; the spot shines along part +X)")


main()
