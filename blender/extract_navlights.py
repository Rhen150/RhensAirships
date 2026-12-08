"""
Pulls the owner's navigation lights out of their LTAK scene into blender/source/NavLights.blend
(meshes in each light's own axes, split into housing and lens) and blender/source/navlights.json
(where each light sits and which way it faces, Blender world, for tools/testcraft/build_test11.py).

Run headless on the owner's scene; it never saves that file:

    blender --background "<path>/LTAK_Parts_002.blend" --python blender/extract_navlights.py

The scene (2026-10-06) has three light kinds, each a mesh with a housing and a lens:
- NavLight_Red / NavLight_Green: the sidelights, wing tips and tail-fin tips (Cube.014 / Cube.012),
  material slot 1 the lens.
- FrontNavLight_225 / RearNavLight_135: the white lights at nose, tail and fin tips (Cylinder.064 /
  .063), one material: the lens is the dome on the part's +Z (faces whose centre is above
  LENS_Z), the rest the housing.
- AntiCollisionNavLight_225: the red flashing beacons, top and bottom (Cylinder.065), slot 1 the lens.
"""
import json
import os

import bmesh
import bpy

HERE = os.path.dirname(os.path.abspath(__file__))
OUT_BLEND = os.path.join(HERE, "source", "NavLights.blend")
OUT_JSON = os.path.join(HERE, "source", "navlights.json")

# Source object (any user of the mesh), game kind, and how to split the lens off.
KINDS = {
    "NavRed": ("NavLight_Red", "slot"),
    "NavGreen": ("NavLight_Green", "slot"),
    "NavWhiteFwd": ("FrontNavLight_225", "dome"),
    "NavWhiteAft": ("RearNavLight_135", "dome"),
    "Beacon": ("AntiCollisionNavLight_225", "slot"),
}
LENS_Z = 0.0


def split(src, how, name):
    """Two new meshes from src's mesh: the housing and the lens."""
    meshes = []
    for lens in (False, True):
        bm = bmesh.new()
        bm.from_mesh(src.data)
        if how == "slot":
            drop = [f for f in bm.faces if (f.material_index == 1) != lens]
        else:
            drop = [f for f in bm.faces if (f.calc_center_median().z > LENS_Z) != lens]
        bmesh.ops.delete(bm, geom=drop, context="FACES")
        me = bpy.data.meshes.new(f"LTAK_{name}_{'Lens' if lens else 'Housing'}")
        bm.to_mesh(me)
        bm.free()
        me.materials.clear()
        meshes.append(me)
    return meshes


def main():
    made = []
    layout = []
    kind_of = {}
    for kind, (obj_name, how) in KINDS.items():
        src = bpy.data.objects[obj_name]
        made += split(src, how, kind)
        kind_of[src.data.name] = kind
    for o in bpy.data.objects:
        if o.type != "MESH" or o.data.name not in kind_of:
            continue
        m = o.matrix_world
        layout.append({
            "name": o.name,
            "kind": kind_of[o.data.name],
            "origin": [round(c, 5) for c in m.translation],
            "X": [round(c, 5) for c in m.col[0][:3]],
            "Z": [round(c, 5) for c in m.col[2][:3]],
        })
    bpy.data.libraries.write(OUT_BLEND, set(made), fake_user=True)
    with open(OUT_JSON, "w", encoding="utf-8") as fh:
        json.dump({"source": os.path.basename(bpy.data.filepath), "lights": layout}, fh, indent=1)
    print(f"NAVLIGHTS wrote {len(made)} meshes to {OUT_BLEND} and {len(layout)} lights to {OUT_JSON}")


main()
