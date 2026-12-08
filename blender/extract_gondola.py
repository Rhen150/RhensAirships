"""
Pulls the owner's gondola layout out of their LTAK scene into
blender/source/gondola.json (pieces, their extents, the trim tanks and landing gear), for
tools/testcraft/build_test11.py. The envelope entries are kept from the existing gondola.json.

Run headless on a copy of the owner's scene; it never saves that file:

    blender --background "<copy of LTAK_Parts_002.blend>" --python blender/extract_gondola.py

Pieces are recognised by their object names (the owner's naming, with Blender's .001 suffixes):
1m_GondolaCockpit, 1mx2m_Fuselage, 1m2m_FuselageAdapter, 2mx6m_Fuselage, 2mx2m_Fuselage,
1mx6m_fuselage, 1m_FuselageCap. Trim tanks: BallastTrimTank (front, the one further along +Y)
and .001. Landing gear: LandingGear_Fairing (front, in the rig) and halfm_LandingGear.* (the
rear on the centre line, the side pair off it).
"""
import json
import os

import bpy

HERE = os.path.dirname(os.path.abspath(__file__))
OUT_BLEND = os.path.join(HERE, "source", "GondolaPieces.blend")
OUT_JSON = os.path.join(HERE, "source", "gondola.json")

KINDS = (("1m_GondolaCockpit", "Cockpit"), ("1mx2m_Fuselage", "Fuselage1x2"), ("1m2m_FuselageAdapter", "Adapter1to2"),
         ("2mx6m_Fuselage", "Fuselage2x6"), ("2mx2m_Fuselage", "Fuselage2x2"), ("1mx6m_fuselage", "Fuselage1x6"),
         ("1m_FuselageCap", "Cap"))


def kind_of(name):
    base = name.split(".")[0]
    for prefix, kind in KINDS:
        if base == prefix:
            return kind
    return None


def r(v):
    return [round(float(c), 6) for c in v]


def main():
    with open(OUT_JSON, encoding="utf-8") as fh:
        old = json.load(fh)
    pieces, meshes, extents = [], {}, {}
    for o in sorted(bpy.data.objects, key=lambda o: -o.matrix_world.translation.y):
        kind = kind_of(o.name)
        if o.type != "MESH" or kind is None:
            continue
        pieces.append({"object": o.name, "kind": kind, "translation": r(o.matrix_world.translation),
                       "rotation_wxyz": r(o.matrix_world.to_quaternion())})
        if kind not in meshes:
            me = o.data.copy()
            me.name = "LTAK_Gondola_" + kind
            me.materials.clear()
            meshes[kind] = me
            xs = [v.co for v in me.vertices]
            extents[kind] = [min(v.x for v in xs), min(v.y for v in xs), min(v.z for v in xs),
                             max(v.x for v in xs), max(v.y for v in xs), max(v.z for v in xs)]
    tanks = sorted((o for o in bpy.data.objects if o.name.split(".")[0] == "BallastTrimTank"),
                   key=lambda o: -o.matrix_world.translation.y)
    front_gear = bpy.data.objects["LandingGear_Fairing"].matrix_world.translation
    halves = [o.matrix_world.translation for o in bpy.data.objects if o.name.startswith("halfm_LandingGear")]
    rear = [g for g in halves if abs(g.x) < 0.5]
    side = [g for g in halves if abs(g.x) >= 0.5]

    out = dict(old)
    out["note"] = (old.get("note", "") + " 2026-10-06: re-extracted from LTAK_Parts_002.blend by "
                   "blender/extract_gondola.py (the owner's longer gondola).")
    out["pieces"] = pieces
    if os.environ.get("GONDOLA_MESHES") == "1":
        out["extents"] = {k: [e[1], -e[3], e[2], e[4], -e[0], e[5]] for k, e in extents.items()}
    out["trim_tanks"] = {"front": r(tanks[0].matrix_world.translation), "rear": r(tanks[1].matrix_world.translation)}
    out["landing_gear"] = {"front": r(front_gear), "rear": r(rear[0])}
    out["side_gear"] = [r(g) for g in sorted(side, key=lambda g: g.x)]
    # The piece meshes in GondolaPieces.blend are in part axes (+X forward); the scene's are in
    # Blender's (+Y forward). Only write them when asked, turned into part axes.
    if os.environ.get("GONDOLA_MESHES") == "1":
        import mathutils
        for me in meshes.values():
            me.transform(mathutils.Matrix.Rotation(-1.5707963267948966, 4, "Z"))
        bpy.data.libraries.write(OUT_BLEND, set(meshes.values()), fake_user=True)
    with open(OUT_JSON, "w", encoding="utf-8") as fh:
        json.dump(out, fh, indent=1)
    print(f"GONDOLA {len(pieces)} pieces, {len(meshes)} kinds; tanks {out['trim_tanks']}; gear {out['landing_gear']}; side {out['side_gear']}")


main()
