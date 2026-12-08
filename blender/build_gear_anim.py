"""
Writes the landing gear's deploy animation in the format KSA's KeyframeAnimationModule reads:

    python blender/build_gear_anim.py

Reads blender/source/landing_gear.json (baked from the owner's GearRig in LTAK_Parts_001.blend:
part axes, model scale, one sample per frame) and writes
src/Airships/Animations/Airships_Prefab_LandingGear_Anim.glb. KSA's KeyframeAnimationData only
moves a sub-part whose node is NOT animated itself but hangs under one that is (as in its own
landing leg: animated joints, static sub-part nodes under them). So each moving piece is a joint
node carrying the animation in part axes, with an identity child named after the sub-part's Id;
KSA sets PositionParentAsmb/Asmb2ParentAsmb from that child's world matrix. Static pieces get no
node and keep their XML transform.
Prints each sub-part's rest transform for AirshipsAssets.xml.
"""
import json
import math
import os
import struct

HERE = os.path.dirname(os.path.abspath(__file__))
SOURCE = os.path.join(HERE, "source", "landing_gear.json")
OUT = os.path.normpath(os.path.join(HERE, "..", "src", "Airships", "Animations",
                                    "Airships_Prefab_LandingGear_Anim.glb"))

GEAR_SCALE = 0.5  # same as the lift pod: the owner models at twice game size
PART = "Airships_Prefab_LandingGear"


def subpart_id(key):
    return f"Airships_LandingGear_{key}_1"


def euler_xyz(q):
    """Euler angles for R = Rz * Ry * Rx (KSA's XML Rotation, as Blender's XYZ), from (x, y, z, w)."""
    x, y, z, w = q
    sy = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    return (math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)),
            math.asin(sy),
            math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


def main():
    with open(SOURCE, encoding="utf-8") as f:
        src = json.load(f)
    pieces = src["pieces"]
    fps = src["fps"]
    count = len(next(iter(pieces.values()))["samples"])
    times = [i / fps for i in range(count)]

    blob = bytearray()
    views, accessors = [], []

    def add(values, comps, kind, minmax=False):
        flat = [c for v in values for c in (v if comps > 1 else (v,))]
        while len(blob) % 4:
            blob.append(0)
        views.append({"buffer": 0, "byteOffset": len(blob), "byteLength": 4 * len(flat)})
        blob.extend(struct.pack(f"<{len(flat)}f", *flat))
        acc = {"bufferView": len(views) - 1, "componentType": 5126, "count": len(values), "type": kind}
        if minmax:
            acc["min"], acc["max"] = [min(values)], [max(values)]
        accessors.append(acc)
        return len(accessors) - 1

    time_acc = add(times, 1, "SCALAR", minmax=True)
    nodes = [{"name": PART, "children": []}]
    channels, samplers = [], []
    for key, piece in pieces.items():
        samples = piece["samples"]
        moves = [[GEAR_SCALE * c for c in s[:3]] for s in samples]
        turns = [s[3:7] for s in samples]
        if piece["bone"] is None:
            continue
        node = len(nodes)
        nodes[0]["children"].append(node)
        nodes.append({"name": key + "_Joint", "translation": moves[0], "rotation": turns[0],
                      "children": [node + 1]})
        nodes.append({"name": subpart_id(key)})
        for path, values, kind in (("translation", moves, "VEC3"), ("rotation", turns, "VEC4")):
            samplers.append({"input": time_acc, "output": add(values, len(values[0]), kind),
                             "interpolation": "LINEAR"})
            channels.append({"sampler": len(samplers) - 1, "target": {"node": node, "path": path}})
        rx, ry, rz = euler_xyz(turns[0])
        print(f'{subpart_id(key)} Position X="{moves[0][0]:.4f}" Y="{moves[0][1]:.4f}" Z="{moves[0][2]:.4f}" '
              f'Rotation X="{rx:.5f}" Y="{ry:.5f}" Z="{rz:.5f}"')
    for key, piece in pieces.items():
        if piece["bone"] is None:
            s = piece["samples"][0]
            rx, ry, rz = euler_xyz(s[3:7])
            print(f'{subpart_id(key)} Position X="{GEAR_SCALE * s[0]:.4f}" Y="{GEAR_SCALE * s[1]:.4f}" '
                  f'Z="{GEAR_SCALE * s[2]:.4f}" Rotation X="{rx:.5f}" Y="{ry:.5f}" Z="{rz:.5f}" (static)')

    while len(blob) % 4:
        blob.append(0)
    gltf = {
        "asset": {"version": "2.0", "generator": "Airships build_gear_anim.py"},
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": nodes,
        "animations": [{"name": "All Animations", "channels": channels, "samplers": samplers}],
        "buffers": [{"byteLength": len(blob)}],
        "bufferViews": views,
        "accessors": accessors,
    }
    text = json.dumps(gltf, separators=(",", ":")).encode("utf-8")
    while len(text) % 4:
        text += b" "
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, "wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(text) + 8 + len(blob)))
        f.write(struct.pack("<II", len(text), 0x4E4F534A) + text)
        f.write(struct.pack("<II", len(blob), 0x004E4942) + bytes(blob))
    print(f"wrote {OUT}: {count} samples, {times[-1]:.3f} s, {len(channels)} channels")


main()
