"""
Writes tools/testcraft/AirshipTest11/vehicle.xml from the owner's 2026-10-05 Blender layout:

    python tools/testcraft/build_test11.py

AirshipTest9's hull, gondola, fuel cells, LH2 cryotank, trim tanks and front and rear gear
(blender/source/gondola.json), with the lift pods replaced by the owner's separate parts
(blender/source/test11_layout.json, exported from LTAK_Parts_001.blend):

- two LTAK lift rotors under the gondola, front and rear, thrusting up;
- four LTAK pusher propellers on struts from the envelope, two each side (the -X pair are the
  owner's mirrored copies; in game the same parts, turned, not mirrored);
- two wings from the gondola's sides (procedural wing panels: tapered, 15% thick, with
  dihedral), the right one upside down so both span outward from the root;
- two more landing gear under the wing roots, for lateral stability.

Full scale (the owner's call, 2026-10-06): the craft is the size of the Blender scene, a 240 m
hull. The owner's models are built at half the scene's size (build_placeholders.py), so every
part is placed at Scale PART_SIZE; KSA scales its look, collider, connectors and mass, and the mod
its power, capacity and lift (src/Airships/Ksa/PartSize.cs). The mod's own fuel cells, cryotank
and trim tanks go to the same size, so the craft carries 8 times their power and fuel.

Each part's frame (origin, +X, +Z) is in Blender world. Positions go through
build_test9's vehicle_from_blender; directions map as (x, y, z)_blender -> (z, -x, -y)_vehicle
(nose along Blender +Y is vehicle -Z, up is vehicle +X). The rotation is written as KSA's XYZ
Euler angles, R = Rz Ry Rx (QuaternionEx.CreateFromXyzRadians).
"""
import json
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, "..", ".."))
GONDOLA = os.path.join(REPO, "blender", "source", "gondola.json")
LAYOUT = os.path.join(REPO, "blender", "source", "test11_layout.json")
NAVLIGHTS = os.path.join(REPO, "blender", "source", "navlights.json")
OUT = os.path.join(HERE, "AirshipTest11", "vehicle.xml")

MODEL_SCALE = 1.0  # game metres per Blender metre: full scale
PART_SIZE = 2.0  # every part at twice its model, which is built at half the scene's size
SIZED = (PART_SIZE, PART_SIZE, PART_SIZE)

SUBPARTS = {
    "Airships_Prefab_LandingGear": ["Airships_Subpart_Gear" + k for k in (
        "Fairing", "HydSleeve", "Rod", "Carriage", "WheelF", "WheelR", "Door", "Door",
        "SuspSleeve", "SuspSleeve", "SuspRod", "SuspRod", "FloodLens")],
    "Airships_Prefab_LiftRotor": ["Airships_Subpart_LiftRotorMotor", "Airships_Subpart_LiftRotorSpinner"]
                                 + ["Airships_Subpart_LiftRotorBlade"] * 3,
    "Airships_Prefab_PusherProp": ["Airships_Subpart_PusherNacelle", "Airships_Subpart_PusherSpinner"]
                                  + ["Airships_Subpart_PusherBlade"] * 6,
    **{f"Airships_Prefab_{k}": [f"Airships_Subpart_{k}Housing", f"Airships_Subpart_{k}Lens"]
       for k in ("NavRed", "NavGreen", "NavWhiteFwd", "NavWhiteAft")},
    "Airships_Prefab_Beacon": ["Airships_Subpart_BeaconHousing", "Airships_Subpart_BeaconLens",
                               "Airships_Subpart_BeaconLensOff"],
}
UPRIGHT = (0.0, 1.5708, 0.0)
TURNED = (3.14159, -1.5708, 0.0)


def f(x):
    return f"{x:.5f}".rstrip("0").rstrip(".") if abs(x) > 5e-6 else "0"


class Builder:
    def __init__(self):
        self.next_id = 3

    def take(self):
        n = self.next_id
        self.next_id += 1
        return n

    def part(self, prefab, parent, pos, rot, indent, comment=None, scale=SIZED, children=None):
        pid = self.take()
        p = " " * indent
        out = []
        if comment:
            out.append(f"{p}<!-- {comment} -->")
        out.append(f'{p}<PartRef InstanceOf="{prefab}" LocalInstanceId="{pid}" Stage="0">')
        out.append(f"{p}  <Transform>")
        out.append(f'{p}    <Position X="{f(pos[0])}" Y="{f(pos[1])}" Z="{f(pos[2])}" />')
        out.append(f'{p}    <Rotation X="{f(rot[0])}" Y="{f(rot[1])}" Z="{f(rot[2])}" />')
        sx, sy, sz = (repr(float(v)) for v in scale)
        out.append(f'{p}    <Scale X="{sx}" Y="{sy}" Z="{sz}" />')
        out.append(f"{p}  </Transform>")
        out.append(f'{p}  <PartConnectorRef Index="0" ConnectedLocalInstanceId="{parent}" />')
        for sp in SUBPARTS.get(prefab, [prefab.replace("_Prefab_", "_Subpart_")]):
            out.append(f'{p}  <SubPartRef InstanceOf="{sp}" LocalInstanceId="{self.take()}" Stage="0" />')
        for child in (children(pid) if children else []):
            out.extend(child)
        out.append(f"{p}</PartRef>")
        return pid, out


def vehicle_pos(t, env):
    px, py, pz = (t[1] - env[1]) * MODEL_SCALE, -(t[0] - env[0]) * MODEL_SCALE, (t[2] - env[2]) * MODEL_SCALE
    return (pz, py, -px)


def vdir(d):
    return (d[2], -d[0], -d[1])


def norm(v):
    n = math.sqrt(sum(c * c for c in v))
    return tuple(c / n for c in v)


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def euler_xyz(x_axis, z_axis):
    """KSA's XYZ Euler angles for a part whose +X and +Z lie along these vehicle directions."""
    x = norm(x_axis)
    z = norm(z_axis)
    y = norm(cross(z, x))
    z = cross(x, y)
    # R columns are the part axes: R[row][col].
    r = [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]]
    ry = -math.asin(max(-1.0, min(1.0, r[2][0])))
    if abs(math.cos(ry)) > 1e-6:
        rx = math.atan2(r[2][1], r[2][2])
        rz = math.atan2(r[1][0], r[0][0])
    else:
        rx = math.atan2(-r[1][2], r[1][1])
        rz = 0.0
    return (rx, ry, rz)


def wing_scale(span, root, tip, sweep_deg, thickness, twist_deg=0.0):
    """WingShapeCodec.Encode (src/Airships/Sim/WingMesh.cs): the shape packed into the part's Scale."""
    unit, split, min_sweep, min_twist = 1e-12, 100_000, -30.0, -15.0
    s, r, t = round(span * 1000), round(root * 1000), round(tip * 1000)
    w, k = round((sweep_deg - min_sweep) * 10), round(thickness * 1000)
    tw = round((twist_deg - min_twist) * 10)
    return (1.0 + (s * split + r) * unit, 1.0 + (t * split + w) * unit, 1.0 + (k * split + tw) * unit)


def main():
    with open(GONDOLA, encoding="utf-8") as fh:
        gondola = json.load(fh)
    with open(LAYOUT, encoding="utf-8") as fh:
        layout = json.load(fh)
    sx, sy, sz = (c * MODEL_SCALE for c in gondola["envelope_scale"])
    env = gondola["envelope_translation"]
    b = Builder()
    xml = []
    mid_z = gondola["pieces"][0]["translation"][2] + 1.0
    gondola_mid_x = (mid_z - env[2]) * MODEL_SCALE

    wide = None
    pieces = []
    for piece in gondola["pieces"]:
        w, x, y, z = piece["rotation_wxyz"]
        turned = abs(z) > 0.5
        pid, lines = b.part(f"Airships_Prefab_Gondola{piece['kind']}", 1, vehicle_pos(piece["translation"], env),
                            TURNED if turned else UPRIGHT, 4, comment=f"{piece['object']} (owner's gondola piece)")
        pieces.append((pid, piece, lines))
        if piece["kind"] == "Fuselage2x6":
            wide = pid
    for pid, piece, lines in pieces:
        if pid == wide:
            centre = vehicle_pos(piece["translation"], env)
            cz = centre[2] + 5.0 * MODEL_SCALE
            inner = []
            for dx, dy, dz in ((-0.5, 0.45, -0.9), (-0.5, -0.45, -0.9), (-0.5, 0.45, 0.9), (-0.5, -0.45, 0.9)):
                dx, dy, dz = dx * PART_SIZE, dy * PART_SIZE, dz * PART_SIZE
                _, l = b.part("Airships_Prefab_FuelCellStack", pid, (gondola_mid_x + dx, dy, cz + dz), UPRIGHT, 6)
                inner.extend(l)
            lines = lines[:-1] + inner + lines[-1:]
        xml.extend(lines)

    def nearest_piece(pos):
        return min(pieces, key=lambda p: abs(vehicle_pos(p[1]["translation"], env)[2] - pos[2]))[0]

    for i, rotor in enumerate(layout["lift_rotors"]):
        pos = vehicle_pos(rotor["origin"], env)
        _, l = b.part("Airships_Prefab_LiftRotor", nearest_piece(pos), pos, euler_xyz(vdir(rotor["X"]), vdir(rotor["Z"])), 4,
                      comment=f"LTAK lift rotor, {'front' if i == 0 else 'rear'}: the owner's {rotor['name']}")
        xml.extend(l)

    for pusher in layout["pushers"]:
        pos = vehicle_pos(pusher["origin"], env)
        rot = euler_xyz(vdir(pusher["X"]), vdir(pusher["Z"]))
        side = "right" if pusher["origin"][0] > 0 else "left"
        where = "front" if pusher["origin"][1] > 0 else "rear"
        strut_id, strut = b.part("Airships_Prefab_PropStrut", 1, pos, rot, 4, comment=f"LTAK propeller strut, {where} {side}: {pusher['strut']}")
        _, prop = b.part("Airships_Prefab_PusherProp", strut_id, pos, rot, 6, comment=f"LTAK pusher propeller, {where} {side}: {pusher['name']}")
        xml.extend(strut[:-1] + prop + strut[-1:])

    # The owner's own wing panels, one part each side, placed by the frame their mesh was baked
    # in (origin at the root's mid-chord, +X the root chord toward the leading edge: the rotation
    # carries the incidence and dihedral).
    for side, w in sorted(layout["ltak_wings"].items()):
        pos = vehicle_pos(w["root_mid"], env)
        _, l = b.part(f"Airships_Prefab_LtakWing{side}", wide, pos, euler_xyz(vdir(w["X"]), vdir(w["Z"])), 4,
                      comment=f"LTAK wing, {'left' if side == 'L' else 'right'}: the owner's panel")
        xml.extend(l)

    _, l = b.part("Airships_Prefab_LH2Cryotank", 1, (-4.0 * PART_SIZE, 0.0, 0.0), UPRIGHT, 4, comment="LH2 cryotank, inside the hull")
    xml.extend(l)
    for name in ("front", "rear"):
        x, y, z = vehicle_pos(gondola["trim_tanks"][name], env)
        _, l = b.part("Airships_Prefab_TrimTank", 1, (x, y, z), UPRIGHT, 4, comment=f"LTAK trim ballast tank, {name}")
        xml.extend(l)
    for name in ("front", "rear"):
        _, l = b.part("Airships_Prefab_LandingGear", 1, vehicle_pos(gondola["landing_gear"][name], env), UPRIGHT, 4,
                      comment=f"LTAK landing gear, {name}")
        xml.extend(l)
    for i, g in enumerate(layout["side_gear"]):
        pos = vehicle_pos(g, env)
        _, l = b.part("Airships_Prefab_LandingGear", nearest_piece(pos), pos, UPRIGHT, 4,
                      comment=f"LTAK landing gear, {'right' if g[0] > 0 else 'left'} side: the owner's lateral gear")
        xml.extend(l)

    # The owner's navigation lights (blender/source/navlights.json, from LTAK_Parts_002.blend by
    # blender/extract_navlights.py), each where and as the scene has it, on the envelope.
    with open(NAVLIGHTS, encoding="utf-8") as fh:
        for light in json.load(fh)["lights"]:
            pos = vehicle_pos(light["origin"], env)
            _, l = b.part(f"Airships_Prefab_{light['kind']}", 1, pos, euler_xyz(vdir(light["X"]), vdir(light["Z"])), 4,
                          comment=f"navigation light: the owner's {light['name']}")
            xml.extend(l)

    text = f"""<?xml version="1.0" encoding="utf-8"?>
<!-- Generated by tools/testcraft/build_test11.py from the owner's Blender layout
     (blender/source/gondola.json, blender/source/test11_layout.json): AirshipTest9's hull and
     gondola with two LTAK lift rotors, four LTAK pusher propellers on struts, two wings and four
     landing gear, at full scale: every part at Scale {PART_SIZE:g}. -->
<VehicleSaveData Id="AirshipTest11" ActiveSequence="0">
  <RootPartRef InstanceOf="Airships_Prefab_Envelope" LocalInstanceId="1" Stage="0">
    <Transform>
      <Position X="0" Y="0" Z="0" />
      <Rotation X="0" Y="1.5708" Z="0" />
      <Scale X="{sx:g}" Y="{sy:g}" Z="{sz:g}" />
    </Transform>
    <SubPartRef InstanceOf="Airships_Subpart_Envelope" LocalInstanceId="2" Stage="0" />
{chr(10).join(xml)}
  </RootPartRef>
</VehicleSaveData>
"""
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, "w", encoding="utf-8") as fh:
        fh.write(text)
    print(f"wrote {OUT}: {b.next_id - 1} instances")


main()
