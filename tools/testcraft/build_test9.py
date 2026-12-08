"""
Writes tools/testcraft/AirshipTest9/vehicle.xml from the owner's Blender layout:

    python tools/testcraft/build_test9.py

blender/source/gondola.json holds the gondola pieces and landing gear as placed in
LTAK_Parts_001.blend, where the envelope sits at twice game size with its nose along +Y. Each
position is taken relative to the envelope, halved, turned into envelope part axes
(x, y, z)_part = (y, -x, z)_blender, then into vehicle axes, where the envelope is turned +90
degrees about Y: (X, Y, Z)_vehicle = (z, y, -x)_part.

Four LTAK lift pods hang on the gondola: a front pair on the wide section and a rear pair on the
last narrow one, POD_PAIRS_X apart so their rotors do not overlap fore and aft. Each pod's strut end
(the _mount connector, AirshipsAssets.xml) sits on the gondola's side at its mid height.
"""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, "..", ".."))
LAYOUT = os.path.join(REPO, "blender", "source", "gondola.json")
OUT = os.path.join(HERE, "AirshipTest9", "vehicle.xml")

MODEL_SCALE = 0.5  # the owner's scene is at twice game size
# The envelope's size comes from the owner's scene (envelope_scale, twice game size): 40 m across
# there, 20 m in game, 120 m long. The gondola and gear sit under it where the scene has them.
DROP = 0.0
# Pod _mount connector in pod part axes (AirshipsAssets.xml) and the lift pod's model scale.
POD_MOUNT = (0.0, -3.7015, 0.3588)
# Pod pairs, placed so their thrust centre sits on the mass centre (the scenario logs both:
# LAYOUT) with the pairs 18.7 m apart, more than one 18.3 m rotor, so front and rear never overlap:
# the front pair on the adapter ahead of the wide section, where it has narrowed to about 0.63 m
# half-width, the rear pair on the second-to-last narrow section (0.5 m).

SUBPARTS = {
    "Airships_Prefab_GensetA03": ["Airships_Subpart_GensetA03"],
    "Airships_Prefab_DieselTank": ["Airships_Subpart_DieselTank"],
    "Airships_Prefab_LiftPod": ["Airships_Subpart_LiftPodStrut", "Airships_Subpart_LiftPodNacelle",
                                "Airships_Subpart_LiftPodLiftSpinner", "Airships_Subpart_LiftPodPropSpinner"]
                               + ["Airships_Subpart_LiftPodLiftBlade"] * 3 + ["Airships_Subpart_LiftPodPropBlade"] * 6,
    "Airships_Prefab_LandingGear": ["Airships_Subpart_Gear" + k for k in (
        "Fairing", "HydSleeve", "Rod", "Carriage", "WheelF", "WheelR", "Door", "Door",
        "SuspSleeve", "SuspSleeve", "SuspRod", "SuspRod")],
}
UPRIGHT = (0.0, 1.5708, 0.0)
TURNED = (3.14159, -1.5708, 0.0)  # the same, turned 180 degrees about the part's own vertical


def f(x):
    return f"{x:.4f}".rstrip("0").rstrip(".") if abs(x) > 5e-5 else "0"


class Builder:
    def __init__(self):
        self.next_id = 3
        self.lines = []

    def take(self):
        n = self.next_id
        self.next_id += 1
        return n

    def part(self, prefab, parent, pos, rot, indent, comment=None, children=None):
        pid = self.take()
        p = " " * indent
        out = []
        if comment:
            out.append(f"{p}<!-- {comment} -->")
        out.append(f'{p}<PartRef InstanceOf="{prefab}" LocalInstanceId="{pid}" Stage="0">')
        out.append(f"{p}  <Transform>")
        out.append(f'{p}    <Position X="{f(pos[0])}" Y="{f(pos[1])}" Z="{f(pos[2])}" />')
        out.append(f'{p}    <Rotation X="{f(rot[0])}" Y="{f(rot[1])}" Z="{f(rot[2])}" />')
        out.append(f'{p}    <Scale X="1" Y="1" Z="1" />')
        out.append(f"{p}  </Transform>")
        out.append(f'{p}  <PartConnectorRef Index="0" ConnectedLocalInstanceId="{parent}" />')
        for sp in SUBPARTS.get(prefab, [prefab.replace("_Prefab_", "_Subpart_")]):
            out.append(f'{p}  <SubPartRef InstanceOf="{sp}" LocalInstanceId="{self.take()}" Stage="0" />')
        for child in (children(pid) if children else []):
            out.extend(child)
        out.append(f"{p}</PartRef>")
        return pid, out


def vehicle_from_blender(t, env):
    px, py, pz = (t[1] - env[1]) * MODEL_SCALE, -(t[0] - env[0]) * MODEL_SCALE, (t[2] - env[2]) * MODEL_SCALE
    return (pz - DROP, py, -px)


def main():
    with open(LAYOUT, encoding="utf-8") as fh:
        layout = json.load(fh)
    # The envelope prefab is 20 x 5 m at scale 1 in game; the scene is at twice game size.
    sx, sy, sz = layout["envelope_scale"][0] * MODEL_SCALE, layout["envelope_scale"][1] * MODEL_SCALE, layout["envelope_scale"][2] * MODEL_SCALE
    env = layout["envelope_translation"]
    b = Builder()
    body = []

    # The gondola's mid height, from the pieces' extents (local z -1..3 about the origin row).
    mid_z = (layout["pieces"][0]["translation"][2] + 1.0) * 1.0
    gondola_mid_x = (mid_z - env[2]) * MODEL_SCALE - DROP

    wide = None
    narrow_rear = None
    for piece in layout["pieces"]:
        w, x, y, z = piece["rotation_wxyz"]
        turned = abs(z) > 0.5  # 180 degrees about Z in Blender
        pos = vehicle_from_blender(piece["translation"], env)
        prefab = f"Airships_Prefab_Gondola{piece['kind']}"
        pid, lines = b.part(prefab, 1, pos, TURNED if turned else UPRIGHT, 4,
                            comment=f"{piece['object']} (owner's gondola piece)")
        body.append((pid, piece, lines))
        if piece["kind"] == "Fuselage2x6":
            wide = pid
        if piece["kind"] == "Fuselage1x6":
            narrow_rear = pid  # the pieces run nose to tail: the last one is rearmost

    xml = []
    for pid, piece, lines in body:
        if pid == wide:
            # Four 1.6 MW fuel-cell stacks ride inside the wide section (the liquid hydrogen is in
            # the hull, below).
            centre = vehicle_from_blender(piece["translation"], env)
            cz = centre[2] + 5.0 * MODEL_SCALE  # the section runs 2 to 8 m behind its origin; its middle is 5
            inner = []
            for prefab, dx, dy, dz in (("Airships_Prefab_FuelCellStack", -0.5, 0.45, -0.9),
                                       ("Airships_Prefab_FuelCellStack", -0.5, -0.45, -0.9),
                                       ("Airships_Prefab_FuelCellStack", -0.5, 0.45, 0.9),
                                       ("Airships_Prefab_FuelCellStack", -0.5, -0.45, 0.9)):
                _, l = b.part(prefab, pid, (gondola_mid_x + dx, dy, cz + dz), UPRIGHT, 6)
                inner.extend(l)
            lines = lines[:-1] + inner + lines[-1:]
        xml.extend(lines)

    # Four pods, each strut end on the gondola side at mid height.
    def middle(kind, last):
        ps = [p for p in layout["pieces"] if p["kind"] == kind]
        piece = ps[-1] if last else ps[0]
        e = layout["extents"][kind]
        # Mesh X in part axes is Blender Y; the piece's middle along the hull, envelope part axes.
        return (piece["translation"][1] - env[1] + (e[0] + e[3]) / 2) * MODEL_SCALE
    POD_PAIRS = [("front", middle("Fuselage2x6", False) + 2.97, 0.63),
                 ("rear", middle("Fuselage1x6", True) + 2.27, 0.5)]
    pod_parent = {"front": wide, "rear": narrow_rear}
    pods = []
    for name, along, half_width in POD_PAIRS:
        for side in (1, -1):
            mount = (gondola_mid_x, side * half_width, -along)
            # +Y pod (upright): mount = pivot + (mount_z, mount_y, 0) in vehicle axes; the turned
            # pod mirrors Y.
            pivot = (mount[0] - POD_MOUNT[2], mount[1] - side * POD_MOUNT[1], mount[2])
            _, l = b.part("Airships_Prefab_LiftPod", pod_parent[name], pivot, UPRIGHT if side > 0 else TURNED, 4,
                          comment=f"LTAK lift pod, {name} {'left' if side > 0 else 'right'}")
            pods.extend(l)
    xml.extend(pods)

    # The liquid hydrogen cryotank inside the hull, on its axis's line under the middle, so the
    # fuel burns off over the lift and the trim does not move.
    _, l = b.part("Airships_Prefab_LH2Cryotank", 1, (-4.0, 0.0, 0.0), UPRIGHT, 4,
                  comment="LH2 cryotank, 7.4 t of liquid hydrogen, inside the hull")
    xml.extend(l)

    # Trim tanks inside the hull, where the owner put them relative to its middle (not dropped:
    # they hang from the envelope, not the gondola).
    for name in ("front", "rear"):
        x, y, z = vehicle_from_blender(layout["trim_tanks"][name], env)
        _, l = b.part("Airships_Prefab_TrimTank", 1, (x + DROP, y, z), UPRIGHT, 4,
                      comment=f"LTAK trim ballast tank, {name}: the owner's BallastTrimTank")
        xml.extend(l)

    for name in ("front", "rear"):
        pos = vehicle_from_blender(layout["landing_gear"][name], env)
        _, l = b.part("Airships_Prefab_LandingGear", 1, pos, UPRIGHT, 4,
                      comment=f"LTAK landing gear, {name}: where the owner's Blender layout puts it")
        xml.extend(l)

    text = f"""<?xml version="1.0" encoding="utf-8"?>
<!-- Generated by tools/testcraft/build_test9.py from the owner's Blender layout
     (blender/source/gondola.json): a 120 x 15 m envelope, the owner's gondola under it with two A03
     gensets and a diesel tank in its wide section, four LTAK lift pods on the gondola's sides (the
     right-hand ones turned 180 degrees about their own vertical) and two LTAK landing gear units. -->
<VehicleSaveData Id="AirshipTest9" ActiveSequence="0">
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
    with open(OUT, "w", encoding="utf-8") as fh:
        fh.write(text)
    print(f"wrote {OUT}: {b.next_id - 1} instances, gondola mid height {gondola_mid_x:.3f} m")


main()
