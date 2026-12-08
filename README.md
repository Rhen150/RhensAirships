# Airships for Kitten Space Agency

Rigid airships for Kitten Space Agency: resizable helium envelopes with slack gas cells, ducted
fans that tilt, wings, and water ballast. Started as a port of the KSP LiftingGasParts mod.
Needs the StarMap loader.

## Status

| Phase | What | State |
| --- | --- | --- |
| 0 | Prove a steady lift and a per-axis resizable part work in KSA | done, flown |
| 1 | A floating envelope you can build with: editor sizing, flight panel, righting and damping | done; editor sliders need a person to try |
| 2 | Ducted fans, hull drag, tail fins, hold-pitch | done, flown |
| 3 | Hybrid lift: gas cells with a pressure height, helium vent, water ballast, fan tilt, wings | done, flown |
| 3b | Procedural wings: span, root and tip chord, sweep, thickness; a mesh per wing | done, flown; editor sliders need a person to try |
| 4 | Diesel genset and PEM fuel cell, diesel and hydrogen tanks, exhaust water into ballast | done; genset flown, fuel cell untested in game |

KSA's own aero is a bounding-box drag model, so the mod brings its own minimal airship
aerodynamics (hull drag, fins, damping); see docs/PHYSICS.md. Wind waits on KSA.

## Flying one

Build an envelope with the gondola under it, fans on the gondola, and wings or a water tank if
wanted. The Airship panel shows the lift. Dump water to rise and vent helium to sink; both only
come back with the ground-crew refill. Tick "Fans running" and use KSA's throttle keys (Shift/Ctrl, or the Up/Down arrows); A/D
are the rudder, W/S climb and descend (the elevator, or the lift rotors in vertical lift mode), Q/E roll, translate up/down tilts the fans. Nose-up trim makes the
wings and hull lift at speed. Envelopes must lie level: KSA builds craft standing up, along +X.

## Layout

| Path | What |
| --- | --- |
| `src/Airships/Sim/` | the physics, no game types |
| `src/Airships/Ksa/` | everything that binds to KSA |
| `src/Airships/*.xml`, `Meshes/`, `Textures/` | the part, and placeholder art |
| `blender/build_placeholders.py` | rebuilds the placeholder art headlessly |
| `tools/deploy.sh` | build and install into the KSA user folder |
| `tools/scenario.sh` | fly one test unattended and report PASS or FAIL |
| `tools/testcraft/` | the craft the scenarios fly |
| `tests/Airships.Tests/` | headless tests of `Sim/` (`dotnet test tests/Airships.Tests`) |
| `docs/PHYSICS.md` | how the lift, mass and resizing hook into KSA, and what was measured |

## Commands

```bash
./tools/deploy.sh
./tools/scenario.sh rise | heavy | saved | hover | vent | drop | cruise | hybrid | power [craft] [seconds] [--no-deploy] [--keep-open]
dotnet test tests/Airships.Tests
"/c/Program Files (x86)/Steam/steamapps/common/Blender/blender.exe" --background --factory-startup --python blender/build_placeholders.py
```
