# How the airship flies

Citations are to the decompiled KSA 2026.9.10.5438 source in
`KSA_Modding/reference/ksa-game-assemblies/current/src/KSA/KSA/`.

## The lift model: a rigid airship with slack gas cells

The envelope is a rigid hull open to the outside air, holding helium in gas cells at ambient
pressure. The helium takes as much of the hull as its mass needs at the local air density:

- **Below the pressure height** the cells are partly full. Climbing, the gas expands into the
  slack, so the displaced air, and the lift, stay the same.
- **At the pressure height** the cells are full. Above it the relief valves vent the excess and
  the lift falls with the air. A fresh craft is filled to full cells at the air it starts in, so
  its pressure height is where it starts and it vents as it climbs.

Lift is trimmed four ways, none of them a change of buoyancy that can be reversed in flight:

| Control | Effect | Comes back? |
| --- | --- | --- |
| Vent helium | lighter gas load, less lift; sinks | only by a ground refill |
| Dump water ballast | lighter craft; rises | only by a ground refill |
| Tilt the fans | thrust up or down, at any speed | yes |
| Nose-up trim | wing and hull lift, growing with airspeed | yes |

A hybrid airship is built a little heavy and flies on fans and wings for the difference.

## KSA already has buoyancy; the mod feeds it the right volume

`PhysicsStates.ComputeDerivatives` (PhysicsStates.cs:828-892) adds `-g * rho * V` at the centre of
mass for every vehicle in air, with `V = Props.TotalVolume`. KSA sets that volume to the cylinder
inscribed in the whole craft's bounding box (`VehicleProperties.RecomputeAerodynamicProperties`).

`AirshipPrepareHook` prefixes `Vehicle.PrepareWorker`, which runs on the main thread before the
worker snapshot, and overwrites `TotalVolume` with the volume the helium takes. The engine then
integrates the lift itself, in every sub-step, on the free-flight and the ground-contact paths
alike, and under physics warp. KSA rewrites `TotalVolume` on every part-tree change, so the hook
re-asserts it every frame. It also advances the gas (relief and vent valve) and the water (dump)
by the frame's simulated time, and writes the resulting part masses.

The same `TotalVolume` drives ocean buoyancy and draft, so an airship on water floats on its gas.
Everything else on the craft displaces nothing; a gondola's few cubic metres are noise.

## What the worker threads add

Every physics path computes its forces in the static `PhysicsStates.ComputeDerivatives`
(PhysicsStates.cs:828), on worker threads, without being told which vehicle it is for.
`AirshipForcesHook` postfixes it. `AirshipPrepareHook` wrote each airship's `TotalVolume` itself,
so that float's bit pattern identifies the craft, and the hook looks up the shape registered under
it: centre of buoyancy, hulls, fans, wings and the pilot's commands.

- **Righting**: the buoyant force given its lever arm from the CoM to the centre of buoyancy.
- **Hull damping**: crossflow drag on a hull swinging broadside,
  `0.5*rho*Cd*D*L^4/32 * w^2` with Cd 1.2, capped per step at half the angular momentum so a 2 s
  warp step cannot reverse a swing.
- **Tail fins**: weathervane stability (lift slope 2.5/rad, stall at 20 deg, centre of pressure
  0.42 L behind the middle) and rudder/elevator power (1.5/rad over 25 deg). Only nose first.
- **Hold pitch**: unless W or S is held, the elevator is set from the nose angle against the
  trim setting, and the pitch rate (full at 6 deg off). Without it a fan hung below the hull
  pitches the craft up under power: flown, 44 deg and a 470 m climb.
- **Hull lift**: the hull as a body of revolution, `0.6/rad` on `V^(2/3)`, fading to nothing
  broadside on (that is crossflow drag, already in the drag areas).
- **Wings**: symmetric, no camber or incidence. Lift slope from Helmbold's low-aspect formula,
  CLmax 1.2 then a gentle stall to half that, profile Cd 0.012 plus induced drag. Being symmetric,
  a wing lifts correctly in any orientation the editor's radial symmetry puts it in.
- **Fans**: thrust at each fan from actuator-disk momentum theory, efficiency 0.8, using the power
  KSA's electrical system actually delivered, along the fan's axis turned by the tilt setting
  about its own Y. Vectoring at 20 deg gives rudder and elevator at a standstill.

Not modelled: the Munk moment (which would make the hull mildly unstable in yaw), wind, and stall
beyond the clamps.

## Drag

KSA's drag is `(CdA + 0.1 x surface area) * q`, both from the craft's bounding box. The skin term
alone is ~130 m2 for a 40 x 7.5 m envelope; a real airship that size has a total drag area near
3 m2. For airships, `AirshipPrepareHook` writes its own `AerodynamicCdABody` and
`TotalSurfaceArea` each frame: each envelope gets `0.025 * V^(2/3)` nose first and
`1.2 * 0.75 * L * D` broadside, blended by cos^2 of the flow angle per body axis; wings carry
their own drag in the wing model; everything else keeps KSA's box formula over its own box.

## Fans and power

Each fan part carries a stock KSA `PowerConsumer`. Every frame the mod sets its `Consumed` watts
from the throttle and reads back what KSA delivered, so batteries drain through KSA's own
electrical system and a flat battery stops the fans. The gondola carries KSA's `<Control/>` and a
50 kWh `<Battery>`. Throttle is KSA's own (shift/ctrl), gated by the panel's "Fans running"
switch because KSA's throttle starts at 100%; rudder is A/D, W/S climb and descend (W lifts the nose, or with lift pods in vertical lift
mode drives the lift rotors half way to full; S the reverse), Q/E roll (all four tail
surfaces like ailerons, plus the lift pods' differential thrust),
fan tilt the translate up/down keys or the panel slider.

## Generators and fuel

A diesel genset (RED A03: 338 kW, 209 g/kWh, 1.24 kg of water per kg of fuel, 25% minimum) and a
PEM fuel cell (PS-200: 200 kW, 55% of hydrogen's 120 MJ/kg, 9 kg of water per kg, 10% minimum),
with diesel and liquid-hydrogen tanks. Both need air (density above 0.01) to burn.

KSA's own `Generator` module only runs as an alternator on a rocket engine, so the mod makes the
power itself: a postfix on `PowerConsumer.UpdateModules`, inside KSA's electrical update on the
worker thread, calls `PowerManager.Produce` for each running generator, after the consumers have
drawn. The craft is found the same way the forces hook finds it, by its TotalVolume bits. The
joules actually stored go back to the main thread, which burns the fuel for exactly those and puts
the exhaust water in the water ballast tanks (the rest is vented), so a long flight does not leave
the craft light. Generators follow the fans' draw between their minimum and their rating; the
battery covers the difference, and a full battery stores nothing, so nothing is burnt.

## Mass and persistence

The envelope's mass is structure (50 kg + 0.4 kg/m3 of hull) plus its helium; a water tank's is
60 kg dry plus its water. `InertMassWriter` writes these into the parts' inert mass with
solid-ellipsoid inertia, and the hook refreshes the tree's static mass and `Props` when they
change. KSA would otherwise rescale the authored mass by the largest scale axis cubed.

Helium and water persist in `My Games/Kitten Space Agency/Airships/parts.json`, keyed by vehicle
Id, quantity and the part's ordinal among its kind. KSA's save format is closed to mods. The key is
not per save game.

## Mid-air freezing

`PhysicsStates.UpdateActivity` counts `MotionlessTime` for a craft in air with
`v^2 + w^2 <= 0.005`, and `TryToPutOnRails` sets it `Landed` after one second, even with no
contact. A trimmed airship would be pinned in the sky. The hook zeroes `MotionlessTime` every frame
while the craft is airborne, and takes a sleeping craft off rails when the air would lift it or
the fans are pushing. Not yet tested: high time warp, where one frame holds more than a second.

## Orientation

KSA treats a vehicle's +X as up: `GetInitialKinematicStateForLocation` stands a craft on the pad
with +X to the sky, like a rocket. The envelope's long axis is its part +X, so a craft must carry
the envelope rotated 90 degrees about Y to fly level. The test craft do.

## Resizing

Length is part Scale X, diameter is Scale Y and Z. KSA renders the full per-axis scale and saves it
with the craft, but scales colliders, connectors and inert mass by the largest axis
(`ScaleFactors(double3)`). `ScaleHooks` takes those over for envelope parts only: the capsule
collider gets radius from Y/Z and length from X, connectors move per axis.

## Wings

Four planforms (`Sim/WingPlanform.cs`, mirrored in `blender/wings.json`): straight, tapered, swept
and delta, each a NACA 00xx section lofted by `blender/build_placeholders.py`. Part Scale X
stretches the chord, Y the span, Z the thickness, and the editor panel sets them. Area, aspect
ratio (of the mirrored pair, `(2b)^2 / 2S`), lift slope (Helmbold with quarter-chord sweep), centre
of lift (quarter of the mean chord) and mass all follow the scale.

## Procedural wings

`Airships_Prefab_WingProc` has free span, root chord, tip chord, leading-edge sweep and thickness,
set in the editor. Two problems, and how they are solved:

- **Where the shape is saved.** A KSA craft file keeps only position, rotation and Scale per part.
  `WingShapeCodec` packs the five numbers into Scale as integers in units of 1e-12 above 1.0, so
  each axis stays within 1% of 1 (the part renders at true size; the mesh divides the hair back
  out) and XML's round-trip doubles carry it exactly. KSA's own scale tool would reset it.
- **Where the mesh comes from.** KSA keeps every part mesh in one vertex buffer sized when the game
  loads (`DeviceMeshInterleaved.Shared`), so a mod cannot add geometry later. The atlas ships 32
  spare `Airships_WingSlot_NN` meshes (289 vertices, 1536 indices each; a wing needs 192 and 1128).
  `ProcWing` lends one to each wing, rewrites its CPU vertex and index lists, re-uploads them with
  the mesh's own `Bind()`, sets the draw's `IndexCount`, refreshes the picking triangle list and
  bounds, and points the wing subpart's `PartModel` (a per-slot template) and `MeshView` at it. A
  slot undrawn for 240 frames goes back to the pool; until its mesh is in, a wing shows the
  tapered stock mesh. Uploads run after the frame, at most four per frame.

The mesh is `Sim/WingMesh.cs`: a NACA 00xx section lofted root to tip, written in both windings so
it shows whichever way the renderer culls. Leans on renderer internals (the 32-byte interleaved
layout, primitive 0, the indirect draw reading `IndexCount` each frame): a KSA update can break it.

## Measured in game (tools/scenario.sh, 2026-10-03)

| Test | Result |
| --- | --- |
| rise: 20 x 5 m, full cells | +116 kg net lift, climbs, helium relief-vents as it rises (42.9 to 41.8 kg in 200 m) |
| heavy: half the helium | stays on the pad |
| saved: after heavy, new session | the halved helium came back from the store; stays down |
| hover: set to neutral helium at 30 m | holds, never frozen |
| vent: valve opened at 34 m | helium 42.7 to 12.1 kg, descends at up to 6.7 m/s |
| drop: 40 x 7.5 m with 1 t of water | heavy on the pad; dumped, climbs 200 m |
| righting: 300 kg gondola 5 m forward | nose settles at 48 deg (hand calculation 48) |
| cruise: 50 x 8 m, 2 x E-120, neutral | 20.9 m/s level within 1 deg; full right rudder, 202 deg in 27 s |
| hybrid: same with two 8 m straight wings, 10% heavy | takes off on fans tilted 60 deg, then flies on wings at 6 deg trim, 14-16 m/s, climbing ~1 m/s |
| hybrid, procedural wings: 10 m span, 3 to 1.2 m chord, 25 deg sweep | meshes built and drawn in game; flies at 16.7 m/s |
| power: 60 x 10 m, 2 x E-120 on an A03 genset | 240 kW for 73 s burnt 1.02 kg of diesel (datasheet 1.017) and caught 1.27 kg of water (1.24 per kg) |

Not yet verified in flight: the fuel cell and hydrogen tank (same code path as the genset), fans stopping on a flat battery, the editor sliders (including the
procedural wing's, symmetry copies and picking), many wings at once, how parts attach
in the editor (connector orientation on the fans, wings, tank and the envelope's keel), and high
time warp.
