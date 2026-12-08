using Airships.Sim;
using Brutal.Numerics;
using HarmonyLib;
using KSA;

namespace Airships;

/// <summary>
/// Runs once per vehicle per frame on the main thread, before the worker snapshot. For any craft
/// carrying an envelope it:
///
/// - Advances the gas and water: relief venting above the pressure height, the vent valve, the
///   water dump, and writes the resulting masses.
/// - Writes the gas's volume into Props.TotalVolume, so KSA's own rho*g*V buoyancy term does the
///   lifting in every sub-step, on both physics paths, and under physics warp.
/// - Replaces KSA's bounding-box drag with hull drag for the envelopes and KSA's own estimate for
///   everything else, since the stock skin term alone is 0.1 x the box's surface area.
/// - Builds the <see cref="AirshipForcesHook.Shape"/> the worker threads read.
///
/// KSA rewrites the volume and drag on every part-tree change, so they are re-asserted every frame.
/// See docs/PHYSICS.md.
/// </summary>
[HarmonyPatch(typeof(Vehicle), nameof(Vehicle.PrepareWorker))]
internal static class AirshipPrepareHook
{
    private static bool _complained;

    public readonly record struct Reading(
        int Envelopes, double HullVolumeM3, double GasVolumeM3, double GasKg, double FullGasKg,
        double EnvelopeMassKg, double TotalMassKg, double AirDensity, double NetLiftKg,
        double PressureHeightDensity, Situation Situation,
        int Fans, double FanPowerW, double FanRatedW, int Tanks, double WaterKg, double WaterCapacityKg,
        int Wings, AirshipControl.Command Command,
        int Generators, double GeneratorW, double GeneratorRatedW, double DieselKg, double HydrogenKg, string GeneratorNote,
        int Pods, double PodPowerW, double PodLiftSpin, double PodFold,
        double3 BuoyancyCentreAsmb, double3 PodCentreAsmb, double3 HullAxisAsmb, double3 HullUpAsmb,
        double LiftH2Kg, double TrimForeKg, double TrimAftKg, double TrimCapacityKg,
        double VentHeliumKgPerS, double VentHydrogenKgPerS, bool ValveVenting,
        double VentBurnedKgPerS, double TopUpKgPerS, double CryoHydrogenKg, double HeliumFullDensity,
        double AeroLiftPerQM2, LiftUnit[] LiftUnits, int Pushers, double MaxTrimDeg, double CruiseEstimateMps,
        double GeneratorMinW = 0.0, double PusherPowerW = 0.0);

    /// <summary>
    /// The pushers' mode: the panel's pick, or in Auto: maximum lift in vertical lift mode (all six
    /// thrusting up, the owner's call); ground handling when the lift rotors are stowed and it is
    /// slow (under GroundMps) and low (under GroundAglM), as at a mast; cruise otherwise.
    /// </summary>
    private static PusherMode PickPusherMode(Vehicle vehicle, AirshipControl.Settings set, bool hovering, double liftThrottle, double airspeed)
    {
        if (set.PusherModePick != PusherMode.Auto) return set.PusherModePick;
        if (hovering) return PusherMode.MaxLift;
        double agl = vehicle.GetRadarAltitude();
        if (airspeed < GroundMps && double.IsFinite(agl) && agl < GroundAglM) return PusherMode.Ground;
        return PusherMode.Cruise;
    }

    private const double GroundMps = 8.0, GroundAglM = 50.0;

    /// <summary>Thrust power per shaft watt the plain fans give at cruise, for the speed estimate.</summary>
    private const double FanEfficiencyForCruise = 0.7;

    /// <summary>Nose-first drag area of the gondola, gear and the rest outside the hull, m^2, for the speed estimate.</summary>
    private const double OtherCdAGuessM2 = 4.0;

    /// <summary>
    /// One rotor that can carry the craft upward, whatever part it is on: what LiftReach and the
    /// autopilot work from, so neither needs to know the part.
    /// </summary>
    public readonly record struct LiftUnit(double DiskM2, double PowerW, double Efficiency);

    public static readonly Dictionary<Vehicle, Reading> Last = new();

    private static readonly Dictionary<Vehicle, float> RegisteredVolume = new();

    // A prefix, so the write lands before PrepareFromVehicle stages the worker's copy.
    [HarmonyPrefix]
    private static void BeforePrepareWorker(Vehicle __instance, SimStep simStep)
    {
        // A craft with no part of the mod's: nothing to step, nothing kept for it (ModCraft).
        if (!ModCraft.Carries(__instance)) return;
        try
        {
            long perf = Perf.Start();
            Apply(__instance, simStep.DeltaTime);
            Perf.Stop(Perf.Hook.Prepare, perf);
        }
        catch (Exception e)
        {
            if (!_complained)
            {
                _complained = true;
                Log.Error($"airship prepare hook failed, further errors suppressed: {e}");
            }
        }
    }

    private static void Apply(Vehicle vehicle, double dt)
    {
        PartTree tree = vehicle.Parts;
        ReadOnlySpan<Part> parts = tree.Parts;
        double rho = vehicle.PhysicsEnvironment.AtmosphericDensity;
        AirshipControl.Settings settings = AirshipControl.For(vehicle);
        AirshipKeys.Step(vehicle, settings);
        LandingGear.Contact[] gearContacts = LandingGear.Step(vehicle, dt, settings);
        AirshipControl.Command cmd = AirshipControl.Read(vehicle);
        // The autopilot steers and sets power before anything reads them, from last step's reading.
        double autopilotTrimDeg = double.NaN;
        if (Last.TryGetValue(vehicle, out Reading previous))
            autopilotTrimDeg = Autopilot.Step(vehicle, settings, ref cmd, previous,
                FullCellsAltitude(vehicle, previous.HeliumFullDensity));
        if (settings.TestStabilityOn)
        {
            settings.TestStabilityOn = false;
            vehicle.SetStabilization(active: true);
        }

        // KSA's translate up/down keys (K and I) tilt the fans, or in the pushers' manual mode swing
        // the pushers, at their swing rate.
        if (settings.PusherModePick == PusherMode.Manual)
            settings.PusherManualSwingDeg = Math.Clamp(settings.PusherManualSwingDeg + cmd.Tilt * PusherSpec.SwingRateDegPerS * dt,
                -PusherSpec.MaxSwingDeg, PusherSpec.MaxSwingDeg);
        else
            settings.FanTiltDeg = Math.Clamp(settings.FanTiltDeg + cmd.Tilt * AirshipControl.FanTiltRateDegPerS * dt,
                AirshipControl.FanTiltMinDeg, AirshipControl.FanTiltMaxDeg);
        double tilt = settings.FanTiltDeg * Math.PI / 180.0;

        int envelopes = 0, tanks = 0;
        double hullVolume = 0.0, gasVolume = 0.0, gas = 0.0, fullGas = 0.0, envelopeMass = 0.0, hydrogen = 0.0, displaced = 0.0;
        var trimTanks = new List<(Part Part, TankSpec Spec)>();
        double ventHe = 0.0, ventH2 = 0.0, valveH2 = 0.0;
        var envelopeParts = new List<Part>();
        double water = 0.0, waterCapacity = 0.0;
        double3 moment = double3.Zero;
        bool massChanged = false;
        var hulls = new List<AirshipForcesHook.Hull>(1);
        var fans = new List<AirshipForcesHook.Fan>();
        var wings = new List<AirshipForcesHook.Wing>();
        var fanParts = new List<(Part Part, FanPart.Spec Spec)>();
        var tankParts = new List<(Part Part, TankSpec Spec)>();
        var genParts = new List<(Part Part, GeneratorSpec Spec)>();
        var podParts = new List<Part>();
        var rotorParts = new List<Part>();
        var pusherParts = new List<Part>();
        double3 otherMin = new(double.MaxValue), otherMax = new(double.MinValue);
        bool anyOther = false;
        // Parts outside the hulls make the drag box; parts inside them (the trim tanks) meet no air.
        var otherBoxes = new List<(double3 Min, double3 Max)>();
        var hullShapes = new List<(double3 Centre, double3 Axis, double HalfLength, double Radius)>();

        for (int i = 0; i < parts.Length; i++)
        {
            Part part = parts[i];
            if (EnvelopePart.Is(part))
            {
                envelopes++;
                double v = EnvelopePart.VolumeM3(part);
                double he = EnvelopePart.GasKg(part, rho), h2 = EnvelopePart.HydrogenKg(part, rho);
                (double outHe, double outH2) = EnvelopeMath.OverflowKg(v, he, h2, rho);
                // The valve: the same volume flow as the old helium valve, of hydrogen only.
                double valve = settings.VentOpen
                    ? Math.Min(h2 - outH2, EnvelopeMath.VentShare * EnvelopeMath.FullGasKg(v, EnvelopeMath.SeaLevelAirDensity) *
                                           EnvelopeMath.HydrogenToAir / EnvelopeMath.HeliumToAir * dt)
                    : 0.0;
                settings.VentedHeliumKg += outHe;
                settings.VentedHydrogenKg += outH2 + valve;
                ventHe += outHe;
                ventH2 += outH2 + valve;
                valveH2 += valve;
                EnvelopePart.SetGasKg(part, he - outHe);
                EnvelopePart.SetHydrogenKg(part, h2 - outH2 - valve);
                he = EnvelopePart.GasKg(part, rho);
                h2 = EnvelopePart.HydrogenKg(part, rho);
                double g = he + h2;

                double gv = EnvelopeMath.GasVolumeM3(v, he, h2, rho);
                hullVolume += v;
                gasVolume += gv;
                gas += g;
                hydrogen += h2;
                displaced += EnvelopeMath.DisplacedAirKg(he, h2);
                fullGas += EnvelopeMath.FullGasKg(v, rho > 0 ? rho : EnvelopeMath.SeaLevelAirDensity);
                moment += gv * part.PositionVehicleAsmb;
                envelopeMass += EnvelopeMath.TotalMassKg(v, g);
                massChanged |= EnvelopePart.ApplyMass(part, rho);
                hulls.Add(Hull(part, v));
                double3 hs = part.Scale;
                hullShapes.Add((part.PositionVehicleAsmb, double3.UnitX.Transform(part.Asmb2VehicleAsmb),
                    EnvelopeMath.LengthM(hs.X) / 2.0, EnvelopeMath.DiameterM(Math.Max(hs.Y, hs.Z)) / 2.0));
                EnvelopeFlaps.Bind(part, settings);
                envelopeParts.Add(part);
                continue;
            }

            if (TankPart.Find(part) is { } tankSpec)
            {
                tankParts.Add((part, tankSpec));
                if (tankSpec.Contents == "water")
                {
                    tanks++;
                    double w = TankPart.Kg(part, tankSpec);
                    if (settings.DumpOpen && w > 0.0) TankPart.SetKg(part, tankSpec, w - TankPart.DumpKgPerSecond * dt);
                    waterCapacity += tankSpec.CapacityKg;
                    if (tankSpec.Trim) trimTanks.Add((part, tankSpec));
                }
            }
            else if (GeneratorPart.Find(part) is { } genSpec)
            {
                // At its part's size (PartSize): output by the scale cubed, fuel per joule unchanged.
                genParts.Add((part, genSpec with { RatedW = genSpec.RatedW * PartSize.Volume(part) }));
            }
            else if (LiftPodPart.Is(part))
            {
                // The pod carries its own drag; a box round a 24 m rotor would swamp the hull's.
                podParts.Add(part);
                continue;
            }
            else if (LiftRotorPart.Is(part))
            {
                rotorParts.Add(part);
                continue;
            }
            else if (PusherPropPart.Is(part))
            {
                pusherParts.Add(part);
                continue;
            }
            else if (FanPart.Find(part) is { } spec)
            {
                fanParts.Add((part, spec));
            }
            else if (part.Id == PropStrutSpec.PartId)
            {
                // A thin strut far out on the hull: its drag is in the pusher's, and a box reaching
                // out to it (and its twin on the other side) would make one 22 m wide.
                continue;
            }
            else if (WingPart.Find(part) is { } planform)
            {
                massChanged |= WingPart.ApplyMass(part, planform);
                doubleQuat q = part.Asmb2VehicleAsmb;
                double3 sc = WingPart.PlanformScale(part);
                wings.Add(new AirshipForcesHook.Wing(
                    part.PositionVehicleAsmb + WingPart.CentreOfLiftPart(part, planform).Transform(q),
                    double3.UnitX.Transform(q), double3.UnitY.Transform(q), double3.UnitZ.Transform(q),
                    planform.Area(sc.X, sc.Y), planform.AspectRatio(sc.X, sc.Y), planform.LiftSlope(sc.X, sc.Y),
                    WingPart.TwistDeg(part) * Math.PI / 180.0,
                    planform.RootChord > 0.0 ? planform.TipChord / planform.RootChord : 1.0));
                // The wing model carries its own drag; a box around a span would swamp it.
                continue;
            }

            otherBoxes.Add(part.BoundingBoxVehicleAsmb);
        }
        foreach ((double3 mn, double3 mx) in otherBoxes)
        {
            if (InsideAHull((mn + mx) / 2.0, hullShapes)) continue;
            otherMin = double3.Min(otherMin, mn);
            otherMax = double3.Max(otherMax, mx);
            anyOther = true;
        }

        if (envelopes == 0)
        {
            Last.Remove(vehicle);
            if (RegisteredVolume.Remove(vehicle, out float stale)) AirshipForcesHook.Forget(stale);
            return;
        }

        // Liquid hydrogen into the lift cells: the cryotanks' boil-off always, and the top-up valve
        // when open, while the cells have room (EnvelopeMath: below full cells). Next step's gas
        // reading sees it.
        double toppedUp = TopUp(envelopeParts, tankParts, settings, rho, dt);

        // Generators: burn fuel for what they stored last step and keep its weight in water, then take
        // orders for this one. They follow the fans' draw; the battery covers the difference. Gas
        // the lift cells vented this step goes to hydrogen fuel cells before the tanks, so venting
        // costs lift but not fuel.
        double ventPool = ventH2, burnedVent = 0.0, burnedLift = 0.0;
        var orders = new List<GeneratorPart.Order>(genParts.Count);
        double genW = 0.0, genRated = 0.0, demand = 0.0;
        string genNote = "";
        foreach ((Part _, FanPart.Spec spec) in fanParts) demand += spec.PowerW * cmd.Throttle;
        foreach (Part p in podParts)
        {
            (double liftW, double propW) = LiftPodPart.State(p).Demand();
            demand += liftW + propW;
        }
        foreach (Part p in rotorParts) demand += LiftRotorPart.State(p).Demand(LiftRotorPart.PowerW(p), 0.0).LiftW;
        foreach (Part p in pusherParts) demand += PusherPropPart.State(p).Demand(0.0, PusherPropPart.PowerW(p)).PropW;
        foreach ((Part _, GeneratorSpec spec) in genParts) genRated += spec.RatedW;
        foreach ((Part part, GeneratorSpec spec) in genParts)
        {
            GeneratorPart.Order order = GeneratorPart.OrderFor(part);
            double stored = GeneratorPart.TakeProduced(order);
            if (stored > 0.0)
            {
                double fuelKg = spec.FuelKg(stored), fromVent = 0.0;
                if (spec.Fuel == "hydrogen")
                {
                    fromVent = Math.Min(ventPool, fuelKg);
                    ventPool -= fromVent;
                    burnedVent += fromVent;
                    // Then lift hydrogen the autopilot has marked as surplus to the climb ahead. Like
                    // vent gas it was not tank weight, so its water goes overboard.
                    double fromLift = Math.Min(Math.Max(0.0, settings.LiftFuelKg - burnedLift), fuelKg - fromVent);
                    if (fromLift > 0.0 && hydrogen > 0.0)
                    {
                        fromLift = Math.Min(fromLift, hydrogen - burnedLift);
                        burnedLift += fromLift;
                        fromVent += fromLift;
                    }
                }
                Draw(tankParts, spec.Fuel, fuelKg - fromVent);
                // Keep as much water as the fuel from the tanks weighed, as the Zeppelins' exhaust
                // condensers did, so running the engines leaves the craft's weight where it was.
                // Combustion makes more (it adds the air's oxygen); the rest goes overboard, and
                // so does the water from vent gas, which was leaving anyway.
                Fill(tankParts, "water", Math.Min(spec.WaterKg(stored), fuelKg - fromVent));
            }
            genW += order.Watts;

            double fuel = Sum(tankParts, spec.Fuel);
            if (!settings.GeneratorsOn) order.Watts = 0.0;
            else if (rho < GeneratorSpec.MinAirDensity) { order.Watts = 0.0; genNote = "no air to burn"; }
            else if (fuel <= 0.0) { order.Watts = 0.0; genNote = $"out of {spec.Fuel}"; }
            else order.Watts = spec.LoadFollow(demand * spec.RatedW / genRated);
            orders.Add(order);
        }
        if (burnedLift > 0.0 && hydrogen > 0.0)
        {
            foreach (Part e in envelopeParts)
            {
                double h = EnvelopePart.HydrogenKg(e, rho);
                EnvelopePart.SetHydrogenKg(e, h - burnedLift * h / hydrogen);
            }
            settings.LiftFuelKg = Math.Max(0.0, settings.LiftFuelKg - burnedLift);
        }
        foreach ((Part part, TankSpec spec) in tankParts) massChanged |= TankPart.ApplyMass(part, spec);
        water = Sum(tankParts, "water");

        PhysicsStates ps = vehicle.GetPhysicsStatesMutable();
        if (massChanged)
        {
            tree.RefreshStaticMass();
            ps.Props.InertMassPropsAsmb = tree.ComputeInertMassPropertiesAsmb().EnsureNonzero();
            ps.Props.RecomputeMassProperties(tree.SubstanceStores, tree.Moles.States);
        }

        (double3 dragPos, double3 dragNeg) = WriteDrag(ref ps.Props, hulls, anyOther, otherMin, otherMax);

        // Fans: ask KSA's electrical system for power now, push with what it delivered last step.
        double delivered = 0.0, rated = 0.0;
        foreach ((Part part, FanPart.Spec spec) in fanParts)
        {
            FanPart.Command(part, spec, cmd.Throttle);
            double w = FanPart.DeliveredW(part);
            delivered += w;
            rated += spec.PowerW;
            doubleQuat q = part.Asmb2VehicleAsmb;
            double3 dir = Math.Cos(tilt) * double3.UnitX.Transform(q) + Math.Sin(tilt) * double3.UnitZ.Transform(q);
            fans.Add(new AirshipForcesHook.Fan(part.PositionVehicleAsmb, dir, FanMath.DiskAreaM2(spec.DiameterM), w));
        }

        // Lift pods: tilt with the fans; the lift rotors run in vertical lift mode and fold otherwise.
        var pods = new List<AirshipForcesHook.LiftPod>(podParts.Count);
        double podW = 0.0, podSpin = 0.0, podFold = 0.0;
        // In vertical lift mode the climb keys work the lift rotors and the elevators hold level.
        int liftUnits = podParts.Count + rotorParts.Count;
        bool hovering = liftUnits > 0 && LiftPodSpec.LiftRotorWanted(settings.FanTiltDeg);
        double liftThrottle = !settings.FansOn ? 0.0
            : !double.IsNaN(settings.LiftThrottleAuto) ? Math.Clamp(settings.LiftThrottleAuto, 0.0, 1.0)
            : LiftPodSpec.LiftThrottle(cmd.Throttle, cmd.Pitch);

        // Venting guard: from 60 m under the height where helium would start to vent (the cells
        // full of helium alone, every bit of hydrogen gone first), looking 15 s ahead at the
        // present climb, it eases the lift rotors off, past half way reverses them, and noses down
        // in forward flight. Hydrogen venting below that is allowed: it is cheap, and the fuel
        // cells burn it.
        double guard = settings.VentGuard
            ? GuardLevel(vehicle, hullVolume > 0.0 ? (gas - hydrogen) / EnvelopeMath.HeliumToAir / hullVolume : 0.0)
            : 0.0;
        settings.Guard = guard;
        // The guard pushes down with lift rotors that are out and running, or with the elevators
        // once there is airspeed for them.
        double guardAirspeed = vehicle.GetSurfaceVelocityCci().Length();
        settings.GuardBlocked = !settings.FansOn && liftUnits > 0 ? "the motors are off"
            : !hovering && guardAirspeed < GuardElevatorSpeed ? "the lift rotors are stowed and it is too slow for the elevators"
            : null;
        bool liftReverse = false;
        if (guard > 0.0)
        {
            liftReverse = guard > 0.5;
            liftThrottle = liftReverse ? (guard - 0.5) * 2.0 : liftThrottle * (1.0 - 2.0 * guard);
            if (cmd.Pitch > 0.0) cmd = cmd with { Pitch = cmd.Pitch * (1.0 - guard) };
        }
        if (liftUnits > 0 && !settings.PodTiltSet)
        {
            // A craft with lift rotors starts in vertical lift mode, the way it sits on the ground.
            settings.PodTiltSet = true;
            settings.FanTiltDeg = AirshipControl.FanTiltMaxDeg;
        }
        if (rotorParts.Count + pusherParts.Count > 0)
        {
            // The separate units: lift rotors fixed upright, run in vertical lift mode and folded
            // otherwise; pushers on the throttle in every mode, swinging to steer.
            AirshipForcesHook.Hull h0 = hulls[0];
            double3 lateral0 = double3.Cross(h0.UpAsmb, h0.AxisAsmb);
            double airspeed0 = vehicle.GetSurfaceVelocityCci().Length();
            double3 com = vehicle.CenterOfMassAsmb;
            foreach (Part p in rotorParts)
            {
                AirshipForcesHook.LiftPod unit = LiftRotorPart.Step(p, settings, h0.AxisAsmb, hovering, liftThrottle, dt, liftReverse);
                pods.Add(unit);
                podW += unit.LiftW;
                LiftPodState st = LiftRotorPart.State(p);
                podSpin += st.LiftSpin / liftUnits;
                podFold += st.Fold / liftUnits;
            }
            settings.PusherModeActive = PickPusherMode(vehicle, settings, hovering, liftThrottle, airspeed0);
            var frame = new PusherPropPart.Frame(lateral0, h0.UpAsmb, h0.AxisAsmb, com, settings.PusherModeActive,
                settings.FansOn ? cmd.Throttle : 0.0, liftThrottle,
                // Last step's control surfaces, stability assist included, so the pushers help it. In
                // vertical lift mode the pitch keys work the lift rotors and the elevators only level,
                // so the pilot's pitch goes to the pushers on top.
                settings.RudderShown, Math.Clamp(settings.ElevatorShown + (hovering ? cmd.Pitch : 0.0), -1.0, 1.0),
                settings.RollShown, airspeed0, settings.PusherLiftTiltDeg, settings.PusherManualSwingDeg);
            foreach (Part p in pusherParts)
            {
                AirshipForcesHook.LiftPod unit = PusherPropPart.Step(p, frame, dt);
                pods.Add(unit);
                podW += unit.PropW;
            }
        }
        if (podParts.Count > 0)
        {
            // A craft with lift pods starts in vertical lift mode, the way it sits on the ground.
            if (!settings.PodTiltSet)
            {
                settings.PodTiltSet = true;
                settings.FanTiltDeg = AirshipControl.FanTiltMaxDeg;
            }
            AirshipForcesHook.Hull h = hulls[0];
            double3 lateral = double3.Cross(h.UpAsmb, h.AxisAsmb);
            double airspeed = vehicle.GetSurfaceVelocityCci().Length();
            foreach (Part p in podParts)
            {
                AirshipForcesHook.LiftPod pod = LiftPodPart.Step(p, settings, h.AxisAsmb, lateral, settings.FanTiltDeg,
                    cmd.Throttle, liftThrottle, airspeed, dt, liftReverse);
                pods.Add(pod);
                podW += pod.LiftW + pod.PropW;
                LiftPodState st = LiftPodPart.State(p);
                podSpin += st.LiftSpin / liftUnits;
                podFold += st.Fold / liftUnits;
            }
        }

        // The volume key must never be zero or shared with "no airship"; a craft with no gas left
        // still registers a hair of volume.
        float totalVolume = (float)Math.Max(gasVolume, 1e-3);
        ps.Props.TotalVolume = totalVolume;
        if (RegisteredVolume.TryGetValue(vehicle, out float old) && old != totalVolume) AirshipForcesHook.Forget(old);
        RegisteredVolume[vehicle] = totalVolume;
        double3 centre = gasVolume > 0.0 ? moment / gasVolume : double3.Zero;
        AirshipForcesHook.Register(totalVolume, new AirshipForcesHook.Shape(
            float3.Pack(centre), hulls.ToArray(), fans.ToArray(), wings.ToArray(),
            cmd.Yaw, hovering ? 0.0 : cmd.Pitch, cmd.Roll, settings.HoldLevel || guard > 0.0 || !double.IsNaN(autopilotTrimDeg),
            ((double.IsNaN(autopilotTrimDeg) ? settings.PitchTrimDeg : autopilotTrimDeg) - guard * GuardNoseDownDeg) * Math.PI / 180.0,
            orders.ToArray(),
            pods.ToArray(), settings, vehicle.IsStabilizationOn(), gearContacts, dragPos, dragNeg));

        double totalMass = ps.Props.TotalMass;
        double netLift = gasVolume * rho - totalMass;
        Situation situation = ps.Props.Situation;

        // KSA freezes a craft that holds still in air for a second (UpdateActivity then
        // TryToPutOnRails), which pins a balanced airship in mid-air as Landed. Keep the clock at
        // zero while airborne, and wake a sleeping craft that the air would lift or the fans push.
        if (!situation.IsOnRails())
        {
            if (!situation.HasAnyContact()) ps.Props.MotionlessTime = 0f;
        }
        else if (rho > 0.0 && (netLift > 0.0 || cmd.Throttle > 0.0 && fanParts.Count + podParts.Count + pusherParts.Count > 0))
        {
            ps.Props.SetOnRails(false);
        }

        (double trimFore, double trimAft, double trimCapacity) = Trim(trimTanks, hulls, AutoPump(settings, vehicle, centre, hulls), dt);
        double bestTrim = BestTrimDeg(hulls, wings);
        Last[vehicle] = new Reading(envelopes, hullVolume, gasVolume, gas, fullGas, envelopeMass, totalMass,
            rho, netLift, hullVolume > 0.0 ? displaced / hullVolume : 0.0, situation,
            fanParts.Count, delivered, rated, tanks, water, waterCapacity, wings.Count, cmd,
            genParts.Count, genW, genRated, Sum(tankParts, "diesel"), Sum(tankParts, "hydrogen"), genNote,
            liftUnits, podW, podSpin, podFold, centre,
            pods.Count > 0 ? pods.Aggregate(double3.Zero, (a, p) => a + p.PositionAsmb) / pods.Count : double3.Zero,
            hulls.Count > 0 ? hulls[0].AxisAsmb : double3.UnitX, hulls.Count > 0 ? hulls[0].UpAsmb : double3.UnitZ,
            hydrogen, trimFore, trimAft, trimCapacity,
            dt > 0.0 ? ventHe / dt : 0.0, dt > 0.0 ? (ventH2 - burnedVent) / dt : 0.0, valveH2 > 0.0,
            dt > 0.0 ? burnedVent / dt : 0.0, dt > 0.0 ? toppedUp / dt : 0.0, Sum(tankParts, "hydrogen", cryoOnly: true),
            hullVolume > 0.0 ? (gas - hydrogen) / EnvelopeMath.HeliumToAir / hullVolume : 0.0,
            AeroLiftPerQ(hulls, wings, bestTrim),
            podParts.Select(_ => new LiftUnit(LiftPodSpec.LiftDiskM2, LiftPodSpec.LiftPowerW, LiftPodSpec.LiftEfficiency))
                .Concat(rotorParts.Select(p => new LiftUnit(LiftRotorPart.DiskM2(p), LiftRotorPart.PowerW(p), LiftRotorSpec.Efficiency)))
                // Pushers swung up for maximum lift, by how much of their thrust then points up.
                .Concat(pusherParts.Select(p => new LiftUnit(PusherPropPart.DiskM2(p), PusherPropPart.PowerW(p),
                    PusherSpec.HoverEfficiency * PusherPropPart.UpShare(p, hulls.Count > 0 ? hulls[0].UpAsmb : double3.UnitX))))
                .ToArray(),
            pusherParts.Count, bestTrim,
            CruiseEstimateMps(
                pusherParts.Sum(PusherPropPart.PowerW) * PusherSpec.Efficiency + podParts.Count * LiftPodSpec.PropPowerW * LiftPodSpec.PropEfficiency
                    + rated * FanEfficiencyForCruise,
                hulls.Sum(x => x.AxialCdA) + pods.Sum(x => x.CdA) + wings.Sum(x => x.Area * AirshipAero.WingCd0) + (anyOther ? OtherCdAGuessM2 : 0.0)),
            genParts.Sum(g => g.Spec.MinThrottle * g.Spec.RatedW), pusherParts.Sum(PusherPropPart.PowerW));
        settings.VentedHydrogenKg -= burnedVent;
    }

    /// <summary>
    /// Lift per unit dynamic pressure at the autopilot's largest nose-up trim, m2: the hulls and
    /// the wings, each wing by how flat it lies to the first hull's up axis (a fin adds nothing).
    /// </summary>
    private static double AeroLiftPerQ(List<AirshipForcesHook.Hull> hulls, List<AirshipForcesHook.Wing> wings, double alphaDeg)
    {
        double alpha = alphaDeg * Math.PI / 180.0;
        double3 up = hulls.Count > 0 ? hulls[0].UpAsmb : double3.UnitX;
        double sum = 0.0;
        foreach (AirshipForcesHook.Hull h in hulls) sum += h.LiftArea * AirshipAero.HullCl(alpha);
        double3 axis = hulls.Count > 0 ? hulls[0].AxisAsmb : -double3.UnitZ;
        foreach (AirshipForcesHook.Wing w in wings)
        {
            // Incidence: the chord's tilt from the hull's axis, nose up positive, whichever way
            // up the panel is fitted (a right wing is a left one turned over).
            double3 chord = double3.Dot(w.ChordAsmb, axis) >= 0.0 ? w.ChordAsmb : -w.ChordAsmb;
            double incidence = Math.Atan2(double3.Dot(chord, up), double3.Dot(chord, axis));
            // Twist is in the panel's own frame: an upside-down panel sees the angle the other way round.
            double side = double3.Dot(w.NormalAsmb, up) >= 0.0 ? 1.0 : -1.0;
            sum += w.Area * side * AirshipForcesHook.TwistedCl(w, side * (alpha + incidence)) * Math.Abs(double3.Dot(w.NormalAsmb, up));
        }
        return sum;
    }

    /// <summary>
    /// The nose-up trim this craft gets most from, degrees: the trim panel's limit, or 90% of the
    /// angle where its hulls and wings together stop gaining lift if that comes first (a wing
    /// stalls well before a hull does). The autopilot trims no further.
    /// </summary>
    private static double BestTrimDeg(List<AirshipForcesHook.Hull> hulls, List<AirshipForcesHook.Wing> wings)
    {
        double best = 1.0, bestLift = double.NegativeInfinity;
        for (double a = 1.0; a <= AirshipControl.PitchTrimMaxDeg + 1e-9; a += 0.5)
        {
            double l = AeroLiftPerQ(hulls, wings, a);
            if (l <= bestLift) break;
            (best, bestLift) = (a, l);
        }
        return best >= AirshipControl.PitchTrimMaxDeg ? best : 0.9 * best;
    }

    /// <summary>
    /// Level cruise speed the craft's propellers and fans can hold at sea level, m/s: thrust about
    /// efficiency times power over speed, against drag over its nose-first drag area, so speed is
    /// the cube root of 2 eta P over rho CdA. NaN with nothing to push it.
    /// </summary>
    public static double CruiseEstimateMps(double pushW, double cdaM2) =>
        pushW > 0.0 && cdaM2 > 0.0 ? Math.Cbrt(2.0 * pushW / (EnvelopeMath.SeaLevelAirDensity * cdaM2)) : double.NaN;

    /// <summary>
    /// The cruise speed to plan with, m/s: what the autopilot has seen this craft hold, or the
    /// estimate from its power and drag until it has, or the old default with neither.
    /// </summary>
    public static double CruiseMps(Reading r, AirshipControl.Settings set) =>
        set.CruiseMpsSeen > 0.0 ? set.CruiseMpsSeen
        : double.IsFinite(r.CruiseEstimateMps) ? r.CruiseEstimateMps
        : RangeMap.DefaultCruiseMps;

    /// <summary>Top-up valve flow, kg/s of hydrogen: each kilogram adds about 13 kg of lift.</summary>
    public const double TopUpKgPerSecond = 0.5;

    /// <summary>Cryotank boil-off, share of its contents a day (insulated carbon tanks: 0.1-1%).</summary>
    public const double BoilOffPerDay = 0.005;

    /// <summary>
    /// Moves liquid hydrogen from the cryotanks into the envelopes' hydrogen: the boil-off, and the
    /// top-up valve's flow when open, no more than the cells have room for. Returns kg moved.
    /// </summary>
    private static double TopUp(List<Part> envelopes, List<(Part Part, TankSpec Spec)> tanks,
        AirshipControl.Settings set, double rho, double dt)
    {
        if (envelopes.Count == 0 || dt <= 0.0) return 0.0;
        double cryo = 0.0;
        foreach ((Part p, TankSpec s) in tanks)
            if (TankPart.IsCryo(s)) cryo += TankPart.Kg(p, s);
        if (cryo <= 0.0) return 0.0;
        double room = 0.0, volume = 0.0;
        foreach (Part e in envelopes)
        {
            double v = EnvelopePart.VolumeM3(e);
            volume += v;
            double displaced = EnvelopeMath.DisplacedAirKg(EnvelopePart.GasKg(e, rho), EnvelopePart.HydrogenKg(e, rho));
            room += Math.Max(0.0, v * rho - displaced) * EnvelopeMath.HydrogenToAir;
        }
        double want = cryo * BoilOffPerDay / 86400.0 * dt + (set.TopUpOpen ? TopUpKgPerSecond * dt : 0.0);
        double move = Math.Min(want, cryo);
        // Boil-off has to go somewhere: past full cells it overflows and vents next step.
        if (set.TopUpOpen) move = Math.Min(move, Math.Max(room, cryo * BoilOffPerDay / 86400.0 * dt));
        if (move <= 0.0) return 0.0;
        double left = move;
        foreach ((Part p, TankSpec s) in tanks)
        {
            if (!TankPart.IsCryo(s) || left <= 0.0) continue;
            double have = TankPart.Kg(p, s), take = Math.Min(have, left);
            TankPart.SetKg(p, s, have - take);
            left -= take;
        }
        foreach (Part e in envelopes)
            EnvelopePart.SetHydrogenKg(e, EnvelopePart.HydrogenKg(e, rho) + (move - left) * EnvelopePart.VolumeM3(e) / volume);
        if (set.TopUpOpen && room <= 1e-6) set.TopUpOpen = false;
        return move - left;
    }

    /// <summary>The venting guard acts from this far under the full-cells height, m, looking this far ahead, s.</summary>
    public const double GuardBandM = 60.0, GuardLookaheadS = 15.0;

    /// <summary>Below this airspeed the elevators cannot push the craft down for the guard, m/s.</summary>
    public const double GuardElevatorSpeed = 8.0;

    /// <summary>The nose-down the guard asks of the elevators at full strength, degrees.</summary>
    public const double GuardNoseDownDeg = 8.0;

    /// <summary>
    /// How hard the venting guard should act, 0 to 1: 0 more than GuardBandM under the height
    /// where the cells fill (with the climb carried GuardLookaheadS ahead), 1 at it or above.
    /// </summary>
    /// <summary>Height above sea level where the air is this thin (the cells fill), m, or NaN.</summary>
    public static double FullCellsAltitude(Vehicle vehicle, double fullCellsDensity)
    {
        return AirDensity.AltitudeOf(vehicle.Parent, fullCellsDensity);
    }

    private static double GuardLevel(Vehicle vehicle, double fullCellsDensity)
    {
        double fullAt = FullCellsAltitude(vehicle, fullCellsDensity);
        if (double.IsNaN(fullAt)) return 0.0;
        double3 up = vehicle.Orbit.StateVectors.PositionCci.Normalized();
        double climb = double3.Dot(vehicle.GetSurfaceVelocityCci(), up);
        double ahead = vehicle.GetBarometricAltitude() + Math.Max(0.0, climb) * GuardLookaheadS;
        return Math.Clamp((ahead - (fullAt - GuardBandM)) / GuardBandM, 0.0, 1.0);
    }

    /// <summary>Auto trim starts pumping with the mass centre this far fore or aft of the gas, m, and stops this close.</summary>
    public const double AutoTrimStartM = 0.05, AutoTrimStopM = 0.01;

    /// <summary>
    /// The trim pump's direction: the panel's, or with auto trim on, whatever brings the mass
    /// centre under the buoyancy centre along the hull. Mass ahead pumps aft.
    /// </summary>
    private static int AutoPump(AirshipControl.Settings set, Vehicle vehicle, double3 buoyancyCentre, List<AirshipForcesHook.Hull> hulls)
    {
        if (set.TrimPump != 0 || !set.AutoTrim || hulls.Count == 0)
        {
            set.AutoTrimDir = 0;
            return set.TrimPump;
        }
        double ahead = double3.Dot(vehicle.CenterOfMassAsmb - buoyancyCentre, hulls[0].AxisAsmb);
        if (set.AutoTrimDir == 0 && Math.Abs(ahead) > AutoTrimStartM) set.AutoTrimDir = ahead > 0.0 ? -1 : 1;
        else if (set.AutoTrimDir != 0 && (Math.Abs(ahead) < AutoTrimStopM || Math.Sign(ahead) == set.AutoTrimDir)) set.AutoTrimDir = 0;
        return set.AutoTrimDir;
    }

    /// <summary>Trim pump flow, kg/s: a 20 kg/s pump moves a tonne in under a minute.</summary>
    public const double TrimPumpKgPerSecond = 20.0;

    /// <summary>
    /// Pumps water between the foremost and aftmost trim tanks (along the first hull's axis) and
    /// returns what each holds and one's capacity.
    /// </summary>
    private static (double Fore, double Aft, double Capacity) Trim(List<(Part Part, TankSpec Spec)> tanks,
        List<AirshipForcesHook.Hull> hulls, int pump, double dt)
    {
        if (tanks.Count < 2 || hulls.Count == 0) return (0.0, 0.0, 0.0);
        double3 axis = hulls[0].AxisAsmb;
        (Part Part, TankSpec Spec) fore = tanks[0], aft = tanks[0];
        foreach (var t in tanks)
        {
            double along = double3.Dot(t.Part.PositionVehicleAsmb, axis);
            if (along > double3.Dot(fore.Part.PositionVehicleAsmb, axis)) fore = t;
            if (along < double3.Dot(aft.Part.PositionVehicleAsmb, axis)) aft = t;
        }
        double f = TankPart.Kg(fore.Part, fore.Spec), a = TankPart.Kg(aft.Part, aft.Spec);
        if (pump != 0)
        {
            var (from, to) = pump > 0 ? (aft, fore) : (fore, aft);
            double have = pump > 0 ? a : f, room = to.Spec.CapacityKg - (pump > 0 ? f : a);
            double move = Math.Min(TrimPumpKgPerSecond * dt, Math.Min(have, room));
            TankPart.SetKg(from.Part, from.Spec, have - move);
            TankPart.SetKg(to.Part, to.Spec, to.Spec.CapacityKg - room + move);
            f = TankPart.Kg(fore.Part, fore.Spec);
            a = TankPart.Kg(aft.Part, aft.Spec);
        }
        return (f, a, fore.Spec.CapacityKg);
    }

    /// <summary>Ground crew: every envelope full and every tank topped up again.</summary>
    public static void Refill(Vehicle vehicle)
    {
        PartStore.Clear(vehicle.Id);
        ReadOnlySpan<Part> parts = vehicle.Parts.Parts;
        for (int i = 0; i < parts.Length; i++)
        {
            if (EnvelopePart.Is(parts[i])) EnvelopePart.Refill(parts[i]);
            if (TankPart.Find(parts[i]) is { } tank) TankPart.Refill(parts[i], tank);
        }
    }

    private static double Sum(List<(Part Part, TankSpec Spec)> tanks, string contents, bool cryoOnly = false)
    {
        double kg = 0.0;
        foreach ((Part p, TankSpec s) in tanks)
            if (s.Contents == contents && (!cryoOnly || TankPart.IsCryo(s))) kg += TankPart.Kg(p, s);
        return kg;
    }

    /// <summary>Takes kg out of every tank of this contents in proportion to what each holds.</summary>
    private static void Draw(List<(Part Part, TankSpec Spec)> tanks, string contents, double kg)
    {
        double total = Sum(tanks, contents);
        if (total <= 0.0) return;
        double share = Math.Min(1.0, kg / total);
        foreach ((Part p, TankSpec s) in tanks)
            if (s.Contents == contents) TankPart.SetKg(p, s, TankPart.Kg(p, s) * (1.0 - share));
    }

    /// <summary>Puts kg into tanks of this contents that have room, in part order; the rest is vented.</summary>
    private static void Fill(List<(Part Part, TankSpec Spec)> tanks, string contents, double kg)
    {
        foreach ((Part p, TankSpec s) in tanks)
        {
            if (kg <= 0.0) return;
            if (s.Contents != contents) continue;
            double have = TankPart.Kg(p, s);
            double add = Math.Min(kg, s.CapacityKg - have);
            if (add > 0.0) TankPart.SetKg(p, s, have + add);
            kg -= add;
        }
    }

    private static AirshipForcesHook.Hull Hull(Part part, double volume)
    {
        double3 s = part.Scale;
        double length = EnvelopeMath.LengthM(s.X);
        double diameter = EnvelopeMath.DiameterM(Math.Max(s.Y, s.Z));
        doubleQuat q = part.Asmb2VehicleAsmb;
        return new AirshipForcesHook.Hull(
            part.PositionVehicleAsmb,
            double3.UnitX.Transform(q), double3.UnitZ.Transform(q),
            AirshipAero.AxialCdA(volume), AirshipAero.CrossCdA(length, diameter),
            EnvelopeMath.CrossflowDamping(length, diameter),
            AirshipAero.FinPairAreaM2(s.X, Math.Max(s.Y, s.Z)), AirshipAero.FinArmM(length),
            AirshipAero.HullLiftArea(volume), AirshipAero.FinRollArmM(Math.Max(s.Y, s.Z)));
    }

    /// <summary>Whether a point lies inside one of the hulls, each taken as an ellipsoid.</summary>
    private static bool InsideAHull(double3 p, List<(double3 Centre, double3 Axis, double HalfLength, double Radius)> hulls)
    {
        foreach (var h in hulls)
        {
            double3 d = p - h.Centre;
            double along = double3.Dot(d, h.Axis) / h.HalfLength;
            double across = (d - double3.Dot(d, h.Axis) * h.Axis).Length() / h.Radius;
            if (along * along + across * across < 1.0) return true;
        }
        return false;
    }

    /// <summary>
    /// Per-body-axis drag area: the hulls by their own model, everything else outside them as one
    /// box with the mod's own figures (AirshipAero.BoxCdA). Wings and pods are left out: their own
    /// models carry their drag.
    ///
    /// Returned for the forces hook, which applies it blending the axes by the squares of the flow
    /// direction's components. KSA blends them linearly, so 3 degrees of nose-up added 5% of the
    /// hull's broadside drag (over 100 m2) where a real hull feels about 0.3%: a hybrid flying
    /// nose-up on its hull's lift was held to two thirds of its speed. KSA is left a token area
    /// (it only applies buoyancy while its drag area is above zero) and no skin term.
    /// </summary>
    private static (double3 Pos, double3 Neg) WriteDrag(ref VehicleProperties props, List<AirshipForcesHook.Hull> hulls,
        bool anyOther, double3 min, double3 max)
    {
        double3 hull = double3.Zero;
        foreach (AirshipForcesHook.Hull h in hulls)
        {
            hull += new double3(
                AirshipAero.CdAAlong(h.AxisAsmb.X, h.AxialCdA, h.CrossCdA),
                AirshipAero.CdAAlong(h.AxisAsmb.Y, h.AxialCdA, h.CrossCdA),
                AirshipAero.CdAAlong(h.AxisAsmb.Z, h.AxialCdA, h.CrossCdA));
        }

        double3 pos = hull, neg = hull;
        if (anyOther)
        {
            double3 d = max - min;
            double3 faces = new(d.Y * d.Z, d.X * d.Z, d.X * d.Y);
            double surface = 2.0 * (faces.X + faces.Y + faces.Z);
            double3 axis = hulls.Count > 0 ? hulls[0].AxisAsmb : double3.UnitZ;
            var box = new double3(
                AirshipAero.BoxCdA(faces.X, Math.Abs(axis.X), surface),
                AirshipAero.BoxCdA(faces.Y, Math.Abs(axis.Y), surface),
                AirshipAero.BoxCdA(faces.Z, Math.Abs(axis.Z), surface));
            pos += box;
            neg += box;
        }
        var token = new float3(TokenCdAM2, TokenCdAM2, TokenCdAM2);
        props.AerodynamicCdABody = new BoundingBoxCdA { Positive = token, Negative = token };
        props.TotalSurfaceArea = 0f;
        return (pos, neg);
    }

    /// <summary>The drag area left with KSA, m2: enough to keep its buoyancy term running.</summary>
    private const float TokenCdAM2 = 1e-3f;
}
