using System.Runtime.CompilerServices;
using Airships.Sim;
using Brutal.Numerics;
using KSA;

namespace Airships;

/// <summary>
/// The LTAK landing gear. KSA's own KeyframeAnimationModule plays the deploy animation (doors
/// open, then the leg drops) and moves the wheels' colliders with it. This adds:
///
/// - A whole-craft switch for the G key and the scripted tests: every unit aboard goes the same way.
/// - The rocking carriage. Once a unit is down, its carriage tilts about its pivot so both wheels
///   meet the ground, up to the 30 degrees of the owner's rig, and levels again as the wheels
///   leave it. The suspension follows as in the owner's GearRig: each sleeve stays on the leg and
///   aims at its rod, each rod rides the carriage and aims back at its sleeve. The wheels'
///   colliders move with the carriage, so the tilt is real contact, not just the picture.
/// - Rolling wheels. A wheel on the ground turns at the ground speed along the gear over its
///   radius; off the ground it runs down to a stop.
/// - Suspension. Each leg is a spring and damper (GearMath): the inner rod slides up into its
///   sleeve, carrying the carriage, wheels and shock links with it, and pushes back on the craft
///   with the spring rate and damping set in the panel. The panel's ride height shortens every leg
///   the same way (kneeling). The tyres grip sideways and roll freely along, or hold with the
///   brakes on. The wheel colliders are a little smaller than the wheels, so they only meet the
///   ground once a leg runs out of travel; until then the spring carries the craft. Long physics
///   steps (physics warp) hold each leg where it is and leave the craft on the colliders, since a
///   spring force held for seconds would throw it.
/// - The ground is KSA's terrain height map: a launch pad or building under the wheels is not
///   seen by the springs, and the colliders meet it rigidly.
///
/// Size: a gear part at Scale s (PartSize) is s times the model. Points read from the animation
/// are in the model's units and go to metres through Cci; the leg's travel, kneel, the wheel
/// radius and reach are metres, s times the model's, and the spring rate rises by s squared so a
/// craft s cubed heavier sits the same share down its s times longer travel.
///
/// KSA leaves the sub-parts alone once the animation has finished, so the carriage is posed from
/// the animation's end state only while the unit is fully down; deploying or retracting, KSA's
/// animation drives everything.
/// </summary>
internal static class LandingGear
{
    public const string PartId = "Airships_Prefab_LandingGear";

    /// <summary>Carriage tilt limit (the owner's rig keys 30 degrees) and rate.</summary>
    private const double MaxTiltRad = 30.0 * Math.PI / 180.0;
    private const double TiltRateRadPerS = 45.0 * Math.PI / 180.0;

    /// <summary>The carriage follows the ground with its lower wheel within this height of it, m, fully within the second.</summary>
    private const double ReachM = 0.6, FullReachM = 0.1;

    /// <summary>Wheel radius in game, m (0.548 m in the owner's model, halved; AirshipsAssets.xml collider).</summary>
    private const double WheelRadiusM = 0.274;

    public static bool Is(Part? part) => part is { IsSubPart: false } && part.Id == PartId;

    /// <summary>A wheel off the ground slows by this much, rad/s per second.</summary>
    private const double WheelSpinDownRadPerS2 = 4.0;

    /// <summary>A wheel counts as on the ground with its bottom within this of the terrain, m.</summary>
    private const double TouchM = 0.15;

    /// <summary>Above this step the springs hold still, s (KSA steps 1/60 s in real time).</summary>
    private const double MaxSpringStepS = 0.05;

    /// <summary>How fast the legs lengthen or kneel to a new ride height, m/s.</summary>
    private const double KneelRateMPerS = 0.2;

    private sealed class Unit
    {
        public double Tilt;
        public bool Posed;
        public double SpinRate, SpinAngle;
        public double HeightA, HeightB;
        /// <summary>How far the leg is kneeled and pushed in, m, and what it carries, N.</summary>
        public double Kneel, Compression, LoadN;
        /// <summary>The rise the pieces were last posed at, m.</summary>
        public double Lift;
        /// <summary>The craft's lights switch (KSA's U key, Vehicle.LightsOn) as of the last physics step.</summary>
        public bool LightsOn = true;
    }

    /// <summary>One leg's push on the craft: where, and the force, vehicle assembly axes.</summary>
    public readonly record struct Contact(double3 PositionAsmb, double3 ForceAsmb);

    /// <summary>One leg as the panel shows it.</summary>
    public readonly record struct LegState(double CompressionM, double TravelLeftM, double LoadN, bool Down);

    private static readonly ConditionalWeakTable<Part, Unit> Units = new();

    /// <summary>True when any gear unit aboard is down or on its way down.</summary>
    public static bool Wanted(Vehicle vehicle)
    {
        foreach (KeyframeAnimationModule m in vehicle.Parts.Modules.Get<KeyframeAnimationModule>())
            if (Is(m.Parent) && m.TimeGoal > 0f) return true;
        return false;
    }

    /// <returns>How many gear units were told.</returns>
    public static int Set(Vehicle vehicle, bool down)
    {
        int n = 0;
        foreach (KeyframeAnimationModule m in vehicle.Parts.Modules.Get<KeyframeAnimationModule>())
        {
            if (!Is(m.Parent)) continue;
            m.TimeGoal = down ? m.Shared.Duration : 0f;
            n++;
        }
        return n;
    }

    public static int Toggle(Vehicle vehicle) => Set(vehicle, !Wanted(vehicle));

    private static bool TryStates(Vehicle vehicle,
        out ModuleStateful<KeyframeAnimationModule, KeyframeAnimationModule.State, EmptyStruct, EmptyStruct>.StateList states) =>
        vehicle.Parts.States.TryGetTypeList(out states);

    /// <summary>A gear part whose deploy animation has finished and left it down.</summary>
    public static bool IsDown(Part gear)
    {
        if (!Is(gear) || gear.Tree is not { } tree || !tree.States.TryGetTypeList(
                out ModuleStateful<KeyframeAnimationModule, KeyframeAnimationModule.State, EmptyStruct, EmptyStruct>.StateList states))
            return false;
        foreach (KeyframeAnimationModule m in gear.Modules.Get<KeyframeAnimationModule>())
            return states.GetModuleAndState(m).State.DeploymentState == KeyframeAnimationModule.DeploymentState.Deployed;
        return false;
    }

    /// <summary>Whether the craft's lights are switched on (KSA's U key), for this gear's floodlight.</summary>
    public static bool LightsOn(Part gear) => !Units.TryGetValue(gear, out Unit? u) || u.LightsOn;

    /// <summary>Each unit's goal, animation time, s, and carriage tilt, for the test log.</summary>
    public static string Describe(Vehicle vehicle)
    {
        var parts = new List<string>();
        if (!TryStates(vehicle, out var states)) return "no animation states";
        foreach (KeyframeAnimationModule m in vehicle.Parts.Modules.Get<KeyframeAnimationModule>())
        {
            if (!Is(m.Parent)) continue;
            var s = states.GetModuleAndState(m).State;
            double tilt = Units.TryGetValue(m.Parent, out Unit? u) ? u.Tilt * 180.0 / Math.PI : 0.0;
            string wheels = u is null ? "" : $", wheels {u.HeightA:F2}/{u.HeightB:F2} m up, {u.SpinRate:F1} rad/s, " +
                                             $"leg {u.Compression * 100:F1} cm in (kneel {u.Kneel * 100:F0} cm), {u.LoadN / 1000:F1} kN";
            parts.Add($"goal {m.TimeGoal:F2} s at {s.TimeCurrent:F2} s ({s.DeploymentState}), carriage {tilt:F1} deg{wheels}");
        }
        return parts.Count == 0 ? "no gear" : string.Join("; ", parts);
    }

    /// <summary>Each leg aboard, for the panel.</summary>
    public static List<LegState> Legs(Vehicle vehicle)
    {
        var legs = new List<LegState>();
        if (!TryStates(vehicle, out var states)) return legs;
        foreach (KeyframeAnimationModule m in vehicle.Parts.Modules.Get<KeyframeAnimationModule>())
        {
            if (!Is(m.Parent)) continue;
            bool down = states.GetModuleAndState(m).State.DeploymentState == KeyframeAnimationModule.DeploymentState.Deployed;
            Unit? u = Units.TryGetValue(m.Parent, out Unit? found) ? found : null;
            legs.Add(down && u is not null
                ? new LegState(u.Compression, GearMath.TravelM * PartSize.Of(m.Parent) - u.Kneel - u.Compression, u.LoadN, true)
                : new LegState(0.0, 0.0, 0.0, false));
        }
        return legs;
    }

    /// <summary>
    /// Called by the prepare hook each physics step: poses every leg that is down and returns the
    /// pushes of those on the ground, for the forces hook.
    /// </summary>
    public static Contact[] Step(Vehicle vehicle, double dt, AirshipControl.Settings set)
    {
        if (!TryStates(vehicle, out var states)) return [];
        var contacts = new List<Contact>();
        int down = 0;
        foreach (KeyframeAnimationModule m in vehicle.Parts.Modules.Get<KeyframeAnimationModule>())
            if (Is(m.Parent) && states.GetModuleAndState(m).State.DeploymentState == KeyframeAnimationModule.DeploymentState.Deployed)
                down++;
        double massShare = vehicle.TotalMass / Math.Max(down, 1);
        double kneelShare = 1.0 - Math.Clamp(set.GearRideHeight, GearMath.RideHeightMin, 1.0);
        bool springs = dt > 0.0 && dt <= MaxSpringStepS;

        foreach (KeyframeAnimationModule m in vehicle.Parts.Modules.Get<KeyframeAnimationModule>())
        {
            Part gear = m.Parent;
            if (!Is(gear)) continue;
            Unit unit = Units.GetValue(gear, _ => new Unit());
            unit.LightsOn = vehicle.LightsOn;
            if (states.GetModuleAndState(m).State.DeploymentState != KeyframeAnimationModule.DeploymentState.Deployed)
            {
                // KSA's animation has the pieces; start level and fully out next time down.
                unit.Tilt = unit.Compression = unit.LoadN = unit.Lift = 0.0;
                unit.Posed = false;
                continue;
            }
            double g = PartSize.Of(gear);
            double kneelStep = KneelRateMPerS * g * dt;
            unit.Kneel += Math.Clamp(kneelShare * GearMath.TravelM * g - unit.Kneel, -kneelStep, kneelStep);

            double target = GroundTilt(vehicle, gear, m, unit);
            double step = TiltRateRadPerS * dt;
            double tilt = unit.Tilt + Math.Clamp(target - unit.Tilt, -step, step);

            if (springs)
            {
                if (Suspend(vehicle, gear, m, unit, tilt, set, dt, massShare) is { } contact) contacts.Add(contact);
            }

            if (unit.LoadN > 0.0 || Math.Min(unit.HeightA, unit.HeightB) < TouchM * g)
                unit.SpinRate = AlongGear(vehicle, gear) / (WheelRadiusM * g);
            else
                unit.SpinRate -= Math.Sign(unit.SpinRate) * Math.Min(Math.Abs(unit.SpinRate), WheelSpinDownRadPerS2 * dt);
            unit.SpinAngle = (unit.SpinAngle + unit.SpinRate * dt) % (2.0 * Math.PI);

            double lift = unit.Kneel + unit.Compression;
            bool moved = !unit.Posed || tilt != unit.Tilt || Math.Abs(lift - unit.Lift) > 1e-4;
            if (!moved && unit.SpinRate == 0.0) continue;
            unit.Tilt = tilt;
            unit.Posed = true;
            if (moved) unit.Lift = lift;
            Pose(gear, m, tilt, unit.SpinAngle, moved, unit.Lift / g);
        }
        return contacts.ToArray();
    }

    /// <summary>
    /// The leg's spring and tyres: how far the ground pushes it in, and the push on the craft at
    /// the carriage pivot, null when its wheels are clear of the ground. Also sets the wheels'
    /// heights above the ground, as posed.
    /// </summary>
    private static Contact? Suspend(Vehicle vehicle, Part gear, KeyframeAnimationModule m, Unit unit, double tilt,
        AirshipControl.Settings set, double dt, double massShare)
    {
        unit.Compression = unit.LoadN = 0.0;
        if (vehicle.Orbit.Parent is not Celestial body) return null;
        Part? a = Piece(gear, "WheelR"), b = Piece(gear, "WheelF"), c = Piece(gear, "Carriage");
        if (a is null || b is null || c is null || !End(m, a, out double3 pa, out _) ||
            !End(m, b, out double3 pb, out _) || !End(m, c, out double3 pivot, out _)) return null;

        // The wheels with the leg at its set length, carriage tilted (model units; Cci scales).
        double g = PartSize.Of(gear);
        doubleQuat turn = AboutY(tilt);
        double3 kneel = new(0.0, 0.0, unit.Kneel / g);
        double ha = Clearance(vehicle, body, gear, pivot + kneel + (pa - pivot).Transform(turn));
        double hb = Clearance(vehicle, body, gear, pivot + kneel + (pb - pivot).Transform(turn));
        doubleQuat toBody = Body2Cci(vehicle, body).Inverse();
        double3 upBody = Cci(vehicle, body, gear, pivot).Normalized().Transform(toBody);
        double3 legBody = double3.UnitZ.Transform(gear.Asmb2VehicleAsmb);
        double legUp = double3.Dot(legBody, upBody);
        double compression = GearMath.Compression(Math.Min(ha, hb), legUp, GearMath.TravelM * g - unit.Kneel);
        unit.HeightA = ha + compression * legUp;
        unit.HeightB = hb + compression * legUp;
        unit.Compression = compression;
        if (compression <= 0.0) return null;

        // The pivot's ground velocity, from the craft's and its turn.
        double3 pivotAsmb = (g * pivot + new double3(0.0, 0.0, unit.Kneel + compression)).Transform(gear.Asmb2VehicleAsmb) +
                            gear.PositionVehicleAsmb;
        double3 velocity = vehicle.GetSurfaceVelocityCci().Transform(toBody) +
                           double3.Cross(vehicle.BodyRates, pivotAsmb - vehicle.CenterOfMassAsmb);
        double closing = -double3.Dot(velocity, upBody) / Math.Max(legUp, 0.2);
        double k = Math.Clamp(set.GearStiffnessKNPerM, GearMath.StiffnessMinKNPerM, GearMath.StiffnessMaxKNPerM) * 1000.0 * g * g;
        double damping = GearMath.DampingNsPerM(k, Math.Clamp(set.GearDamping, 0.0, GearMath.DampingMax), massShare);
        double load = GearMath.LoadN(compression, closing, k, damping);
        unit.LoadN = load;

        // Tyres: along the carriage they roll (or brake), across it they grip.
        double3 ahead = double3.UnitX.Transform(gear.Asmb2VehicleAsmb);
        ahead = (ahead - double3.Dot(ahead, upBody) * upBody).NormalizeOrZero();
        double3 side = double3.Cross(upBody, ahead);
        double window = GearMath.SlipWindowMPerS(load, GearMath.Grip, dt, massShare);
        double along = GearMath.TyreN(load, double3.Dot(velocity, ahead),
            set.GearBrakes ? GearMath.Grip : GearMath.RollingResistance, window);
        double across = GearMath.TyreN(load, double3.Dot(velocity, side), GearMath.Grip, window);
        return new Contact(pivotAsmb, load * upBody + along * ahead + across * side);
    }

    /// <summary>A piece's transform in the gear part at the end of the deploy animation.</summary>
    private static bool End(KeyframeAnimationModule m, Part piece, out double3 position, out doubleQuat rotation)
    {
        position = double3.Zero;
        rotation = doubleQuat.Identity;
        if (!m.Shared.PartLookup.TryGetValue(piece.Id, out KeyframeAnimationData.AnimatedPart? animated)) return false;
        float4x4 matrix = animated.WorldMatrixEnd;
        float4x4.Decompose(matrix, out _, out floatQuat r, out float3 t);
        position = double3.Unpack(in t);
        rotation = doubleQuat.Unpack(in r);
        return true;
    }

    private static Part? Piece(Part gear, string key)
    {
        string id = $"Airships_LandingGear_{key}_1";
        foreach (Part p in gear.SubParts)
            if (p.Id == id) return p;
        return null;
    }

    /// <summary>
    /// Carriage tilt, rad about the gear's +Y, that lays the wheels along the ground: the gear's
    /// pitch against the ground's slope under it, used as the wheels come within reach of the
    /// ground. Positive turns the forward wheel down. KSA's height map steps too coarsely to read
    /// a slope across one 1.2 m carriage (it gave 21 degrees on level ground), so the slope is
    /// taken over SlopeBaseM either side.
    /// </summary>
    private static double GroundTilt(Vehicle vehicle, Part gear, KeyframeAnimationModule m, Unit unit)
    {
        if (vehicle.Orbit.Parent is not Celestial body) return 0.0;
        Part? a = Piece(gear, "WheelR"), b = Piece(gear, "WheelF"), c = Piece(gear, "Carriage");
        if (a is null || b is null || c is null || !End(m, a, out double3 pa, out _) ||
            !End(m, b, out double3 pb, out _) || !End(m, c, out double3 pc, out _)) return 0.0;
        double g = PartSize.Of(gear);
        double3 kneel = new(0.0, 0.0, unit.Kneel / g);
        unit.HeightA = Clearance(vehicle, body, gear, pa + kneel);
        unit.HeightB = Clearance(vehicle, body, gear, pb + kneel);
        double reach = Math.Clamp((ReachM * g - 0.5 * (unit.HeightA + unit.HeightB)) / ((ReachM - FullReachM) * g), 0.0, 1.0);
        if (reach <= 0.0) return 0.0;

        double3 centre = Cci(vehicle, body, gear, pc);
        double3 up = centre.Normalized();
        double3 ahead = double3.UnitX.Transform(gear.Asmb2VehicleAsmb).Transform(Body2Cci(vehicle, body));
        double pitch = Math.Asin(Math.Clamp(double3.Dot(ahead, up), -1.0, 1.0));
        double3 level = (ahead - double3.Dot(ahead, up) * up).NormalizeOrZero();
        double rise = Ground(body, centre + SlopeBaseM * g * level) - Ground(body, centre - SlopeBaseM * g * level);
        double slope = Math.Atan2(rise, 2.0 * SlopeBaseM * g);
        // The deploy animation leaves the carriage hanging tail down, so the wheel line has a pitch
        // of its own in the gear; the line's pitch is the gear's plus that, less the tilt. Lay it
        // on the slope.
        double line = Math.Atan2(pa.Z - pb.Z, pa.X - pb.X);
        return reach * Math.Clamp(pitch + line - slope, -MaxTiltRad, MaxTiltRad);
    }

    /// <summary>Distance either side of a carriage the ground's slope is read over, m.</summary>
    private const double SlopeBaseM = 5.0;

    /// <summary>Terrain radius under a point, m.</summary>
    private static double Ground(Celestial body, double3 cci) =>
        body.MeanRadius + body.GetTerrainHeightFromDirCci(cci.Normalized());

    private static double3 Cci(Vehicle vehicle, Celestial body, Part gear, double3 pointPart)
    {
        double3 asmb = (PartSize.Of(gear) * pointPart).Transform(gear.Asmb2VehicleAsmb) + gear.PositionVehicleAsmb;
        return vehicle.Orbit.StateVectors.PositionCci + (asmb - vehicle.CenterOfMassAsmb).Transform(Body2Cci(vehicle, body));
    }

    private static doubleQuat Body2Cci(Vehicle vehicle, Celestial body) =>
        doubleQuat.Concatenate(vehicle.Body2Cce, body.GetCci2Cce().Inverse());

    /// <summary>Ground speed along the gear's forward axis, m/s.</summary>
    private static double AlongGear(Vehicle vehicle, Part gear)
    {
        if (vehicle.Orbit.Parent is not Celestial body) return 0.0;
        double3 velBody = vehicle.GetSurfaceVelocityCci().Transform(Body2Cci(vehicle, body).Inverse());
        return double3.Dot(velBody, double3.UnitX.Transform(gear.Asmb2VehicleAsmb));
    }

    /// <summary>Height of a wheel's bottom above the terrain, m, from its centre in the gear part.</summary>
    private static double Clearance(Vehicle vehicle, Celestial body, Part gear, double3 centrePart)
    {
        double3 cci = Cci(vehicle, body, gear, centrePart);
        return cci.Length() - Ground(body, cci) - WheelRadiusM * PartSize.Of(gear);
    }

    private static doubleQuat AboutY(double angle) => doubleQuat.CreateFromAxisAngle(double3.UnitY, angle);

    /// <summary>Angle of a vector in the gear's XZ plane, measured the way a turn about +Y moves it.</summary>
    private static double Heading(double3 v) => Math.Atan2(v.X, v.Z);

    private static void Set(Part piece, double3 position, doubleQuat rotation, bool colliders = true)
    {
        piece.PositionParentAsmb = position;
        piece.Asmb2ParentAsmb = rotation;
        if (!colliders) return;
        foreach (ColliderModule c in piece.Modules.Get<ColliderModule>()) c.NeedsColliderUpdate = true;
    }

    /// <summary>
    /// Poses the carriage, wheels and suspension at a tilt, from the animation's end state, with
    /// the wheels turned on their axles (part Y; they are origined on them), and everything below
    /// the main sleeve raised up the leg by lift. Only a tilt or a rise moves a collider: a
    /// turning wheel's cylinder is the same shape.
    /// </summary>
    private static void Pose(Part gear, KeyframeAnimationModule m, double tilt, double spin, bool tilted, double lift)
    {
        Part? carriage = Piece(gear, "Carriage");
        if (carriage is null || !End(m, carriage, out double3 pivot, out doubleQuat cq)) return;
        double3 up = new(0.0, 0.0, lift);
        if (tilted && Piece(gear, "Rod") is { } leg && End(m, leg, out double3 lp, out doubleQuat lq))
            Set(leg, lp + up, lq);
        pivot += up;
        doubleQuat turn = AboutY(tilt);
        Set(carriage, pivot, doubleQuat.Concatenate(cq, turn), tilted);
        foreach (string key in new[] { "WheelF", "WheelR" })
        {
            if (Piece(gear, key) is not { } wheel || !End(m, wheel, out double3 p, out doubleQuat q)) continue;
            Set(wheel, pivot + (p + up - pivot).Transform(turn),
                doubleQuat.Concatenate(AboutY(spin), doubleQuat.Concatenate(q, turn)), tilted);
        }
        if (!tilted) return;
        foreach (string side in new[] { "A", "B" })
        {
            Part? sleeve = Piece(gear, "SuspSleeve" + side), rod = Piece(gear, "SuspRod" + side);
            if (sleeve is null || rod is null || !End(m, sleeve, out double3 top, out doubleQuat sq) ||
                !End(m, rod, out double3 bottom, out doubleQuat rq)) continue;
            top += up;
            bottom += up;
            double3 moved = pivot + (bottom - pivot).Transform(turn);
            // The sleeve stays put and swings to the rod's new end; the rod rides the carriage and
            // swings back to the sleeve.
            Set(sleeve, top, doubleQuat.Concatenate(sq, AboutY(Heading(moved - top) - Heading(bottom - top))));
            Set(rod, moved, doubleQuat.Concatenate(rq, AboutY(Heading(top - moved) - Heading(top - bottom))));
        }
        gear.UpdateBounds();
    }
}
