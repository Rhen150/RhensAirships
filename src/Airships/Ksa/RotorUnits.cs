using System.Runtime.CompilerServices;
using Airships.Sim;
using Brutal.Numerics;
using HarmonyLib;
using KSA;

namespace Airships;

/// <summary>
/// Power plumbing shared by the separate rotor units: KSA's electrical system answers a step
/// late, so each unit asks for what it wants now and pushes with what was delivered last step.
/// </summary>
internal static class RotorPower
{
    private static PowerConsumer? Consumer(Part part)
    {
        Span<PowerConsumer> consumers = part.Modules.Get<PowerConsumer>();
        return consumers.Length > 0 ? consumers[0] : null;
    }

    public static void Command(Part part, double watts)
    {
        if (Consumer(part) is not { } c) return;
        c.Consumed = new Watts((float)watts);
        c.LightIsActive = watts > 0.0;
    }

    /// <summary>
    /// Whether the motor had power last step, for the blades' spin: unpowered, a rotor coasts down
    /// instead of following its throttle (the owner's report, 2026-10-06: generators off, no lift,
    /// yet the blades still turned). Learned from what the power system delivered against what was
    /// asked; while it is off and the throttle is up, Command asks a small probe so the motor finds
    /// out when power comes back (a generator started, a battery charged).
    /// </summary>
    public static bool Learn(ref bool unpowered, Part part, double commandedW)
    {
        if (commandedW > 1.0) unpowered = Delivered(part) < 0.05 * commandedW;
        return !unpowered;
    }

    /// <summary>The probe an unpowered motor asks while its throttle is up: 1% of its rating.</summary>
    public static double Probe(double ratedW) => 0.01 * ratedW;

    public static double Delivered(Part part)
    {
        if (Consumer(part) is not { } c) return 0.0;
        ReadOnlySpan<PowerConsumerState> states = part.Tree.PowerConsumers.States;
        return (uint)c.StatesIdx < (uint)states.Length && states[c.StatesIdx].Active
            ? states[c.StatesIdx].Consumed.Value()
            : 0.0;
    }

    /// <summary>
    /// Places a sub-part. Written only when it moved: each setter makes KSA refill the whole
    /// craft's part matrices for the next draw (Part.ResetCachedPosMatrixValues marks the tree's
    /// PartTreeRenderData), which a stopped rotor need not cost every frame.
    /// </summary>
    public static void Set(Part piece, double3 position, doubleQuat rotation)
    {
        if (!piece.PositionParentAsmb.Equals(position)) piece.PositionParentAsmb = position;
        if (!piece.Asmb2ParentAsmb.Equals(rotation)) piece.Asmb2ParentAsmb = rotation;
    }

    /// <summary>Real seconds since the last drawn frame, as simulated time, capped at 0.1 s real.</summary>
    public static double FrameDt(ref long ticks)
    {
        long now = System.Diagnostics.Stopwatch.GetTimestamp();
        double real = ticks == 0 ? 0.0 : (now - ticks) / (double)System.Diagnostics.Stopwatch.Frequency;
        ticks = now;
        return Math.Min(real, 0.1) * Universe.SimulationSpeed;
    }
}

/// <summary>
/// The owner's separate lift rotor (<see cref="LiftRotorSpec"/>): thrusts along its own +Z, runs in
/// vertical lift mode and folds otherwise, like the lift pod's rotor but fixed. How it folds is
/// the craft's <see cref="AirshipControl.Settings.FoldOsprey"/>: streamline turns each blade about
/// the tangent at its hinge until it lies along the shaft, tip toward the motor; Osprey swings each
/// in the rotor plane about its hinge until all three lie aft (part -X), stepped slightly in height
/// so they stack rather than clip. A craft's lift rotors turn opposite ways, front against rear.
/// </summary>
internal static class LiftRotorPart
{
    private static readonly double3 Hinge0 = new(
        LiftRotorSpec.HingeRadiusM * Math.Cos(LiftRotorSpec.HingeAngleDeg * Math.PI / 180.0),
        LiftRotorSpec.HingeRadiusM * Math.Sin(LiftRotorSpec.HingeAngleDeg * Math.PI / 180.0), 0.0);

    /// <summary>Blade 1's span and the tangent at its hinge, part axes (the blade mesh sits in part axes).</summary>
    private static readonly double3 Span0 = new(Math.Cos(LiftRotorSpec.HingeAngleDeg * Math.PI / 180.0), Math.Sin(LiftRotorSpec.HingeAngleDeg * Math.PI / 180.0), 0.0);
    private static readonly double3 Tangent0 = double3.Cross(double3.UnitZ, Span0);

    /// <summary>Height step between Osprey-folded blades, m.</summary>
    private const double StackM = 0.14;

    private sealed class Unit
    {
        public LiftPodState State;
        public bool Started;
        public double CommandedW, Spin = 1.0, Angle;
        public bool Unpowered;
        public bool Osprey = true;
        /// <summary>Where each blade swings to in Osprey, radians, fixed when it starts to fold.</summary>
        public readonly double[] Lag = new double[3];
        public bool LagSet;
        public long Ticks;
        public int Frame = int.MinValue;
    }

    private static readonly ConditionalWeakTable<Part, Unit> Units = new();

    public static bool Is(Part? part) => part is { IsSubPart: false } && part.Id == LiftRotorSpec.PartId;

    private static Unit For(Part part) => Units.GetValue(part, _ => new Unit());

    public static LiftPodState State(Part part) => For(part).State;

    /// <summary>This rotor's rated power, W, disk, m^2, and top speed, rpm, at its part's size (PartSize).</summary>
    public static double PowerW(Part part) => LiftRotorSpec.PowerW * PartSize.Volume(part);

    public static double DiskM2(Part part) => LiftRotorSpec.DiskM2 * PartSize.Area(part);

    public static double MaxRpm(Part part) => LiftRotorSpec.MaxRpm / PartSize.Of(part);

    /// <summary>Runs one lift rotor for a step and returns its thrust for the forces hook.</summary>
    /// <param name="forward">The craft's nose direction, vehicle axes: front and rear rotors turn opposite ways.</param>
    public static AirshipForcesHook.LiftPod Step(Part part, AirshipControl.Settings owner, double3 forward,
        bool deployed, double liftThrottle, double dt, bool reverse)
    {
        Unit u = For(part);
        if (!u.Started)
        {
            u.Started = true;
            u.State = new LiftPodState { Fold = deployed ? 0.0 : 1.0 };
        }
        u.Osprey = owner.FoldOsprey;
        u.Spin = double3.Dot(part.PositionVehicleAsmb, forward) >= 0.0 ? 1.0 : -1.0;
        bool powered = RotorPower.Learn(ref u.Unpowered, part, u.CommandedW);
        u.State.Step(deployed, 0.0, powered ? liftThrottle : 0.0, dt, 0.0);
        if (u.State.Fold <= 0.0) u.LagSet = false;
        (double liftW, _) = u.State.Demand(PowerW(part), 0.0);

        double share = u.CommandedW > 0.0 ? Math.Clamp(RotorPower.Delivered(part) / u.CommandedW, 0.0, 1.0) : 0.0;
        double ask = !powered && liftThrottle > 0.0 ? Math.Max(liftW, RotorPower.Probe(PowerW(part))) : liftW;
        u.CommandedW = ask;
        RotorPower.Command(part, ask);

        double3 axis = double3.UnitZ.Transform(part.Asmb2VehicleAsmb);
        double torque = -u.Spin * LiftPodSpec.TorqueNm(liftW * share, MaxRpm(part), u.State.LiftSpin);
        double cda = (LiftRotorSpec.StowedCdA + LiftRotorSpec.DeployedExtraCdA * (1.0 - u.State.Fold)) * PartSize.Area(part);
        return new AirshipForcesHook.LiftPod(part.PositionVehicleAsmb, axis, liftW * share, 0.0, torque * axis, cda,
            reverse ? -1.0 : 1.0, DiskM2(part), LiftRotorSpec.Efficiency, Steers: false);
    }

    private static void Place(Part piece, int blade, Unit u)
    {
        doubleQuat at = doubleQuat.CreateFromAxisAngle(double3.UnitZ, u.Spin * u.Angle + blade * 2.0 * Math.PI / 3.0);
        if (blade < 0)
        {
            RotorPower.Set(piece, double3.Zero, at);
            return;
        }
        double f = u.State.Fold;
        doubleQuat fold;
        double3 lift = double3.Zero;
        if (u.Osprey)
        {
            if (!u.LagSet && f > 0.0)
            {
                // Each blade's present direction, to part -X (pi), the shorter way round.
                for (int i = 0; i < 3; i++)
                {
                    double dir = LiftRotorSpec.HingeAngleDeg * Math.PI / 180.0 + u.Spin * u.Angle + i * 2.0 * Math.PI / 3.0;
                    double d = Math.IEEERemainder(Math.PI - dir, 2.0 * Math.PI);
                    u.Lag[i] = d;
                }
                u.LagSet = true;
            }
            fold = doubleQuat.CreateFromAxisAngle(double3.UnitZ, f * u.Lag[blade]);
            lift = new double3(0.0, 0.0, f * StackM * (blade - 1));
        }
        else
        {
            // Tip toward +Z (the motor): about the tangent by minus a quarter turn.
            fold = doubleQuat.CreateFromAxisAngle(Tangent0, -f * Math.PI / 2.0);
        }
        // Blade mesh in part axes on its hinge: fold about the hinge, then round the shaft.
        RotorPower.Set(piece, Hinge0.Transform(at) + lift, doubleQuat.Concatenate(fold, at));
    }

    /// <summary>Which piece a sub-part is: -2 static, -1 the spinner, 0..2 a blade.</summary>
    private static readonly ConditionalWeakTable<Part, StrongBox<int>> Kinds = new();

    private static int Classify(Part piece, Part unit)
    {
        if (Kinds.TryGetValue(piece, out StrongBox<int>? k)) return k.Value;
        int blade = 0;
        foreach (Part p in unit.SubParts)
        {
            int kind = p.Id.Contains("Blade") ? blade++ : p.Id.Contains("Spinner") ? -1 : -2;
            Kinds.AddOrUpdate(p, new StrongBox<int>(kind));
        }
        return Kinds.TryGetValue(piece, out k) ? k.Value : -2;
    }

    private static bool _complained;

    /// <summary>
    /// Called by <see cref="PartDrawHook"/> for every part model of a part tree, before KSA brings
    /// the tree's draw batches up to date: places the model's sub-part if it is a lift rotor's moving piece.
    /// </summary>
    internal static void BeforeDraw(PartModelModule module, int frameIndex)
    {
        try
        {
            Part piece = module.Parent;
            if (piece.PartParent is not { } part || !Is(part)) return;
            if (!Units.TryGetValue(part, out Unit? u) || !u.Started) return;
            int kind = Classify(piece, part);
            if (kind == -2) return;
            if (u.Frame != frameIndex)
            {
                u.Frame = frameIndex;
                double dt = RotorPower.FrameDt(ref u.Ticks);
                u.Angle = (u.Angle + u.State.LiftSpin * MaxRpm(part) * 2.0 * Math.PI / 60.0 * dt) % (2.0 * Math.PI);
            }
            Place(piece, kind, u);
        }
        catch (Exception e)
        {
            if (_complained) return;
            _complained = true;
            Log.Error($"lift rotor draw hook failed, further errors suppressed: {e}");
        }
    }
}

/// <summary>
/// The owner's pusher propeller (<see cref="PusherSpec"/>): thrusts along its +X, swung about its
/// +Z through the origin (the end of its strut) to steer. The swing that turns the craft the way
/// the rudder asks is worked out from where the unit sits, so a pusher on either side, canted
/// any way, steers the right way round. Feathers with no throttle, like the lift pod's propeller.
/// </summary>
internal static class PusherPropPart
{
    private static readonly double Angle0 = PusherSpec.HingeAngleDeg * Math.PI / 180.0;
    private static readonly double3 Hinge0 = new(PusherSpec.HingeX, PusherSpec.HingeRadiusM * Math.Cos(Angle0), PusherSpec.HingeRadiusM * Math.Sin(Angle0));

    /// <summary>Blade 1's span, part axes: its pitch axis.</summary>
    private static readonly double3 Span0 = new(0.0, Math.Cos(Angle0), Math.Sin(Angle0));

    private sealed class Unit
    {
        public LiftPodState State;
        public bool Started;
        public double CommandedW, Spin = 1.0, Angle, SwingDeg;
        public bool Unpowered;
        /// <summary>Thrust command the blade pitch has reached, -1 (full pull) to 1 (full push).</summary>
        public double Push;
        public long Ticks;
        public int Frame = int.MinValue;
    }

    private static readonly ConditionalWeakTable<Part, Unit> Units = new();

    public static bool Is(Part? part) => part is { IsSubPart: false } && part.Id == PusherSpec.PartId;

    /// <summary>This pusher's rated power, W, disk, m^2, and top speed, rpm, at its part's size (PartSize).</summary>
    public static double PowerW(Part part) => PusherSpec.PowerW * PartSize.Volume(part);

    public static double DiskM2(Part part) => PusherSpec.DiskM2 * PartSize.Area(part);

    public static double MaxRpm(Part part) => PusherSpec.MaxRpm / PartSize.Of(part);

    private static Unit For(Part part) => Units.GetValue(part, _ => new Unit());

    public static LiftPodState State(Part part) => For(part).State;

    public static double SwingDeg(Part part) => For(part).SwingDeg;

    public static double Push(Part part) => For(part).Push;

    /// <summary>The craft's frame and commands for one step, shared by its pushers.</summary>
    /// <param name="Lateral">Any fixed sideways direction: pushers on opposite sides spin opposite ways.</param>
    /// <param name="Up">The hull's up axis. Steering torques follow the forces hook: yaw -yaw*Up,
    /// pitch pitch*(Axis x Up), roll roll*Axis.</param>
    /// <param name="Axis">The hull's nose direction.</param>
    /// <param name="LiftTiltDeg">Cruise: every pusher swung this far up together for lift, on top of its pitch and roll swing.</param>
    /// <param name="ManualSwingDeg">Manual: every pusher's swing from level, positive tipping its thrust up.</param>
    public readonly record struct Frame(double3 Lateral, double3 Up, double3 Axis, double3 Com, PusherMode Mode,
        double Throttle, double LiftThrottle, double Yaw, double Pitch, double Roll, double Airspeed, double LiftTiltDeg = 0.0,
        double ManualSwingDeg = 0.0);

    /// <summary>The thrust direction swung by this angle about the part's +Z, vehicle axes.</summary>
    private static double3 Swung(double3 x, double3 z, double deg) => x.Transform(doubleQuat.CreateFromAxisAngle(z, deg * Math.PI / 180.0));

    /// <summary>The swing, +90 or -90 degrees, that points this pusher's thrust most nearly up.</summary>
    public static double UpSwingDeg(Part part, double3 up)
    {
        doubleQuat q = part.Asmb2VehicleAsmb;
        double3 x = double3.UnitX.Transform(q), z = double3.UnitZ.Transform(q);
        return double3.Dot(Swung(x, z, 90.0), up) >= 0.0 ? 90.0 : -90.0;
    }

    /// <summary>How much of this pusher's thrust points up when swung for lift, 0 to 1.</summary>
    public static double UpShare(Part part, double3 up)
    {
        doubleQuat q = part.Asmb2VehicleAsmb;
        double3 x = double3.UnitX.Transform(q), z = double3.UnitZ.Transform(q);
        return Math.Max(0.0, double3.Dot(Swung(x, z, UpSwingDeg(part, up)), up));
    }

    public static AirshipForcesHook.LiftPod Step(Part part, Frame f, double dt)
    {
        Unit u = For(part);
        if (!u.Started)
        {
            u.Started = true;
            u.State = new LiftPodState { Fold = 1.0, PropPitchDeg = LiftPodSpec.PropFeatherDeg };
        }
        doubleQuat q = part.Asmb2VehicleAsmb;
        double3 x = double3.UnitX.Transform(q), z = double3.UnitZ.Transform(q), pos = part.PositionVehicleAsmb;
        double3 lever = pos - f.Com;
        u.Spin = double3.Dot(pos, f.Lateral) >= 0.0 ? 1.0 : -1.0;
        bool front = double3.Dot(lever, f.Axis) >= 0.0;
        double3 pitchAxis = double3.Cross(f.Axis, f.Up).NormalizeOrZero();
        double up = UpSwingDeg(part, f.Up);

        // Which way more thrust (or a swing) turns the craft, as a sign per control.
        double Sign(double v) => Math.Abs(v) < 1e-9 ? 0.0 : Math.Sign(v);
        double3 level = Swung(x, z, 0.0), vertical = Swung(x, z, up);
        double yawSign = Sign(double3.Dot(double3.Cross(lever, level), -f.Up));
        double pitchSignVertical = Sign(double3.Dot(double3.Cross(lever, vertical), pitchAxis));

        double swingTarget, push;
        switch (f.Mode)
        {
            case PusherMode.Ground:
                // Rear pair vertical for pitch, front pair level for yaw: push or pull, no forward drive.
                if (front) { swingTarget = 0.0; push = PusherSpec.GroundShare * Math.Clamp(f.Yaw, -1.0, 1.0) * yawSign; }
                else { swingTarget = up; push = PusherSpec.GroundShare * Math.Clamp(f.Pitch, -1.0, 1.0) * pitchSignVertical; }
                break;
            case PusherMode.Manual:
                // The pilot's angle for every pusher, toward each one's up (the left and right
                // pairs are mounted turned, so the same swing goes opposite ways in part axes);
                // the throttle drives them; nothing else moves them.
                swingTarget = Math.Sign(up) * f.ManualSwingDeg;
                push = Math.Clamp(f.Throttle, 0.0, 1.0);
                break;
            case PusherMode.MaxLift:
            {
                // Vertical, on the lift throttle; pitch and roll by more thrust on one end or side,
                // yaw by a small swing off vertical whichever way turns it.
                double rollSign = Sign(double3.Dot(double3.Cross(lever, vertical), f.Axis));
                push = Math.Clamp(f.LiftThrottle + PusherSpec.LiftAttitudeShare *
                    (Math.Clamp(f.Pitch, -1.0, 1.0) * pitchSignVertical + Math.Clamp(f.Roll, -1.0, 1.0) * rollSign), 0.0, 1.0);
                double3 dYaw = double3.Cross(lever, double3.Cross(z, vertical));
                double yawFit = Sign(double3.Dot(dYaw, -f.Up));
                swingTarget = up + PusherSpec.LiftYawSwingDeg * Math.Clamp(f.Yaw, -1.0, 1.0) * yawFit;
                break;
            }
            default:
            {
                // Cruise: a swing tips the thrust; the torque it adds per degree decides which way
                // helps the pitch and roll asked for.
                double3 dTorque = double3.Cross(lever, double3.Cross(z, level));
                double3 wanted = f.Pitch * pitchAxis + f.Roll * f.Axis;
                double fit = dTorque.LengthSquared() > 1e-12 ? double3.Dot(dTorque.Normalized(), wanted) : 0.0;
                // Plus the collective lift tilt, toward this pusher's up whichever side it is on.
                swingTarget = PusherSpec.CruiseSwingDeg * Math.Clamp(fit, -1.0, 1.0) +
                              Math.Sign(up) * Math.Clamp(f.LiftTiltDeg, 0.0, PusherSpec.LiftTiltMaxDeg);
                push = Math.Clamp(f.Throttle * (1.0 + PusherSpec.YawShare * Math.Clamp(f.Yaw, -1.0, 1.0) * yawSign), 0.0, 1.0);
                break;
            }
        }
        double step = PusherSpec.SwingRateDegPerS * dt;
        u.SwingDeg += Math.Clamp(Math.Clamp(swingTarget, -PusherSpec.MaxSwingDeg, PusherSpec.MaxSwingDeg) - u.SwingDeg, -step, step);
        double rev = PusherSpec.ReverseRatePerS * dt;
        u.Push += Math.Clamp(push - u.Push, -rev, rev);

        double3 axis = Swung(x, z, u.SwingDeg);
        double sign = u.Push >= 0.0 ? 1.0 : -1.0;
        bool powered = RotorPower.Learn(ref u.Unpowered, part, u.CommandedW);
        u.State.Step(false, powered ? Math.Abs(u.Push) : 0.0, 0.0, dt, f.Airspeed * Math.Max(0.0, sign * double3.Dot(axis, f.Axis)));
        // Reversed, the blades sit at negative pitch, as far as the push asks.
        if (u.Push < 0.0) u.State.PropPitchDeg = -LiftPodSpec.PropCoarseDeg * Math.Abs(u.Push);
        (_, double propW) = u.State.Demand(0.0, PowerW(part));

        double share = u.CommandedW > 0.0 ? Math.Clamp(RotorPower.Delivered(part) / u.CommandedW, 0.0, 1.0) : 0.0;
        double ask = !powered && Math.Abs(u.Push) > 0.0 ? Math.Max(propW, RotorPower.Probe(PowerW(part))) : propW;
        u.CommandedW = ask;
        RotorPower.Command(part, ask);

        double vertical0 = Math.Abs(double3.Dot(axis, f.Up));
        double eff = PusherSpec.Efficiency + (PusherSpec.HoverEfficiency - PusherSpec.Efficiency) * Math.Clamp(1.0 - f.Airspeed / 20.0, 0.0, 1.0) * vertical0;
        double torque = u.Spin * LiftPodSpec.TorqueNm(propW * share, MaxRpm(part), u.State.PropSpin);
        return new AirshipForcesHook.LiftPod(pos, axis, 0.0, propW * share, torque * axis, PusherSpec.CdA * PartSize.Area(part),
            PropDiskM2: DiskM2(part), PropEff: eff, Steers: false, PropSign: sign);
    }

    private static void Place(Part piece, int blade, Unit u)
    {
        doubleQuat swing = doubleQuat.CreateFromAxisAngle(double3.UnitZ, u.SwingDeg * Math.PI / 180.0);
        if (blade == -3)
        {
            RotorPower.Set(piece, double3.Zero, swing);
            return;
        }
        doubleQuat at = doubleQuat.Concatenate(doubleQuat.CreateFromAxisAngle(double3.UnitX, -u.Spin * u.Angle + Math.Max(0, blade) * Math.PI / 3.0), swing);
        if (blade < 0)
        {
            RotorPower.Set(piece, double3.Zero, at);
            return;
        }
        doubleQuat pitch = doubleQuat.CreateFromAxisAngle(Span0, u.State.PropPitchDeg * Math.PI / 180.0);
        RotorPower.Set(piece, Hinge0.Transform(at), doubleQuat.Concatenate(pitch, at));
    }

    /// <summary>-3 the nacelle (swings), -2 static, -1 the spinner, 0..5 a blade.</summary>
    private static readonly ConditionalWeakTable<Part, StrongBox<int>> Kinds = new();

    private static int Classify(Part piece, Part unit)
    {
        if (Kinds.TryGetValue(piece, out StrongBox<int>? k)) return k.Value;
        int blade = 0;
        foreach (Part p in unit.SubParts)
        {
            int kind = p.Id.Contains("Blade") ? blade++ : p.Id.Contains("Spinner") ? -1 : p.Id.Contains("Nacelle") ? -3 : -2;
            Kinds.AddOrUpdate(p, new StrongBox<int>(kind));
        }
        return Kinds.TryGetValue(piece, out k) ? k.Value : -2;
    }

    private static bool _complained;

    /// <summary>
    /// Called by <see cref="PartDrawHook"/> for every part model of a part tree, before KSA brings
    /// the tree's draw batches up to date: places the model's sub-part if it is a pusher's moving piece.
    /// </summary>
    internal static void BeforeDraw(PartModelModule module, int frameIndex)
    {
        try
        {
            Part piece = module.Parent;
            if (piece.PartParent is not { } part || !Is(part)) return;
            if (!Units.TryGetValue(part, out Unit? u) || !u.Started) return;
            int kind = Classify(piece, part);
            if (kind == -2) return;
            if (u.Frame != frameIndex)
            {
                u.Frame = frameIndex;
                double dt = RotorPower.FrameDt(ref u.Ticks);
                u.Angle = (u.Angle + u.State.PropSpin * MaxRpm(part) * 2.0 * Math.PI / 60.0 * dt) % (2.0 * Math.PI);
            }
            Place(piece, kind, u);
        }
        catch (Exception e)
        {
            if (_complained) return;
            _complained = true;
            Log.Error($"pusher draw hook failed, further errors suppressed: {e}");
        }
    }
}
