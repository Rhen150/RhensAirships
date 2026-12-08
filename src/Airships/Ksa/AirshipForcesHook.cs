using System.Collections.Concurrent;
using Airships.Sim;
using Brutal.Numerics;
using HarmonyLib;
using KSA;

namespace Airships;

/// <summary>
/// Adds what KSA's physics leaves out of an airship, inside the one function every physics path
/// computes its forces in:
///
/// - Righting: KSA applies rho*g*V at the centre of mass, so it never rights a craft. The lift of
///   a real airship acts at its centre of buoyancy, above a hanging gondola.
/// - Hull damping: a long hull swinging broadside meets air along its whole length. KSA's
///   rotational drag is a token term, so without this the craft rocks for minutes.
/// - Tail fins: weathervane stability, and rudder and elevator power that grows with airspeed.
/// - Hull and wing lift, which a hybrid airship flies on at speed.
/// - Fans: thrust at each fan, from the power KSA's electrical system delivered.
/// - Stability assist: with KSA's own stability assist on (T), the rudders hold the heading the
///   craft had, the elevators hold it level (plus the panel's trim) and all four surfaces together
///   hold the wings level and damp the roll. Yaw, pitch or roll keys override; letting go of yaw
///   holds the new heading.
/// - Roll: Q/E deflect all four tail surfaces the same way round the hull, like ailerons; with
///   lift pods the rotors add differential thrust, so it rolls in a hover too. Full roll is capped
///   at what holds the craft at RollMaxBankRad against its own righting: a light gondola hung
///   close under the gas rights weakly, and the tail at speed would otherwise spin it over.
/// - Landing gear: each leg's spring, damper and tyre forces, worked out by LandingGear.
/// - Lift pods: thrust from both rotors along the pod's tilted axis, the motors' reaction
///   torque, and the drag of the strut, nacelle and any unfolded lift blades.
///
/// PhysicsStates.ComputeDerivatives is static, runs on worker threads, and is not told which
/// vehicle it is for. AirshipPrepareHook writes each airship's TotalVolume itself, so that exact
/// float identifies the craft here: its shape is registered under the bit pattern. A vehicle whose
/// bounding-box volume equalled an airship's to the last bit would pick these up; not a real risk.
/// </summary>
[HarmonyPatch(typeof(PhysicsStates), nameof(PhysicsStates.ComputeDerivatives),
    new[] { typeof(BubbleOrigin), typeof(KinematicStates), typeof(VehicleProperties), typeof(PhysicsEnvironment),
            typeof(double), typeof(double), typeof(double3), typeof(double3),
            typeof(ReadOnlySpan<ActiveNozzle>), typeof(ReadOnlySpan<ActiveChute>), typeof(PartTree) },   // PartTree added in KSA 2026.11
    new[] { ArgumentType.Ref, ArgumentType.Ref, ArgumentType.Ref, ArgumentType.Ref,
            ArgumentType.Normal, ArgumentType.Normal, ArgumentType.Normal, ArgumentType.Normal,
            ArgumentType.Normal, ArgumentType.Normal, ArgumentType.Normal })]
internal static class AirshipForcesHook
{
    /// <summary>One envelope, in vehicle assembly axes. Coefficients exclude air density.</summary>
    public readonly record struct Hull(
        double3 PositionAsmb, double3 AxisAsmb, double3 UpAsmb, double AxialCdA, double CrossCdA,
        double Damping, double FinPairArea, double FinArm, double LiftArea, double FinRollArm);

    /// <summary>One wing: centre of lift, chord, span and normal axes, area and aspect ratio.</summary>
    /// <param name="TwistRad">Washout, root to tip, radians (positive: tip nose-down).</param>
    /// <param name="Taper">Tip chord over root chord, for how the area spreads along the twist.</param>
    public readonly record struct Wing(
        double3 CentreAsmb, double3 ChordAsmb, double3 SpanAsmb, double3 NormalAsmb, double Area,
        double AspectRatio, double LiftSlope, double TwistRad = 0.0, double Taper = 1.0);

    /// <summary>One fan: where it is, which way it pushes, its disk, and the power it was given.</summary>
    public readonly record struct Fan(double3 PositionAsmb, double3 DirectionAsmb, double DiskArea, double PowerW);

    /// <summary>
    /// One lift pod: its pivot, thrust axis, the power each rotor was given, the motors' reaction
    /// torque (vehicle axes, N m) and its drag area.
    /// </summary>
    /// <param name="LiftSign">1, or -1 with the lift rotor's blades at reverse pitch (the venting guard).</param>
    /// <summary>
    /// A rotor unit's thrust for this step: the old lift pod (both rotors on one axis) or one of the
    /// separate lift rotors and pushers. Disk areas and efficiencies of zero mean the lift pod's.
    /// <paramref name="Steers"/>: whether its thrust counts toward the abstract steering torque the
    /// old tilting pods gave; a pusher steers by really swinging, a fixed lift rotor not at all.
    /// </summary>
    public readonly record struct LiftPod(double3 PositionAsmb, double3 AxisAsmb, double LiftW, double PropW,
        double3 TorqueAsmb, double CdA, double LiftSign = 1.0,
        double LiftDiskM2 = 0.0, double LiftEff = 0.0, double PropDiskM2 = 0.0, double PropEff = 0.0, bool Steers = true,
        double PropSign = 1.0);

    public sealed record Shape(float3 CentreOfBuoyancyAsmb, Hull[] Hulls, Fan[] Fans, Wing[] Wings,
        double Yaw, double Pitch, double Roll, bool HoldLevel, double PitchTrimRad, GeneratorPart.Order[] Generators,
        LiftPod[] Pods, AirshipControl.Settings Controls, bool StabilityAssist, LandingGear.Contact[] Gear,
        double3 DragPosAsmb, double3 DragNegAsmb);

    /// <summary>The shape registered for a craft, by the volume its prepare hook wrote.</summary>
    public static Shape? ShapeFor(float totalVolume) =>
        Shapes.TryGetValue(BitConverter.SingleToInt32Bits(totalVolume), out Shape? s) ? s : null;

    /// <summary>Hold-level gains: full elevator at this nose angle, rad, and per rad/s of pitch rate.</summary>
    private const double HoldFullAngleRad = 6.0 * Math.PI / 180.0;
    private const double HoldRateGain = 3.0;

    /// <summary>Heading-hold gains: full rudder at this heading error, rad, and per rad/s of yaw rate.</summary>
    private const double HeadingFullAngleRad = 10.0 * Math.PI / 180.0;
    private const double HeadingRateGain = 3.0;

    /// <summary>Wings-level gains: full roll at this bank, rad, and per rad/s of roll rate.</summary>
    private const double BankFullAngleRad = 8.0 * Math.PI / 180.0;
    private const double BankRateGain = 2.0;

    /// <summary>The steepest bank full Q or E holds against the craft's righting.</summary>
    private const double RollMaxBankRad = 15.0 * Math.PI / 180.0;

    /// <summary>
    /// The share of the angular momentum one step of damping may remove. An explicit quadratic
    /// drag over a long step (physics warp takes up to 2 s) would otherwise reverse the swing.
    /// </summary>
    private const double MaxDampingShare = 0.5;

    /// <summary>How far a fan can swing its thrust to steer at a standstill, radians.</summary>
    private const double FanVectorRad = 20.0 * Math.PI / 180.0;

    /// <summary>Below this airspeed the fins neither stabilise nor steer, m/s.</summary>
    private const double FinMinSpeed = 0.5;

    private static readonly ConcurrentDictionary<int, Shape> Shapes = new();

    private static bool _complained;

    public static void Register(float totalVolume, Shape shape) =>
        Shapes[BitConverter.SingleToInt32Bits(totalVolume)] = shape;

    public static void Forget(float totalVolume) =>
        Shapes.TryRemove(BitConverter.SingleToInt32Bits(totalVolume), out _);

    [HarmonyPostfix]
    private static void Postfix(
        ref Disturbances __result,
        in BubbleOrigin origin,
        in KinematicStates kinematic,
        in VehicleProperties props,
        in PhysicsEnvironment environment,
        double dt,
        double3 positionOriginBub,
        double3 velocityOriginBub)
    {
        try
        {
            if (!environment.InPhysicsRadius || environment.AtmosphericDensity <= 0f) return;
            if (!Shapes.TryGetValue(BitConverter.SingleToInt32Bits(props.TotalVolume), out Shape? shape)) return;
            long perf = Perf.Start();
            try
            {

            doubleQuat phys2Body = kinematic.Body2Phys.Inverse();
            double rho = environment.AtmosphericDensity;
            double3 com = double3.Unpack(props.CenterOfMassAsmb);

            double volume = Math.Max(0.0, props.TotalVolume - environment.OceanVolume);
            if (volume > 0.0)
            {
                // The same force KSA's ComputeBuoyancy applied at the CoM, now given its lever arm.
                double3 forceBody = (-environment.GravitationBub * rho * volume).Transform(phys2Body);
                __result.AddPureTorqueBody(double3.Cross(double3.Unpack(shape.CentreOfBuoyancyAsmb) - com, forceBody));
            }

            // Velocity through the air, in body axes, the way ComputeDerivatives derives it.
            double3 posBub = positionOriginBub + kinematic.PositionPhys;
            double3 velBub = velocityOriginBub + kinematic.VelocityPhys;
            if (origin.BubFrame.IsCci()) velBub -= double3.Cross(origin.Parent.GetAngularVelocityCci(), posBub);
            double3 airBody = velBub.Transform(phys2Body);

            double3 omegaBody = kinematic.AngularVelocityPhys.Transform(phys2Body);
            double3 torque = double3.Zero;
            double fanSteer = 0.0;

            foreach (Fan f in shape.Fans)
            {
                double thrust = FanMath.ThrustN(f.PowerW, rho, f.DiskArea, double3.Dot(airBody, f.DirectionAsmb));
                if (thrust <= 0.0) continue;
                double3 lever = f.PositionAsmb - com;
                __result.AddForceBody(lever, thrust * f.DirectionAsmb);
                fanSteer += thrust * Math.Max(1.0, lever.Length()) * Math.Sin(FanVectorRad);
            }

            foreach (LiftPod p in shape.Pods)
            {
                double axial = double3.Dot(airBody, p.AxisAsmb);
                double edge = (airBody - axial * p.AxisAsmb).Length();
                // Reversed, the lift rotor pushes down; the air it meets is then the other way round.
                double thrust =
                    p.LiftSign * RotorMath.ThrustN(p.LiftW, p.LiftEff > 0.0 ? p.LiftEff : LiftPodSpec.LiftEfficiency, rho,
                        p.LiftDiskM2 > 0.0 ? p.LiftDiskM2 : LiftPodSpec.LiftDiskM2, p.LiftSign * axial, edge) +
                    // Reversed pitch, the propeller pulls; the air it meets is then the other way round.
                    p.PropSign * RotorMath.ThrustN(p.PropW, p.PropEff > 0.0 ? p.PropEff : LiftPodSpec.PropEfficiency, rho,
                        p.PropDiskM2 > 0.0 ? p.PropDiskM2 : LiftPodSpec.PropDiskM2, p.PropSign * axial, edge);
                double3 lever = p.PositionAsmb - com;
                double3 force = thrust * p.AxisAsmb - 0.5 * rho * airBody.Length() * p.CdA * airBody;
                __result.AddForceBody(lever, force);
                __result.AddPureTorqueBody(p.TorqueAsmb);
                if (p.Steers) fanSteer += thrust * Math.Max(1.0, lever.Length()) * Math.Sin(FanVectorRad);
            }

            // Drag of the hulls and everything outside them (AirshipPrepareHook.WriteDrag), each
            // axis's area weighted by the square of the flow's component along it: a body's drag
            // goes as the dynamic pressure on its projected area times the cosine squared.
            double airSpeed = airBody.Length();
            if (airSpeed > 1e-3)
            {
                double3 d = airBody / airSpeed;
                double cda = 0.0;
                for (int k = 0; k < 3; k++)
                {
                    double comp = k == 0 ? d.X : k == 1 ? d.Y : d.Z;
                    double area = comp >= 0.0
                        ? (k == 0 ? shape.DragPosAsmb.X : k == 1 ? shape.DragPosAsmb.Y : shape.DragPosAsmb.Z)
                        : (k == 0 ? shape.DragNegAsmb.X : k == 1 ? shape.DragNegAsmb.Y : shape.DragNegAsmb.Z);
                    cda += comp * comp * area;
                }
                // Explicit, so no more than half the airspeed in one step (KSA's own term is implicit).
                double dragN = Math.Min(0.5 * rho * airSpeed * airSpeed * cda,
                    MaxDampingShare * props.TotalMass * airSpeed / Math.Max(dt, 1e-6));
                __result.AddForceBody(double3.Zero, -dragN * d);
            }

            // Landing gear legs on the ground: spring, damper and tyres (LandingGear, GearMath).
            foreach (LandingGear.Contact g in shape.Gear) __result.AddForceBody(g.PositionAsmb - com, g.ForceAsmb);

            foreach (Wing w in shape.Wings)
            {
                if (WingForce(w, airBody, rho) is { } force) __result.AddForceBody(w.CentreAsmb - com, force);
            }

            double3 upBody = (-environment.GravitationBub).Transform(phys2Body).NormalizeOrZero();
            // Righting per radian of bank: the lift times the height of its centre above the CoM.
            double rightingPerRad = rho * volume * environment.GravitationBub.Length() *
                                    Math.Max(0.0, double3.Dot(double3.Unpack(shape.CentreOfBuoyancyAsmb) - com, upBody));
            double rollCap = rightingPerRad * Math.Sin(RollMaxBankRad) / shape.Hulls.Length;
            AirshipControl.Settings c = shape.Controls;
            if (!shape.StabilityAssist || shape.Yaw != 0.0) c.HeadingX = c.HeadingY = c.HeadingZ = 0.0;
            foreach (Hull h in shape.Hulls)
            {
                __result.AddForceBody(h.PositionAsmb - com, HullLift(h, airBody, rho));
                double pitch = shape.Pitch;
                if (pitch == 0.0 && (shape.HoldLevel || shape.StabilityAssist))
                    pitch = LevelingElevator(h, upBody, omegaBody, shape.PitchTrimRad);
                double yaw = shape.Yaw;
                if (yaw == 0.0 && shape.StabilityAssist) yaw = HeadingHold(h, c, upBody, omegaBody, kinematic.Body2Phys);
                yaw = Math.Clamp(yaw + c.TestGust, -1.0, 1.0);
                double roll = shape.Roll;
                if (roll == 0.0 && shape.StabilityAssist) roll = WingsLevel(h, upBody, omegaBody);
                c.ElevatorShown = pitch;
                c.RudderShown = yaw;
                c.RollShown = roll;
                torque += HullDamping(h, omegaBody, rho);
                torque += RollDamping(h, airBody, omegaBody, rho);
                torque += Fins(h, airBody, rho, yaw, pitch);
                torque += Steer(h, yaw, pitch) * (fanSteer / shape.Hulls.Length);
                double rollAvailable = RollPower(h, airBody, rho) + fanSteer / shape.Hulls.Length;
                torque += roll * Math.Min(rollAvailable, rollCap) * h.AxisAsmb;
            }

            __result.AddPureTorqueBody(CapDamping(torque, props, omegaBody, dt));
            }
            finally
            {
                Perf.Stop(Perf.Hook.Forces, perf);
            }
        }
        catch (Exception e)
        {
            if (_complained) return;
            _complained = true;
            Log.Error($"airship forces failed, further errors suppressed: {e}");
        }
    }

    /// <summary>
    /// Unit torque that turns this hull's nose right (yaw &gt; 0) and up (pitch &gt; 0): right turns
    /// rotate about -up, nose-up about axis x up.
    /// </summary>
    private static double3 Steer(Hull h, double yaw, double pitch) =>
        -yaw * h.UpAsmb + pitch * double3.Cross(h.AxisAsmb, h.UpAsmb);

    /// <summary>Elevator, -1..1, that brings the nose to the trim angle without overshooting.</summary>
    /// <summary>
    /// Rudder that holds the stored heading, capturing the present one first: the nose's bearing
    /// from the held one about the local vertical, and the yaw rate, both driven to zero.
    /// </summary>
    private static double HeadingHold(Hull h, AirshipControl.Settings c, double3 upBody, double3 omegaBody,
        doubleQuat body2Phys)
    {
        double3 held = new(c.HeadingX, c.HeadingY, c.HeadingZ);
        if (held.LengthSquared() < 0.5)
        {
            held = h.AxisAsmb.Transform(body2Phys);
            c.HeadingX = held.X;
            c.HeadingY = held.Y;
            c.HeadingZ = held.Z;
        }
        double3 target = held.Transform(body2Phys.Inverse());
        double3 nose = (h.AxisAsmb - double3.Dot(h.AxisAsmb, upBody) * upBody).NormalizeOrZero();
        target = (target - double3.Dot(target, upBody) * upBody).NormalizeOrZero();
        // Positive left of the nose seen from above; positive yaw turns right.
        double left = Math.Atan2(double3.Dot(double3.Cross(nose, target), upBody), double3.Dot(nose, target));
        double turningLeft = double3.Dot(omegaBody, upBody);
        return Math.Clamp(-left / HeadingFullAngleRad + HeadingRateGain * turningLeft, -1.0, 1.0);
    }

    /// <summary>
    /// Roll, -1..1, that brings the hull's up axis back over the vertical and stops the roll rate.
    /// Positive rolls right: about the nose, so the left side (up x nose) goes up.
    /// </summary>
    private static double WingsLevel(Hull h, double3 upBody, double3 omegaBody)
    {
        double3 left = double3.Cross(h.UpAsmb, h.AxisAsmb);
        double bankRight = Math.Asin(Math.Clamp(double3.Dot(upBody, left), -1.0, 1.0));
        double rollingRight = double3.Dot(omegaBody, h.AxisAsmb);
        return Math.Clamp(-bankRight / BankFullAngleRad - BankRateGain * rollingRight, -1.0, 1.0);
    }

    private static double LevelingElevator(Hull h, double3 upBody, double3 omegaBody, double trimRad)
    {
        double noseUp = Math.Asin(Math.Clamp(double3.Dot(h.AxisAsmb, upBody), -1.0, 1.0));
        double rate = double3.Dot(omegaBody, double3.Cross(h.AxisAsmb, h.UpAsmb));
        return Math.Clamp(-(noseUp - trimRad) / HoldFullAngleRad - HoldRateGain * rate, -1.0, 1.0);
    }

    /// <summary>
    /// Lift of the hull as a body of revolution at an angle to the flow: across the flow, away from
    /// the side the air comes from, fading to nothing broadside on (that is crossflow drag, already
    /// in the drag areas).
    /// </summary>
    private static double3 HullLift(Hull h, double3 airBody, double rho)
    {
        double speed = airBody.Length();
        if (speed < FinMinSpeed) return double3.Zero;
        double3 across = airBody - double3.Dot(airBody, h.AxisAsmb) * h.AxisAsmb;
        double a = across.Length();
        if (a < 1e-9) return double3.Zero;
        double angle = Math.Asin(Math.Min(1.0, a / speed));
        double q = 0.5 * rho * speed * speed;
        return -q * h.LiftArea * AirshipAero.HullCl(angle) * Math.Cos(angle) * (across / a);
    }

    /// <summary>
    /// A symmetric wing's lift and drag. Flow along the span is ignored. The wing has no camber or
    /// incidence, so it lifts the same flown either way along its chord, which keeps it right
    /// whichever way the editor's radial symmetry turns a copy.
    /// </summary>
    private static double3? WingForce(Wing w, double3 airBody, double rho)
    {
        double3 inPlane = airBody - double3.Dot(airBody, w.SpanAsmb) * w.SpanAsmb;
        double speed = inPlane.Length();
        if (speed < FinMinSpeed) return null;
        double along = double3.Dot(inPlane, w.ChordAsmb);
        double sign = along >= 0.0 ? 1.0 : -1.0;
        double alpha = Math.Atan2(-double3.Dot(inPlane, w.NormalAsmb), Math.Abs(along));
        double cl = TwistedCl(w, alpha, sign);
        double cd = AirshipAero.WingCd(w.AspectRatio, cl);
        double q = 0.5 * rho * speed * speed;
        double3 liftDir = sign * double3.Cross(inPlane, w.SpanAsmb) / speed;
        return q * w.Area * (cl * liftDir - cd * (inPlane / speed));
    }

    /// <summary>
    /// A twisted wing's lift coefficient: the panel in four spanwise strips, each at the root's
    /// angle less its share of the washout (with the flow the right way along the chord), each
    /// weighted by its area. The tip strips stall last.
    /// </summary>
    public static double TwistedCl(Wing w, double alpha, double flowSign = 1.0)
    {
        if (w.TwistRad == 0.0) return AirshipAero.WingCl(w.LiftSlope, alpha);
        const int strips = 4;
        double sum = 0.0, weight = 0.0;
        for (int k = 0; k < strips; k++)
        {
            double eta = (k + 0.5) / strips;
            double chord = 1.0 + (w.Taper - 1.0) * eta;
            sum += chord * AirshipAero.WingCl(w.LiftSlope, alpha - flowSign * w.TwistRad * eta);
            weight += chord;
        }
        return sum / weight;
    }

    private static double3 HullDamping(Hull h, double3 omegaBody, double rho)
    {
        double3 across = omegaBody - double3.Dot(omegaBody, h.AxisAsmb) * h.AxisAsmb;
        return -rho * h.Damping * across.Length() * across;
    }

    /// <summary>
    /// The tail fins resisting a roll. In forward flight a rolling fin meets the air at an angle
    /// p*r/V and lifts against it: -0.5 rho V * fin area * lift slope * r^2 * p for all four. Still
    /// in the air, the fins swing broadside through it instead: quadratic, Cd 1.2 at the roll arm.
    /// KSA's own rotational drag is a token term, so without this a rolled airship swings for
    /// minutes about the line from its gondola to its gas.
    /// </summary>
    private static double3 RollDamping(Hull h, double3 airBody, double3 omegaBody, double rho)
    {
        double p = double3.Dot(omegaBody, h.AxisAsmb);
        double area = 2.0 * h.FinPairArea;
        double r = h.FinRollArm;
        double flying = 0.5 * rho * airBody.Length() * area * AirshipAero.FinLiftSlope * r * r * p;
        double still = 0.5 * rho * 1.2 * area * r * r * r * Math.Abs(p) * p;
        return -(flying + still) * h.AxisAsmb;
    }

    /// <summary>Roll moment at full Q or E from the tail surfaces, N m.</summary>
    private static double RollPower(Hull h, double3 airBody, double rho)
    {
        double speed = airBody.Length();
        if (speed < FinMinSpeed) return 0.0;
        return 0.5 * rho * speed * speed * AirshipAero.RollMomentPerQ(h.FinPairArea, h.FinRollArm);
    }

    private static double3 Fins(Hull h, double3 airBody, double rho, double yaw, double pitch)
    {
        double speed = airBody.Length();
        if (speed < FinMinSpeed) return double3.Zero;
        double q = 0.5 * rho * speed * speed;
        double3 dir = airBody / speed;

        double3 result = h.FinPairArea > 0.0
            ? q * AirshipAero.ControlMomentPerQ(h.FinPairArea, h.FinArm) * Steer(h, yaw, pitch)
            : double3.Zero;

        // Flying nose first, the tail fins turn the nose into the flow. Tail first they would do
        // the opposite and grip hard; leave that to the hull damping.
        if (double3.Dot(dir, h.AxisAsmb) <= 0.0) return result;
        double3 turn = double3.Cross(h.AxisAsmb, dir);
        double s = turn.Length();
        if (s < 1e-9) return result;
        double moment = q * AirshipAero.StabilityMomentPerQ(h.FinPairArea, h.FinArm, Math.Asin(Math.Min(1.0, s)));
        return result + moment * (turn / s);
    }

    /// <summary>
    /// Caps the moment that opposes the spin at a share of the momentum about the spin axis,
    /// I_eff * |w| / dt, so an explicit step cannot reverse the swing. Moments along the spin are
    /// left alone.
    /// </summary>
    private static double3 CapDamping(double3 torque, in VehicleProperties props, double3 w, double dt)
    {
        double w2 = w.LengthSquared();
        if (w2 < 1e-12 || dt <= 0.0) return torque;
        double3 spin = w / Math.Sqrt(w2);
        double opposing = -double3.Dot(torque, spin);
        if (opposing <= 0.0) return torque;

        var inertia = props.TotalMassPropsAsmb.Props.Inertia;
        double iw = w.X * (inertia.XX * w.X + inertia.YX * w.Y + inertia.ZX * w.Z)
                  + w.Y * (inertia.YX * w.X + inertia.YY * w.Y + inertia.ZY * w.Z)
                  + w.Z * (inertia.ZX * w.X + inertia.ZY * w.Y + inertia.ZZ * w.Z);
        double cap = MaxDampingShare * (iw / w2) * Math.Sqrt(w2) / dt;
        return opposing > cap ? torque + (opposing - cap) * spin : torque;
    }
}
