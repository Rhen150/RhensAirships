namespace Airships.Sim;

/// <summary>
/// A rotor or propeller by momentum theory, with the inflow split into the part along the thrust
/// (climbing into the disk) and the part across it (edgewise, as a hovering rotor sees in forward
/// flight). Glauert's form: T = 2 rho A w sqrt(edge^2 + (axial + w)^2), and the useful power is
/// T (axial + w). Edgewise flow feeds the disk fresh air, so a rotor lifts more per watt once the
/// craft is moving: translational lift, with no extra rule needed.
/// </summary>
public static class RotorMath
{
    public static double DiskAreaM2(double radiusM) => Math.PI * radiusM * radiusM;

    /// <param name="efficiency">
    /// Shaft power to ideal momentum power: the figure of merit for a hovering rotor.
    /// </param>
    /// <param name="axialSpeed">Airspeed along the thrust, m/s; air from behind counts as zero.</param>
    /// <param name="edgewiseSpeed">Airspeed across the disk, m/s.</param>
    public static double ThrustN(double powerW, double efficiency, double airDensity, double diskAreaM2,
        double axialSpeed, double edgewiseSpeed)
    {
        if (powerW <= 0.0 || airDensity <= 0.0 || diskAreaM2 <= 0.0) return 0.0;
        double va = Math.Max(0.0, axialSpeed);
        double ve = Math.Abs(edgewiseSpeed);
        double ideal = efficiency * powerW;
        double k = 2.0 * airDensity * diskAreaM2;

        // Useful power k w sqrt(ve^2 + (va + w)^2) (va + w) rises monotonically in w from zero,
        // and at w = cbrt(ideal / k) + 1 it already exceeds the static answer, so bisect.
        double lo = 0.0, hi = Math.Cbrt(ideal / k) + 1.0;
        for (int i = 0; i < 60; i++)
        {
            double w = 0.5 * (lo + hi);
            double u = va + w;
            if (k * w * Math.Sqrt(ve * ve + u * u) * u > ideal) hi = w;
            else lo = w;
        }
        double wi = 0.5 * (lo + hi);
        double ui = va + wi;
        return k * wi * Math.Sqrt(ve * ve + ui * ui);
    }
}

/// <summary>
/// The LTAK lift pod: a slow three-blade lift rotor and a six-blade variable-pitch propeller on one
/// nacelle, which tilts on its strut from thrust straight up (hover) to straight ahead (cruise).
/// The lift rotor folds its blades along the shaft when stowed, so in cruise they trail behind the
/// propeller. Pods come in mirrored pairs that spin opposite ways, so their torque cancels.
/// Radii are measured from the owner's model; the rest are chosen to be realistic for an
/// electric rotor of this size.
/// </summary>
public static class LiftPodSpec
{
    public const string PartId = "Airships_Prefab_LiftPod";

    /// <summary>
    /// Game size over the owner's model (build_placeholders.py POD_SCALE): the scene is at twice
    /// game size and the owner asked for the pod at 75% of that.
    /// </summary>
    public const double ModelScale = 0.375;

    /// <summary>
    /// Tip radius of the lift rotor, m (the build prints it: 15.09 m in the model). The owner cut
    /// the blades to 60% of their length on 2026-10-05; the full blades gave 9.15 m.
    /// </summary>
    public const double LiftRadiusM = 5.66;

    /// <summary>
    /// 260 rpm keeps the tips at 154 m/s, about Mach 0.45, as the longer blades had at 160 rpm:
    /// quiet, and far from shock losses.
    /// </summary>
    public const double LiftMaxRpm = 260.0;

    /// <summary>
    /// 450 kW gives 3.1 t per pod at sea level, 12.4 t for four. The 60% blades sweep 38% of the
    /// disk the full ones did, which lifted 4.3 t a pod on the same power.
    /// </summary>
    public const double LiftPowerW = 450_000.0;

    /// <summary>Figure of merit of a well-made, lightly loaded rotor.</summary>
    public const double LiftEfficiency = 0.75;

    /// <summary>
    /// The motor leans on its strut by this much, degrees: the top of the shaft toward the strut,
    /// so the lift rotor's disk dips on the inboard side. The tilt hinge leans with it, so swung
    /// to cruise the shaft points straight ahead with no toe-in. With the short strut the two rotors of a
    /// pair overlap; the lean carries each one's blades under the other pod's nacelle, and the
    /// rotors are geared to turn in step, a third of a turn apart (see LiftPodPart), so their
    /// blades never meet. The owner asked for 5 degrees with a longer strut to keep them apart.
    /// The owner's Blender scene was rigged at 12; LiftPod.blend is exported with the lean removed.
    /// </summary>
    public const double CantDeg = 5.0;

    /// <summary>Tip radius of the propeller, m (5.68 m in the model).</summary>
    public const double PropRadiusM = 2.13;

    /// <summary>800 rpm puts the tips at 178 m/s, Mach 0.52 before forward speed.</summary>
    public const double PropMaxRpm = 800.0;

    /// <summary>
    /// 1.5 MW a propeller, 6 MW for four: 120 mph against the hull's drag. 330 kW per m2 of
    /// disk, turboprop loading. Was 170 kW.
    /// </summary>
    public const double PropPowerW = 1_500_000.0;

    /// <summary>A variable-pitch propeller holds near its best efficiency over a wide speed range.</summary>
    public const double PropEfficiency = 0.8;

    /// <summary>
    /// Whole pod, near-future: 1.95 MW of electric motor at 7 kW/kg (280 kg), a gearbox for the
    /// lift rotor's 16.5 kN m (100 kg), 3 x 36 kg lift and 6 x 8 kg propeller blades (155 kg),
    /// the carbon strut, nacelle and tilt drive (170 kg) and inverters (35 kg).
    /// </summary>
    public const double MassKg = 750.0;

    /// <summary>
    /// Vertical lift mode: the lift rotor runs only while the pod is tilted at least this far
    /// toward straight up, degrees. Tilt it further forward and the rotor spins down and folds.
    /// </summary>
    public const double VerticalModeDeg = 85.0;

    public static bool LiftRotorWanted(double tiltDeg) => tiltDeg >= VerticalModeDeg;

    /// <summary>
    /// The lift rotors' throttle with the climb keys held, 0 to 1: climbing takes it half way from
    /// the throttle to full, descending half way to nothing. The propellers keep the plain throttle.
    /// </summary>
    public static double LiftThrottle(double throttle, double climb)
    {
        double t = Math.Clamp(throttle, 0.0, 1.0);
        double c = Math.Clamp(climb, -1.0, 1.0);
        return c >= 0.0 ? t + (1.0 - t) * 0.5 * c : t * (1.0 + 0.5 * c);
    }

    /// <summary>
    /// How fast the tilt drive swings the nacelle, degrees per second: the pod follows the tilt
    /// setting at this rate, so the slider never snaps it round.
    /// </summary>
    public const double TiltRateDegPerS = 15.0;

    /// <summary>Slowest a running lift rotor turns at zero throttle, as a share of full speed.</summary>
    public const double IdleSpin = 0.15;

    /// <summary>Seconds from stopped to full speed (and back); smaller changes take their share.</summary>
    public const double LiftSpinUpS = 8.0;

    public const double PropSpinUpS = 3.0;

    /// <summary>Seconds to fold or unfold the lift blades.</summary>
    public const double FoldS = 6.0;

    /// <summary>The lift blades fold only below this share of full speed.</summary>
    public const double FoldBelowSpin = 0.02;

    /// <summary>Drag area of the strut and nacelle with the lift blades folded, m^2.</summary>
    public const double StowedCdA = 2.25;

    /// <summary>Extra drag area of three unfolded lift blades, m^2 (1.7 for the full-length blades).</summary>
    public const double DeployedExtraCdA = 1.0;

    /// <summary>Propeller blade pitch change from fine (0) to feathered, degrees (from the model).</summary>
    public const double PropFeatherDeg = 66.4;

    /// <summary>Coarse pitch the propeller reaches at <see cref="PropCoarseSpeed"/>, degrees.</summary>
    public const double PropCoarseDeg = 40.0;

    public const double PropCoarseSpeed = 30.0;

    public static double LiftDiskM2 => RotorMath.DiskAreaM2(LiftRadiusM);

    public static double PropDiskM2 => RotorMath.DiskAreaM2(PropRadiusM);

    public static double MaxPowerW => LiftPowerW + PropPowerW;

    /// <summary>
    /// Reaction torque on the pod, N m, from a rotor turning at this share of full speed. The motor
    /// is held to its rated torque, P / Omega at full speed, while it spins up.
    /// </summary>
    public static double TorqueNm(double powerW, double maxRpm, double spin) =>
        powerW / (Math.Max(spin, 0.25) * maxRpm * 2.0 * Math.PI / 60.0);
}

/// <summary>
/// The owner's separate lift rotor (2026-10-05): a fixed, upward-thrusting three-blade rotor that
/// hangs under the gondola and folds its blades away when stowed, either along the shaft
/// (streamline) or sideways in the rotor plane to lie together aft (Osprey). Sized at game scale
/// from blender/source/new_parts.json (the owner's model at half size).
/// </summary>
public static class LiftRotorSpec
{
    public const string PartId = "Airships_Prefab_LiftRotor";

    /// <summary>Tip radius, m: 15.09 m in the owner's model.</summary>
    public const double RadiusM = 7.54;

    /// <summary>
    /// Shaft power, W. Two of these carry what four 450 kW pods did: about 6 t each at sea level
    /// with the 10% hover margin LiftReach keeps.
    /// </summary>
    public const double PowerW = 900_000.0;

    public const double Efficiency = LiftPodSpec.LiftEfficiency;

    /// <summary>About 200 m/s at the tips.</summary>
    public const double MaxRpm = 250.0;

    /// <summary>Blade hinge, part axes, m: radius from the shaft and the angle of blade 1 about +Z.</summary>
    public const double HingeRadiusM = 0.5614, HingeAngleDeg = 179.46;

    /// <summary>Top of the motor, where it mounts, m above the origin.</summary>
    public const double MountZ = 0.872;

    public static double DiskM2 => RotorMath.DiskAreaM2(RadiusM);

    /// <summary>Extra drag area of three unfolded blades, m^2; folded, the motor and spinner only.</summary>
    public const double StowedCdA = 1.2, DeployedExtraCdA = 1.6;
}

/// <summary>
/// The owner's pusher propeller (2026-10-05): a six-blade variable-pitch propeller on a motor that
/// swings side to side about its strut's end, for steering. Mounted on the envelope by
/// <see cref="PropStrutSpec"/>.
/// </summary>
public static class PusherSpec
{
    public const string PartId = "Airships_Prefab_PusherProp";

    /// <summary>Tip radius, m: 5.68 m in the owner's model.</summary>
    public const double RadiusM = 2.84;

    public const double PowerW = LiftPodSpec.PropPowerW;

    public const double Efficiency = LiftPodSpec.PropEfficiency;

    /// <summary>About 180 m/s at the tips before forward speed.</summary>
    public const double MaxRpm = 600.0;

    /// <summary>Blade hinge, part axes, m: along the shaft, radius from it, and blade 1's angle about +X from +Y.</summary>
    public const double HingeX = 1.0578, HingeRadiusM = 0.1831, HingeAngleDeg = 150.0;

    /// <summary>
    /// Swing either way about the strut's end, degrees (the mechanism turns all the way round; the
    /// modes use up to straight up or down), how fast it gets there, and how far the cruise mode
    /// uses it for pitch and roll.
    /// </summary>
    public const double MaxSwingDeg = 90.0, SwingRateDegPerS = 30.0, CruiseSwingDeg = 30.0;

    /// <summary>
    /// Most the pushers swing up together in cruise for lift, degrees: at 30 degrees half the
    /// thrust lifts and 87% still drives forward. The owner's call (2026-10-06): lift from the
    /// propulsion and from speed before the lift rotors, front and rear pushers together so the
    /// craft rises level rather than pitching its nose up.
    /// </summary>
    public const double LiftTiltMaxDeg = 30.0;

    /// <summary>Blade pitch from full push to full pull takes 1 s: the thrust command moves at 2 per second.</summary>
    public const double ReverseRatePerS = 2.0;

    /// <summary>Share of thrust a cruise yaw command moves between the sides, and the propeller's efficiency hovering.</summary>
    public const double YawShare = 0.3, HoverEfficiency = 0.65;

    /// <summary>
    /// Ground handling's most push or pull, as a share of full power: at full power full rudder
    /// spun AirshipTest11 at 40 deg/s. Maximum lift: the share of thrust pitch and roll move
    /// between the pushers, and the swing off vertical a full yaw asks for, degrees.
    /// </summary>
    public const double GroundShare = 0.5, LiftAttitudeShare = 0.25, LiftYawSwingDeg = 10.0;

    public static double DiskM2 => RotorMath.DiskAreaM2(RadiusM);

    /// <summary>Drag area of the nacelle, the feathered or turning blades and its strut, m^2.</summary>
    public const double CdA = 1.0;
}

/// <summary>The pusher's strut: structure only, from the envelope to the pusher's swing pivot.</summary>
public static class PropStrutSpec
{
    public const string PartId = "Airships_Prefab_PropStrut";

    /// <summary>The hull end in the strut's (and its pusher's) axes, m: (-4.658, 0, 8.239) in the owner's model.</summary>
    public const double HullEndX = -2.329, HullEndZ = 4.1195;
}

/// <summary>What one pod is doing: its rotors' speeds and angles, the blade fold and pitch.</summary>
public struct LiftPodState
{
    /// <summary>Lift rotor speed as a share of full speed.</summary>
    public double LiftSpin;

    /// <summary>Propeller speed as a share of full speed.</summary>
    public double PropSpin;

    /// <summary>0 with the lift blades out, 1 folded along the shaft.</summary>
    public double Fold;

    /// <summary>Propeller blade pitch from fine, degrees.</summary>
    public double PropPitchDeg;

    /// <summary>The lift motor is driving: off while the rotor unfolds, spins down or folds.</summary>
    public bool LiftDriven;

    public static LiftPodState Stowed => new() { Fold = 1.0, PropPitchDeg = LiftPodSpec.PropFeatherDeg };

    /// <summary>
    /// At rest in the pose a pod at this tilt holds: blades out in vertical lift mode, folded
    /// otherwise; rotors stopped, propeller feathered. A craft loads in this pose, not mid-animation.
    /// </summary>
    public static LiftPodState AtRest(double tiltDeg) => new()
    {
        Fold = LiftPodSpec.LiftRotorWanted(tiltDeg) ? 0.0 : 1.0,
        PropPitchDeg = LiftPodSpec.PropFeatherDeg,
    };

    /// <summary>
    /// Advances the pod one step. A deployed lift rotor unfolds, then spins up and idles; a stowed
    /// one spins down and only then folds. The propeller runs whenever there is throttle and
    /// feathers when there is none.
    /// </summary>
    /// <param name="throttle">0 to 1.</param>
    /// <param name="axialSpeed">Airspeed along the thrust, m/s, for the propeller pitch.</param>
    /// <param name="throttle">Propeller throttle, 0 to 1.</param>
    /// <param name="liftThrottle">Lift rotor throttle, 0 to 1 (LiftPodSpec.LiftThrottle).</param>
    public void Step(bool liftDeployed, double throttle, double liftThrottle, double dt, double axialSpeed)
    {
        // A fixed-pitch rotor makes thrust ~ rpm^2 for power ~ rpm^3, so the motor turns it at
        // cbrt(throttle) of full speed: faster the more thrust is wanted, slower the less.
        double t = Math.Clamp(throttle, 0.0, 1.0);
        double wanted = Math.Max(LiftPodSpec.IdleSpin, Math.Cbrt(t));
        double liftTarget = 0.0;
        if (liftDeployed)
        {
            Fold = Toward(Fold, 0.0, dt / LiftPodSpec.FoldS);
            if (Fold <= 0.0) liftTarget = Math.Max(LiftPodSpec.IdleSpin, Math.Cbrt(Math.Clamp(liftThrottle, 0.0, 1.0)));
        }
        else if (LiftSpin <= LiftPodSpec.FoldBelowSpin)
        {
            Fold = Toward(Fold, 1.0, dt / LiftPodSpec.FoldS);
        }
        LiftSpin = Toward(LiftSpin, liftTarget, dt / LiftPodSpec.LiftSpinUpS);
        LiftDriven = liftTarget > 0.0;

        PropSpin = Toward(PropSpin, t > 0.0 ? wanted : 0.0, dt / LiftPodSpec.PropSpinUpS);
        double pitchTarget = t > 0.0
            ? LiftPodSpec.PropCoarseDeg * Math.Clamp(axialSpeed / LiftPodSpec.PropCoarseSpeed, 0.0, 1.0)
            : LiftPodSpec.PropFeatherDeg;
        PropPitchDeg = Toward(PropPitchDeg, pitchTarget, 30.0 * dt);

    }

    /// <summary>
    /// Power the rotors absorb at their present speeds, W: rated power times speed cubed. Thrust
    /// therefore lags the throttle while the rotors speed up or slow down.
    /// </summary>
    public readonly (double LiftW, double PropW) Demand() => Demand(LiftPodSpec.LiftPowerW, LiftPodSpec.PropPowerW);

    /// <summary>As <see cref="Demand()"/>, for a unit with its own rated powers.</summary>
    public readonly (double LiftW, double PropW) Demand(double liftPowerW, double propPowerW)
    {
        double lift = LiftDriven ? liftPowerW * LiftSpin * LiftSpin * LiftSpin : 0.0;
        return (lift, propPowerW * PropSpin * PropSpin * PropSpin);
    }

    /// <summary>Moves x toward the target by step, landing on it exactly rather than a rounding short.</summary>
    private static double Toward(double x, double target, double step)
    {
        double next = x < target ? Math.Min(target, x + step) : Math.Max(target, x - step);
        return Math.Abs(next - target) < 1e-9 ? target : next;
    }

}
