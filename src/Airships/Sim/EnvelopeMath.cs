namespace Airships.Sim;

/// <summary>
/// The physics of one rigid-airship envelope, with no game types, so it is testable headlessly.
///
/// The hull is a rigid frame open to the outside air, holding helium in gas cells. Cells are not
/// pressurised: the helium sits at ambient pressure and fills as much of the hull as its mass
/// takes at the local air density. Climbing, the gas expands into the cells' slack, so the lift
/// stays the same; once the cells are full (the pressure height) the excess vents and the lift
/// falls with the air. In flight the gas can only be vented, never added.
///
/// Two gases: helium, and hydrogen in two cells (fore and aft) inside it, a fifth of the gas by
/// volume when the cells are filled. Hydrogen is the cheap gas: whatever has to vent, at the
/// pressure height or through the valve, is hydrogen while any is left, so the expensive helium
/// stays aboard. The helium round the hydrogen cells keeps air away from them. Where the
/// hydrogen cells sit is not modelled; the gas acts at the hull's centre of buoyancy.
/// </summary>
public static class EnvelopeMath
{
    /// <summary>Length (along part +X) and diameter of the authored mesh at scale 1.</summary>
    public const double BaseLengthM = 20.0;
    public const double BaseDiameterM = 5.0;

    /// <summary>
    /// Mesh volume over L*D*D. A prolate spheroid is pi/6 = 0.5236; the authored hull is fuller
    /// at the nose and finer at the tail. Measured off the mesh by blender/build_placeholders.py.
    /// </summary>
    public const double ShapeFill = 0.5085;

    /// <summary>
    /// Helium over air density at the same pressure and temperature: molar masses 4.0026 / 28.965.
    /// </summary>
    public const double HeliumToAir = 0.13819;

    /// <summary>Hydrogen over air density: molar masses 2.016 / 28.965.</summary>
    public const double HydrogenToAir = 0.06960;

    /// <summary>Hydrogen's share of the gas volume when the cells are filled.</summary>
    public const double HydrogenShare = 0.2;

    public const double SeaLevelAirDensity = 1.225;

    /// <summary>
    /// Structure per m3 of envelope: near-future rigid, a T1200 carbon frame (about 0.45 kg per m2
    /// of hull) under a 0.2 kg/m2 liquid-crystal-polymer laminate skin, with light gas cells and
    /// the fins: about 4.2 t for the 24,400 m3 test hull. Was 0.4, between fabric (~0.1) and
    /// Hindenburg-class duralumin (~0.6).
    /// </summary>
    public const double StructureKgPerM3 = 0.17;

    public const double FixedStructureKg = 50.0;

    /// <summary>Vent valve flow, as a share of a full envelope's gas per second.</summary>
    public const double VentShare = 0.005;

    /// <summary>Below this air density the gas is not vented for being over-full: that is space.</summary>
    public const double MinVentingAirDensity = 0.01;

    public const double MinScale = 0.1;
    public const double MaxScale = 20.0;

    /// <summary>Crossflow drag coefficient of a long round body, broadside on.</summary>
    public const double CrossflowCd = 1.2;

    public static double LengthM(double scaleX) => BaseLengthM * scaleX;

    public static double DiameterM(double scaleYZ) => BaseDiameterM * scaleYZ;

    public static double VolumeM3(double lengthM, double diameterM) => ShapeFill * lengthM * diameterM * diameterM;

    public static double VolumeFromScale(double sx, double sy, double sz) =>
        ShapeFill * BaseLengthM * sx * (BaseDiameterM * sy) * (BaseDiameterM * sz);

    public static double StructureMassKg(double volumeM3) => FixedStructureKg + StructureKgPerM3 * volumeM3;

    /// <summary>Helium that fills the cells completely at this air density, kg.</summary>
    public static double FullGasKg(double volumeM3, double airDensity) => volumeM3 * HeliumToAir * airDensity;

    /// <summary>The volume the gas takes at ambient pressure, capped at the hull, m3.</summary>
    public static double GasVolumeM3(double volumeM3, double gasKg, double airDensity)
    {
        if (airDensity <= 1e-9) return volumeM3;
        return Math.Min(volumeM3, gasKg / (HeliumToAir * airDensity));
    }

    /// <summary>Gas over what fits at this air density: the relief valves let it go, kg.</summary>
    public static double OverflowKg(double volumeM3, double gasKg, double airDensity) =>
        airDensity < MinVentingAirDensity ? 0.0 : Math.Max(0.0, gasKg - FullGasKg(volumeM3, airDensity));

    /// <summary>Share of the cells the gas fills, 0..1.</summary>
    public static double CellFill(double volumeM3, double gasKg, double airDensity) =>
        volumeM3 > 0.0 ? GasVolumeM3(volumeM3, gasKg, airDensity) / volumeM3 : 0.0;

    public static double TotalMassKg(double volumeM3, double gasKg) => StructureMassKg(volumeM3) + gasKg;

    /// <summary>What the envelope can carry besides itself, in kg, at an air density.</summary>
    public static double NetLiftKg(double volumeM3, double gasKg, double airDensity) =>
        GasVolumeM3(volumeM3, gasKg, airDensity) * airDensity - TotalMassKg(volumeM3, gasKg);

    /// <summary>
    /// The air density at which the cells are exactly full: above the altitude where the air is
    /// this thin, the lift falls. Zero for no gas.
    /// </summary>
    public static double PressureHeightDensity(double volumeM3, double gasKg) =>
        volumeM3 > 0.0 ? gasKg / (HeliumToAir * volumeM3) : 0.0;

    /// <summary>
    /// The air density at the static ceiling, where the gas alone holds the whole craft, or NaN
    /// when it cannot even at the ground. Below the pressure height the gas lifts
    /// gas/HeliumToAir whatever the density; above it the cells are full and venting, so lift is
    /// V rho (1 - HeliumToAir) against everything but the gas. Lighter than the craft below the
    /// pressure height means it rises through it to where the second equals the craft.
    /// </summary>
    /// <param name="craftMassKg">The whole craft, gas included.</param>
    public static double CeilingDensity(double volumeM3, double gasKg, double craftMassKg)
    {
        if (volumeM3 <= 0.0 || gasKg / HeliumToAir <= craftMassKg) return double.NaN;
        return (craftMassKg - gasKg) / (volumeM3 * (1.0 - HeliumToAir));
    }

    /// <summary>
    /// The air the gas pushes aside below the pressure height, kg: its lift, whatever the density,
    /// since both thin out together.
    /// </summary>
    public static double DisplacedAirKg(double heliumKg, double hydrogenKg) =>
        heliumKg / HeliumToAir + hydrogenKg / HydrogenToAir;

    /// <summary>The volume both gases take at ambient pressure, capped at the hull, m3.</summary>
    public static double GasVolumeM3(double volumeM3, double heliumKg, double hydrogenKg, double airDensity)
    {
        if (airDensity <= 1e-9) return volumeM3;
        return Math.Min(volumeM3, DisplacedAirKg(heliumKg, hydrogenKg) / airDensity);
    }

    /// <summary>The helium and hydrogen that fill the hull at this air density, the hydrogen a share of the volume, kg.</summary>
    public static (double Helium, double Hydrogen) FillKg(double volumeM3, double airDensity, double hydrogenShare = HydrogenShare) =>
        (volumeM3 * (1.0 - hydrogenShare) * HeliumToAir * airDensity, volumeM3 * hydrogenShare * HydrogenToAir * airDensity);

    /// <summary>
    /// Gas over what fits at this air density, kg, which the relief valves let go: hydrogen first,
    /// helium only once the hydrogen is gone.
    /// </summary>
    public static (double Helium, double Hydrogen) OverflowKg(double volumeM3, double heliumKg, double hydrogenKg, double airDensity)
    {
        if (airDensity < MinVentingAirDensity) return (0.0, 0.0);
        double excess = DisplacedAirKg(heliumKg, hydrogenKg) - volumeM3 * airDensity;
        if (excess <= 0.0) return (0.0, 0.0);
        double hydrogen = Math.Min(hydrogenKg, excess * HydrogenToAir);
        excess -= hydrogen / HydrogenToAir;
        return (Math.Min(heliumKg, Math.Max(0.0, excess) * HeliumToAir), hydrogen);
    }

    /// <summary>The air density at which both gases together fill the cells.</summary>
    public static double PressureHeightDensity(double volumeM3, double heliumKg, double hydrogenKg) =>
        volumeM3 > 0.0 ? DisplacedAirKg(heliumKg, hydrogenKg) / volumeM3 : 0.0;

    /// <summary>
    /// The static ceiling's air density with both gases, or NaN when the gas cannot lift the craft
    /// even below the pressure height. Above it the full cells push aside V rho of air and keep the
    /// helium and what hydrogen still fits, the rest vented: V rho = M - h2 + HydrogenToAir (V rho -
    /// he / HeliumToAir). Should that need more hydrogen than there is, the hydrogen is all gone and
    /// the ceiling is the helium-only one for the craft without it.
    /// </summary>
    /// <param name="craftMassKg">The whole craft, both gases included.</param>
    public static double CeilingDensity(double volumeM3, double heliumKg, double hydrogenKg, double craftMassKg)
    {
        if (volumeM3 <= 0.0 || DisplacedAirKg(heliumKg, hydrogenKg) <= craftMassKg) return double.NaN;
        double rho = (craftMassKg - hydrogenKg - heliumKg * HydrogenToAir / HeliumToAir) / (volumeM3 * (1.0 - HydrogenToAir));
        if (rho * volumeM3 >= heliumKg / HeliumToAir) return rho;
        return CeilingDensity(volumeM3, heliumKg, craftMassKg - hydrogenKg);
    }

    /// <summary>
    /// Helium and hydrogen, in the fill's proportions, that hold a craft at a share of neutral
    /// below its pressure height (1.02: 2% light), or NaN when the hull cannot hold that much gas
    /// at this air density.
    /// </summary>
    /// <param name="otherMassKg">Everything on the craft but its gas.</param>
    public static (double Helium, double Hydrogen) NeutralMixKg(double volumeM3, double otherMassKg, double airDensity,
        double share = 1.0, double hydrogenShare = HydrogenShare)
    {
        // Per kg of air pushed aside the mix weighs m; lift X = share (other + m X).
        double m = (1.0 - hydrogenShare) * HeliumToAir + hydrogenShare * HydrogenToAir;
        double x = share * otherMassKg / (1.0 - share * m);
        if (x > volumeM3 * airDensity) return (double.NaN, double.NaN);
        return (x * (1.0 - hydrogenShare) * HeliumToAir, x * hydrogenShare * HydrogenToAir);
    }

    /// <summary>
    /// The pitch a craft settles at hanging from its gas, rad, nose up positive: it turns until
    /// its mass centre is under its buoyancy centre.
    /// </summary>
    /// <param name="massAheadM">How far the mass centre lies ahead of the buoyancy centre, m.</param>
    /// <param name="massBelowM">How far it lies below it, m.</param>
    public static double RestPitchRad(double massAheadM, double massBelowM) =>
        -Math.Atan2(massAheadM, Math.Max(massBelowM, 1e-6));

    /// <summary>
    /// The gas that makes a craft neutrally buoyant below its pressure height, or NaN when even full
    /// cells at this air density cannot lift it.
    /// </summary>
    /// <param name="otherMassKg">Everything on the craft that is not an envelope.</param>
    public static double NeutralGasKg(double volumeM3, double otherMassKg, double airDensity)
    {
        // Below the pressure height, lift = gas/HeliumToAir - gas; solve for gas.
        double gas = (StructureMassKg(volumeM3) + otherMassKg) / (1.0 / HeliumToAir - 1.0);
        return gas <= FullGasKg(volumeM3, airDensity) ? gas : double.NaN;
    }

    /// <summary>
    /// Principal moments of a solid ellipsoid with these full axes, about its centre. Inertia is
    /// approximate for a hull whose mass is mostly frame and skin; it only sets how fast it turns.
    /// </summary>
    public static (double Ixx, double Iyy, double Izz) Inertia(double massKg, double lx, double ly, double lz)
    {
        double a2 = lx * lx / 4.0, b2 = ly * ly / 4.0, c2 = lz * lz / 4.0;
        return (massKg * (b2 + c2) / 5.0, massKg * (a2 + c2) / 5.0, massKg * (a2 + b2) / 5.0);
    }

    /// <summary>
    /// Rotational drag of a hull swinging about an axis through its middle, perpendicular to its
    /// length: each slice of length dr at radius r meets air at w*r, so the torque is
    /// 0.5*rho*Cd*D * w^2 * integral(r^3 dr) over +-L/2 = 0.5*rho*Cd*D*L^4/32 * w^2. This returns
    /// everything but rho and w^2.
    /// </summary>
    public static double CrossflowDamping(double lengthM, double diameterM) =>
        0.5 * CrossflowCd * diameterM * Math.Pow(lengthM, 4) / 32.0;
}
