namespace Airships.Sim;

/// <summary>
/// The landing gear's suspension and tyres. Each leg is a spring and damper along its own axis;
/// its tyres grip sideways and roll freely along, or hold when the brakes are on. KSA's own ground
/// contact is rigid friction on the wheel colliders, which would make the gear a pair of skids,
/// so the colliders are sized to sit just clear of the ground while a leg has travel left and only
/// meet it once the leg bottoms out.
/// </summary>
public static class GearMath
{
    /// <summary>How far each leg can be pushed up into its sleeve, m.</summary>
    public const double TravelM = 0.6;

    /// <summary>The wheel colliders' radius is this much under the wheels' (AirshipsAssets.xml), m.</summary>
    public const double ColliderInsetM = 0.04;

    /// <summary>Tyre friction on dry ground, sideways or braking.</summary>
    public const double Grip = 0.8;

    /// <summary>Rolling resistance, as a share of the load.</summary>
    public const double RollingResistance = 0.015;

    /// <summary>The settings' limits: spring rate per leg, kN/m, and damping as a share of critical.</summary>
    public const double StiffnessMinKNPerM = 20.0, StiffnessMaxKNPerM = 1000.0;
    public const double DampingMax = 1.5;

    /// <summary>The lowest ride height, as a share of the travel: below it the legs have no travel left.</summary>
    public const double RideHeightMin = 0.2;

    /// <summary>
    /// How far a leg is pushed in, m, from the lowest wheel's height above the ground with the leg
    /// at its set length (negative: that far into it). The leg slides along its own axis, which
    /// may lean: legUp is the cosine of its angle to the vertical.
    /// </summary>
    public static double Compression(double lowestClearanceM, double legUp, double travelLeftM)
    {
        if (lowestClearanceM >= 0.0 || travelLeftM <= 0.0) return 0.0;
        return Math.Min(travelLeftM, -lowestClearanceM / Math.Max(legUp, 0.2));
    }

    /// <summary>Damping, N per m/s, that gives the damping ratio for a spring carrying this mass.</summary>
    public static double DampingNsPerM(double stiffnessNPerM, double ratio, double massKg) =>
        2.0 * ratio * Math.Sqrt(Math.Max(0.0, stiffnessNPerM * massKg));

    /// <summary>
    /// What a leg pushes on the ground, N: spring plus damper while compressed, never pulling.
    /// </summary>
    /// <param name="closingMPerS">How fast the leg is being pushed in, m/s.</param>
    public static double LoadN(double compressionM, double closingMPerS, double stiffnessNPerM, double dampingNsPerM)
    {
        if (compressionM <= 0.0) return 0.0;
        return Math.Max(0.0, stiffnessNPerM * compressionM + dampingNsPerM * closingMPerS);
    }

    /// <summary>
    /// The slip speed at which a tyre reaches full grip, m/s. Below it the grip grows with the slip,
    /// so a parked craft comes to rest instead of chattering. The force is held over a whole physics
    /// step, so the window widens with the load until one step cannot reverse the slip; the craft's
    /// turn about its middle makes a far-out leg's effective mass a fraction of the share.
    /// </summary>
    public static double SlipWindowMPerS(double loadN, double grip, double dt, double massShareKg) =>
        Math.Max(0.15, 30.0 * grip * loadN * dt / Math.Max(massShareKg, 1.0));

    /// <summary>Tyre force against a slip, N, up to grip times the load.</summary>
    public static double TyreN(double loadN, double slipMPerS, double grip, double windowMPerS) =>
        -grip * loadN * Math.Clamp(slipMPerS / windowMPerS, -1.0, 1.0);
}
