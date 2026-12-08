namespace Airships.Sim;

/// <summary>
/// A power-limited ducted fan, by actuator-disk momentum theory. Thrust falls with airspeed on its
/// own, so no hand-tuned velocity curve is needed: at the KSP E-460's 460 kW and 4.66 m duct this
/// gives its 20.7 kN static thrust at an efficiency of 1.0.
/// </summary>
public static class FanMath
{
    /// <summary>Shaft-to-jet efficiency: motor, blade and duct losses together.</summary>
    public const double Efficiency = 0.8;

    public static double DiskAreaM2(double diameterM) => Math.PI * diameterM * diameterM / 4.0;

    /// <summary>
    /// Thrust in newtons for a shaft power, air density, disk area and the airspeed along the fan's
    /// axis (negative when the air comes from behind; treated as zero, which is conservative).
    /// </summary>
    public static double ThrustN(double powerW, double airDensity, double diskAreaM2, double axialSpeed)
    {
        if (powerW <= 0.0 || airDensity <= 0.0 || diskAreaM2 <= 0.0) return 0.0;
        double v = Math.Max(0.0, axialSpeed);
        double jet = Efficiency * powerW;
        double k = 2.0 * airDensity * diskAreaM2;

        // Induced velocity w solves k*w*(v+w)^2 = jet, then T = k*w*(v+w). The left side rises
        // monotonically in w, so bisection between 0 and the static answer always converges.
        double hi = Math.Cbrt(jet / k) + 1.0;
        double lo = 0.0;
        for (int i = 0; i < 60; i++)
        {
            double w = 0.5 * (lo + hi);
            if (k * w * (v + w) * (v + w) > jet) hi = w;
            else lo = w;
        }
        double wi = 0.5 * (lo + hi);
        return k * wi * (v + wi);
    }
}
