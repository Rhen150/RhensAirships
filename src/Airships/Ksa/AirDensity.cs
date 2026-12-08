using KSA;

namespace Airships;

/// <summary>
/// Air density against height above sea level, from the body's own atmosphere.
///
/// Up to KSA 2026.9 an atmosphere was a single exponential (SeaLevelDensity and ScaleHeight in
/// PhysicalAtmosphereReference), and the mod used rho0 * exp(-h / H) and its inverse everywhere.
/// Since 2026.11 the game builds a layered atmosphere from a temperature profile and a gas mixture
/// (PhysicalAtmosphere, from IParentBody.GetPhysicalAtmosphere), with no single scale height. These
/// two functions ask it directly, so the gauges, the autopilot and the lift reach agree with the
/// air the game's own buoyancy term uses.
/// </summary>
internal static class AirDensity
{
    /// <summary>Density at a height above sea level, kg/m^3, or NaN when the body has no air.</summary>
    public static double Density(IParentBody? body, double altM)
    {
        PhysicalAtmosphere? atm = body?.GetPhysicalAtmosphere();
        return atm is null ? double.NaN : atm.ComputeDensityAtAltitude(altM);
    }

    /// <summary>Sea-level density, kg/m^3, or 0 when the body has no air.</summary>
    public static double SeaLevel(IParentBody? body) => body?.GetPhysicalAtmosphere()?.SeaLevelDensity ?? 0.0;

    /// <summary>
    /// The height above sea level where the air has this density, m, or NaN when the body has no
    /// air or the density is outside the atmosphere's range. Density falls with height in every
    /// layer, so a bisection between sea level and the top of the atmosphere finds it (to 1 cm).
    /// </summary>
    public static double AltitudeOf(IParentBody? body, double density)
    {
        PhysicalAtmosphere? atm = body?.GetPhysicalAtmosphere();
        if (atm is null || !(density > 0.0)) return double.NaN;
        double lo = 0.0, hi = atm.Height > 0.0 ? atm.Height : 200000.0;
        if (density > atm.ComputeDensityAtAltitude(lo) || density < atm.ComputeDensityAtAltitude(hi)) return double.NaN;
        for (int i = 0; i < 60 && hi - lo > 0.01; i++)
        {
            double mid = 0.5 * (lo + hi);
            if (atm.ComputeDensityAtAltitude(mid) > density) lo = mid; else hi = mid;
        }
        return 0.5 * (lo + hi);
    }
}
