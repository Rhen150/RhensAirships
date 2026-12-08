using Airships.Sim;
using KSA;

namespace Airships;

/// <summary>
/// How far the fuel aboard takes the craft at each speed, the speed that goes furthest, and how
/// fast the autopilot can fly and still reach its destination.
///
/// - Energy: the electricity in the diesel and the tanks' hydrogen at the generators' efficiencies.
/// - Power at a speed, the larger of:
///   - the generators' floor: each runs at least its minimum stable throttle (GeneratorSpec
///     .MinThrottle), whatever the load;
///   - the propellers' draw: parasitic drag, which goes as the speed squared (power as its cube),
///     plus lift-induced drag. A craft heavier than its gas holds height on hull and wing lift, and
///     a slender hull's lift comes as a normal force tilted back by its angle of attack, so the
///     drag is the lift times that angle. The angle grows as one over the speed squared (lift goes
///     as the speed squared), so induced power goes as one over the speed: slow, heavy flight
///     costs more, not less. Both divided by the propellers' efficiency.
///   Calibrated at the cruise speed it holds flat out (AirshipPrepareHook.CruiseMps): the
///   parasitic part is what the full power leaves after the induced part there.
/// - Best range speed ("slow steaming"): where the range peaks. Slower than that, the generators'
///   floor and the induced drag cost more than the slower speed saves.
/// - The autopilot never slows below the best range speed, nor below the slowest that holds height
///   over the ground ahead (LiftReach, with <see cref="SlowestMargin"/>), nor <see cref="MinMps"/>.
/// - <see cref="Reserve"/>: the speed is picked for this much more distance than is left. Climbs on
///   the rotors and headwinds cost fuel the model misses; the autopilot works the speed out again
///   as it goes, so it corrects itself.
/// </summary>
internal static class FuelPlan
{
    public const double Reserve = 1.15, MinMps = 15.0;

    /// <summary>
    /// The slowest speed that holds height is raised by this factor: half again the hull lift (lift
    /// goes as the speed squared), so it holds level with the nose about half way up and has trim
    /// left to climb.
    /// </summary>
    public const double SlowestMargin = 1.25;

    private const double G0 = 9.80665, ScanStepMps = 0.25;

    /// <summary>
    /// Measured against the lift-times-angle estimate of induced drag. AirshipTest11, 4 t heavier
    /// than its gas, drew 118 kJ a metre flat out at 51 m/s and 83 kJ a metre at 30-40 m/s
    /// (2026-10-06); fitting drag as a v^2 + b / v^2 to those puts the induced part 14 times the
    /// estimate (the hull's body lift is far less efficient than the slender-body figure, and the
    /// trimmed elevators and swung pushers add their own) and the best range speed near 32 m/s.
    /// </summary>
    private const double InducedCalibration = 14.0;

    /// <summary>Power the craft draws at a speed, W, and so its range on some energy.</summary>
    /// <param name="FullMps">Cruise speed flat out, m/s.</param>
    /// <param name="FullW">Propulsion power flat out, W.</param>
    /// <param name="FloorW">The generators' least output, W.</param>
    /// <param name="ParasiticFullW">Parasitic share of FullW at FullMps, W.</param>
    /// <param name="InducedWmps">Induced power times speed, W m/s (induced power is this over the speed).</param>
    public readonly record struct Model(double EnergyJ, double FullMps, double FullW, double FloorW, double ParasiticFullW, double InducedWmps)
    {
        public double PowerW(double mps)
        {
            double x = mps / FullMps;
            return Math.Max(FloorW, ParasiticFullW * x * x * x + InducedWmps / Math.Max(mps, 1.0));
        }

        public double RangeM(double mps)
        {
            double p = PowerW(mps);
            return p > 0.0 && FullMps > 0.0 ? EnergyJ / p * mps : 0.0;
        }

        /// <summary>The speed that goes furthest, m/s, between MinMps and full.</summary>
        public double BestMps()
        {
            double best = FullMps, bestRange = RangeM(FullMps);
            for (double s = MinMps; s < FullMps; s += ScanStepMps)
            {
                double r = RangeM(s);
                if (r > bestRange) (best, bestRange) = (s, r);
            }
            return best;
        }
    }

    public static Model ModelOf(AirshipPrepareHook.Reading r, AirshipControl.Settings set)
    {
        double full = AirshipPrepareHook.CruiseMps(r, set);
        double energy = r.DieselKg / GeneratorSpec.Diesel.FuelKgPerJ + r.HydrogenKg / GeneratorSpec.FuelCellStack.FuelKgPerJ;
        double prop = r.PusherPowerW + r.Pods * LiftPodSpec.PropPowerW + r.FanRatedW;
        double fullW = prop > 0.0 ? Math.Min(prop, r.GeneratorRatedW) : r.GeneratorRatedW;
        // Induced: drag = lift x angle, angle = trim limit x lift / (q x lift per q at that trim).
        double liftN = Math.Max(0.0, -r.NetLiftKg) * G0;
        double alpha = r.MaxTrimDeg * Math.PI / 180.0;
        double induced = r.AeroLiftPerQM2 > 0.0 && r.AirDensity > 0.0
            ? InducedCalibration * 2.0 * alpha * liftN * liftN / (r.AirDensity * r.AeroLiftPerQM2 * PusherSpec.Efficiency)
            : 0.0;
        double parasitic = Math.Max(0.2 * fullW, fullW - induced / Math.Max(full, 1.0));
        return new Model(energy, full, fullW, Math.Min(r.GeneratorMinW, fullW), parasitic, induced);
    }

    /// <param name="FullMps">Cruise speed flat out, m/s.</param>
    /// <param name="FullRangeM">Range at that speed, m.</param>
    /// <param name="BestMps">Best range speed, m/s.</param>
    /// <param name="BestRangeM">Range at the best range speed, m.</param>
    /// <param name="SlowestMps">Slowest it can hold height over the ground asked about, with the margin, m/s, or NaN if not even flat out.</param>
    /// <param name="SpeedMps">Speed it will fly: the fastest that reaches with the reserve, never under the floor (best range or slowest); FullMps if flat out reaches.</param>
    /// <param name="ReachM">How far it gets at SpeedMps, m.</param>
    public readonly record struct Advice(double FullMps, double FullRangeM, double BestMps, double BestRangeM, double SlowestMps, double SpeedMps, double ReachM)
    {
        public bool Slowed => SpeedMps < FullMps - 0.5;
        public bool Short(double distanceM) => ReachM < distanceM;
    }

    /// <param name="distanceM">How far there is still to go, m.</param>
    /// <param name="highestGroundM">Highest ground it must cross, above sea level, m (or ahead, in flight).</param>
    public static Advice Advise(Vehicle v, AirshipPrepareHook.Reading r, AirshipControl.Settings set, double distanceM, double highestGroundM)
    {
        Model m = ModelOf(r, set);
        double full = m.FullMps;
        double best = m.BestMps();
        double slowest = SlowestMps(v, r, full, highestGroundM);
        if (!double.IsNaN(slowest)) slowest = Math.Min(full, SlowestMargin * slowest);
        double floor = Math.Max(best, double.IsNaN(slowest) ? full : slowest);
        double speed = full;
        if (m.RangeM(full) < Reserve * distanceM)
        {
            // Range rises as it slows down to the best range speed: the fastest that still reaches.
            speed = floor;
            for (double s = full - ScanStepMps; s >= floor; s -= ScanStepMps)
                if (m.RangeM(s) >= Reserve * distanceM) { speed = s; break; }
        }
        return new Advice(full, m.RangeM(full), best, m.RangeM(best), slowest, speed, m.RangeM(speed));
    }

    /// <summary>The slowest speed, m/s, at which it can still cross this ground, or NaN if it cannot at full speed.</summary>
    public static double SlowestMps(Vehicle v, AirshipPrepareHook.Reading r, double fullMps, double groundM)
    {
        if (double.IsNaN(groundM)) groundM = 0.0;
        if (!LiftReach.Of(v, r, fullMps).CanCross(groundM)) return double.NaN;
        if (LiftReach.Of(v, r, MinMps).CanCross(groundM)) return MinMps;
        double lo = MinMps, hi = fullMps;
        while (hi - lo > 0.5)
        {
            double mid = 0.5 * (lo + hi);
            if (LiftReach.Of(v, r, mid).CanCross(groundM)) hi = mid; else lo = mid;
        }
        return hi;
    }
}
