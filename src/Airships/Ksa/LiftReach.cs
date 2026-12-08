using Airships.Sim;
using KSA;

namespace Airships;

/// <summary>
/// Where the craft can land and what ground it can fly over, from its gas, its lift rotors and
/// its hull and wing lift, as ground heights above sea level. The Airship map colours by these and
/// the autopilot plans by them, so the two always agree.
///
/// - Gas lift at a height: the air the gas displaces, which holds while the cells are slack and
///   falls with the air's density above the height where they fill (the gas's own mass is in the
///   craft's mass).
///   Climbing past full cells vents hydrogen first; the lift lost is the same either way.
/// - Land: on the ground there, gas lift plus every lift rotor at full power (as much as the
///   generators can supply) carries the weight with <see cref="HoverMargin"/> to spare. Rotor
///   thrust falls as the air thins, so high ground can be out of reach.
/// - Cross: at the ground plus the autopilot's <see cref="Autopilot.TerrainMarginM"/>, gas lift
///   plus hull and wing lift at cruise speed and the autopilot's largest nose-up trim, less
///   <see cref="CruiseMargin"/>, carries the weight, and the craft stays under the height where
///   helium would vent (helium is the costly gas; past that is red). With no margin a loaded craft
///   was allowed ground it could only just hold over, could not climb to it, and flew into it.
/// - Cruise ceiling: the highest it can fly level at cruise speed, gas plus hull and wing lift
///   at the autopilot's largest trim, no margin (above sea level). It falls as hydrogen is vented.
/// - Vent line: ground whose crossing takes the craft past full cells, so it vents hydrogen,
///   which the cryotank top-up can replace. The map draws its edge; the autopilot avoids it when
///   it can.
/// </summary>
internal readonly record struct LiftReach(double LandMaxM, double CrossMaxM, double VentLineM, double CruiseMps, double CruiseCeilingM)
{
    /// <summary>Rotor thrust must beat what the gas leaves to carry by this factor, for control.</summary>
    public const double HoverMargin = 1.1;

    /// <summary>Hull and wing lift must beat what the gas leaves to carry by this factor, to climb.</summary>
    public const double CruiseMargin = 1.15;

    private const double G0 = 9.80665, StepM = 10.0, LowestM = -500.0, HighestM = 12000.0;

    public static readonly LiftReach None = new(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity, 0.0, double.NegativeInfinity);

    public bool CanLand(double groundM) => groundM <= LandMaxM && groundM <= CrossMaxM;
    public bool CanCross(double groundM) => groundM <= CrossMaxM;
    public bool Vents(double groundM) => groundM > VentLineM;

    public static LiftReach Of(Vehicle v, AirshipPrepareHook.Reading r, double cruiseMps)
    {
        double rho0 = AirDensity.SeaLevel(v.Parent);
        if (rho0 <= 0.0 || r.Envelopes == 0) return None;
        double Rho(double h) => AirDensity.Density(v.Parent, h);
        double Alt(double rho) => AirDensity.AltitudeOf(v.Parent, rho);

        double weight = r.TotalMassKg;
        double displaced = r.PressureHeightDensity * r.HullVolumeM3;
        // The gas's own mass is in the craft's mass already: lift here is the air displaced.
        double GasLift(double h) => displaced * Math.Min(1.0, Rho(h) / Math.Max(1e-9, r.PressureHeightDensity));

        // Every lift rotor at its rated power, or its share of the generators if they cannot run them all.
        AirshipPrepareHook.LiftUnit[] units = r.LiftUnits ?? Array.Empty<AirshipPrepareHook.LiftUnit>();
        double rated = units.Sum(x => x.PowerW);
        double powerShare = rated > 0.0 ? Math.Min(1.0, r.GeneratorRatedW / rated) : 0.0;
        double RotorLift(double h) => units.Sum(x => RotorMath.ThrustN(x.PowerW * powerShare, x.Efficiency, Rho(h), x.DiskM2, 0.0, 0.0)) / G0;
        // Cruising with the pushers swung up for lift (PusherSpec.LiftTiltMaxDeg): they lose a
        // little forward thrust, so the speed drops by the cube root of its cosine, and the swung
        // share of their thrust at that speed lifts. Hull and wing lift go with the lower speed.
        double tilt = r.PusherPowerW > 0.0 ? PusherSpec.LiftTiltMaxDeg * Math.PI / 180.0 : 0.0;
        double tiltMps = cruiseMps * Math.Cbrt(Math.Cos(tilt));
        double tiltLiftKg = tiltMps > 1.0 ? r.PusherPowerW * PusherSpec.Efficiency / tiltMps * Math.Sin(tilt) / G0 : 0.0;
        double AeroLift(double h) => 0.5 * Rho(h) * tiltMps * tiltMps * r.AeroLiftPerQM2 / G0 + tiltLiftKg;

        double fullCells = Alt(r.PressureHeightDensity), heliumVents = Alt(r.HeliumFullDensity);
        double over = Autopilot.TerrainMarginM;
        double crossCap = double.IsNaN(heliumVents) ? HighestM : heliumVents - over;

        // Both tests only get harder with height, so the highest ground that passes is the first
        // that fails, less a step.
        double Highest(Func<double, bool> passes, double cap)
        {
            if (!passes(LowestM)) return double.NegativeInfinity;
            for (double h = LowestM + StepM; h <= cap; h += StepM)
                if (!passes(h)) return h - StepM;
            return cap;
        }
        double land = Highest(h => GasLift(h) + RotorLift(h) / HoverMargin >= weight, HighestM);
        double cross = Highest(h => GasLift(h + over) + AeroLift(h + over) / CruiseMargin >= weight, crossCap);
        double ventLine = double.IsNaN(fullCells) ? double.PositiveInfinity : fullCells - RangeMap.ClearanceM;
        double ceiling = Highest(h => GasLift(h) + AeroLift(h) >= weight, HighestM);
        return new LiftReach(land, cross, ventLine, cruiseMps, ceiling);
    }
}
