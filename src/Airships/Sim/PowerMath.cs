namespace Airships.Sim;

/// <summary>
/// Generators and what they burn, from the KSP mod's spec: a RED A03 aviation diesel genset and a
/// PowerCell PS-200 PEM fuel cell. Both breathe air for their oxygen, and both make water, which an
/// airship keeps as ballast so burning fuel does not leave it light.
/// </summary>
public sealed record GeneratorSpec(
    string PartId, string Name, double RatedW, double MinThrottle, double FuelKgPerJ, double WaterPerFuel,
    string Fuel, double DryMassKg)
{
    /// <summary>Jet-A1 lower heating value, J/kg.</summary>
    public const double DieselLhv = 43e6;

    /// <summary>Hydrogen lower heating value, J/kg.</summary>
    public const double HydrogenLhv = 120e6;

    /// <summary>Thinner air than this has too little oxygen to burn.</summary>
    public const double MinAirDensity = 0.01;

    public static readonly GeneratorSpec Diesel = new(
        "Airships_Prefab_GensetA03", "A03 Diesel Genset", 338_000.0, 0.25,
        // 209 g/kWh brake specific fuel consumption, about 40% efficient.
        0.209 / 3.6e6, 1.24, "diesel", 363.0);

    public static readonly GeneratorSpec FuelCell = new(
        "Airships_Prefab_FuelCellPS200", "PS-200 Fuel Cell", 200_000.0, 0.10,
        // 55% efficient on hydrogen's lower heating value.
        1.0 / (0.55 * HydrogenLhv), 9.0, "hydrogen", 180.0);

    /// <summary>
    /// A near-future PEM stack for a fast cargo airship: 1.6 MW at 2 kW/kg with its cooling and
    /// air supply (aviation fuel-cell systems target 2-3 kW/kg), 55% on hydrogen's lower heating
    /// value. Four drive 120 mph cruise.
    /// </summary>
    public static readonly GeneratorSpec FuelCellStack = new(
        "Airships_Prefab_FuelCellStack", "FC-1600 Fuel Cell Stack", 1_600_000.0, 0.05,
        1.0 / (0.55 * HydrogenLhv), 9.0, "hydrogen", 800.0);

    public static readonly GeneratorSpec[] All = { Diesel, FuelCell, FuelCellStack };

    public static GeneratorSpec? ForPart(string partId)
    {
        foreach (GeneratorSpec g in All)
            if (g.PartId == partId) return g;
        return null;
    }

    /// <summary>
    /// The power a running generator is asked for: what the load draws, held between its minimum
    /// stable throttle and its rating.
    /// </summary>
    public double LoadFollow(double demandW) => Math.Clamp(demandW, MinThrottle * RatedW, RatedW);

    public double FuelKg(double joules) => FuelKgPerJ * joules;

    public double WaterKg(double joules) => FuelKg(joules) * WaterPerFuel;
}

/// <summary>
/// Tanks the mod tracks the contents of: water ballast, diesel and liquid hydrogen. StartShare is
/// how full a new tank (or a ground crew refill) leaves it.
/// </summary>
public sealed record TankSpec(string PartId, string Name, string Contents, double CapacityKg, double DryMassKg,
    double LengthM, double DiameterM, double StartShare, bool Trim = false)
{
    public static readonly TankSpec Water = new("Airships_Prefab_WaterTank", "Water Ballast Tank (1 t)", "water", 1000.0, 60.0, 1.3, 1.25, 1.0);

    /// <summary>
    /// The owner's trim tank: a 4 x 1 x 2 m box inside the hull near each end. Water pumps between
    /// the foremost and aftmost to trim the pitch, and dumps with the other water ballast.
    /// </summary>
    public static readonly TankSpec TrimWater = new("Airships_Prefab_TrimTank", "Trim Ballast Tank (6 t)", "water", 6000.0, 60.0, 4.0, 1.5, 0.0, Trim: true);

    public static readonly TankSpec Diesel = new("Airships_Prefab_DieselTank", "Diesel Tank (800 kg)", "diesel", 800.0, 55.0, 1.3, 1.25, 1.0);

    /// <summary>Cryogenic: 1 m3 holds 71 kg of liquid hydrogen behind 250 kg of insulated wall.</summary>
    public static readonly TankSpec Hydrogen = new("Airships_Prefab_H2Tank", "Liquid Hydrogen Tank (71 kg)", "hydrogen", 71.0, 250.0, 1.6, 1.0, 1.0);

    /// <summary>
    /// A carbon-fibre cryotank sized for 4,000 km at 120 mph, carried inside the hull: 7.4 t of
    /// liquid hydrogen (104 m3) in 7.4 t of wall and insulation, half the full weight fuel, the
    /// aggressive near-future figure (today's aerospace cryotanks are nearer a third).
    /// </summary>
    public static readonly TankSpec CryoHydrogen = new("Airships_Prefab_LH2Cryotank", "LH2 Cryotank (7.4 t)", "hydrogen", 7400.0, 7400.0, 10.0, 3.8, 1.0);

    public static readonly TankSpec[] All = { Water, TrimWater, Diesel, Hydrogen, CryoHydrogen };

    public static TankSpec? ForPart(string partId)
    {
        foreach (TankSpec t in All)
            if (t.PartId == partId) return t;
        return null;
    }
}
