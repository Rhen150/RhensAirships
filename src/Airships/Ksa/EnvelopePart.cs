using Airships.Sim;
using Brutal.Numerics;
using KSA;

namespace Airships;

/// <summary>
/// Recognises envelope parts and owns their helium and hydrogen (EnvelopeMath). KSA has no custom
/// part modules, so an envelope is inert structure that this mod finds by template Id.
/// </summary>
internal static class EnvelopePart
{
    public const string PartId = "Airships_Prefab_Envelope";

    private static readonly PartQuantity Gas = new("gas", Is);
    private static readonly PartQuantity Hydrogen = new("liftH2", Is);

    public static bool Is(Part? part) => part is not null && !part.IsSubPart && part.Id == PartId;

    public static double VolumeM3(Part part)
    {
        double3 s = part.Scale;
        return EnvelopeMath.VolumeFromScale(s.X, s.Y, s.Z);
    }

    /// <summary>
    /// The helium aboard, kg. A craft seen for the first time is filled to full cells at the air it
    /// is in, or at sea level in vacuum or in the editor, a fifth of the volume hydrogen: what a
    /// ground crew would put in.
    /// </summary>
    public static double GasKg(Part part, double airDensity)
    {
        Seed(part, airDensity);
        return Gas.Get(part);
    }

    /// <summary>The hydrogen aboard, kg. A craft saved before there was hydrogen has none.</summary>
    public static double HydrogenKg(Part part, double airDensity)
    {
        Seed(part, airDensity);
        double h = Hydrogen.Get(part);
        if (!double.IsNaN(h)) return h;
        Hydrogen.Set(part, 0.0);
        return 0.0;
    }

    private static void Seed(Part part, double airDensity)
    {
        if (!double.IsNaN(Gas.Get(part))) return;
        double rho = airDensity > EnvelopeMath.MinVentingAirDensity ? airDensity : EnvelopeMath.SeaLevelAirDensity;
        (double he, double h2) = EnvelopeMath.FillKg(VolumeM3(part), rho);
        Gas.Set(part, he);
        Hydrogen.Set(part, h2);
    }

    public static void SetGasKg(Part part, double kg) => Gas.Set(part, Math.Max(0.0, kg));

    public static void SetHydrogenKg(Part part, double kg) => Hydrogen.Set(part, Math.Max(0.0, kg));

    /// <summary>Forgets the stored gas, so the next read fills the cells again.</summary>
    public static void Refill(Part part)
    {
        Gas.Reset(part);
        Hydrogen.Reset(part);
    }

    /// <summary>
    /// Writes structure plus helium into the part's inert mass, and both gases into the part's
    /// stock substance entries for KSA's resources panel (StockSubstances).
    /// </summary>
    public static bool ApplyMass(Part part, double airDensity)
    {
        double3 s = part.Scale;
        double he = GasKg(part, airDensity), h2 = HydrogenKg(part, airDensity);
        StockSubstances.Mirror(part, "gas", he);
        StockSubstances.Mirror(part, "liftH2", h2);
        double mass = EnvelopeMath.TotalMassKg(VolumeM3(part), he + h2);
        return InertMassWriter.Apply(part, mass, new double3(
            EnvelopeMath.LengthM(s.X), EnvelopeMath.DiameterM(s.Y), EnvelopeMath.DiameterM(s.Z)));
    }
}

/// <summary>
/// Tanks the mod tracks the contents of (<see cref="TankSpec.All"/>): water ballast with a dump
/// valve, and diesel and liquid hydrogen for the generators. One persisted quantity per contents,
/// so a tank of each kind keeps its own ordinal.
/// </summary>
internal static class TankPart
{
    public const double DumpKgPerSecond = 100.0;

    private static readonly Dictionary<string, PartQuantity> Contents = TankSpec.All
        .Select(t => t.Contents).Distinct()
        .ToDictionary(c => c, c => new PartQuantity(c, p => Find(p)?.Contents == c));

    /// <summary>The tank's spec at its part's size (PartSize): capacity and dry mass by the scale cubed.</summary>
    public static TankSpec? Find(Part? part)
    {
        if (part is null || part.IsSubPart || TankSpec.ForPart(part.Id) is not { } spec) return null;
        double s = PartSize.Of(part);
        return s == 1.0 ? spec : spec with
        {
            CapacityKg = spec.CapacityKg * s * s * s, DryMassKg = spec.DryMassKg * s * s * s,
            LengthM = spec.LengthM * s, DiameterM = spec.DiameterM * s,
        };
    }

    /// <summary>A cryotank of any size (Find scales the spec, so it is not the same record).</summary>
    public static bool IsCryo(TankSpec spec) => spec.PartId == TankSpec.CryoHydrogen.PartId;

    /// <summary>Contents aboard, kg. A tank seen for the first time is full or empty per its spec.</summary>
    public static double Kg(Part part, TankSpec spec)
    {
        PartQuantity q = Contents[spec.Contents];
        double v = q.Get(part);
        if (!double.IsNaN(v)) return v;
        v = spec.StartShare * spec.CapacityKg;
        q.Set(part, v);
        return v;
    }

    public static void SetKg(Part part, TankSpec spec, double kg) =>
        Contents[spec.Contents].Set(part, Math.Clamp(kg, 0.0, spec.CapacityKg));

    public static void Refill(Part part, TankSpec spec) => Contents[spec.Contents].Reset(part);

    /// <summary>
    /// Writes the tank and its contents into the part's inert mass, and the contents into the
    /// part's stock substance entry for KSA's resources panel (StockSubstances).
    /// </summary>
    public static bool ApplyMass(Part part, TankSpec spec)
    {
        double kg = Kg(part, spec);
        StockSubstances.Mirror(part, spec.Contents, kg, spec.CapacityKg);
        return InertMassWriter.Apply(part, spec.DryMassKg + kg, new double3(spec.LengthM, spec.DiameterM, spec.DiameterM));
    }
}

/// <summary>
/// Wings: one part per planform in <see cref="WingPlanform.All"/>, resized per axis in the editor.
/// Part Scale X stretches the chord, Y the span, Z the thickness; the wing model and the mass
/// follow the scaled planform.
/// </summary>
internal static class WingPart
{
    /// <summary>
    /// The owner's own wing panels (2026-10-05), one part each side so neither is fitted upside
    /// down. Their mesh is the owner's model (blender/source/LtakWings.blend); the lift model uses
    /// its measured planform: 21.19 m span, chord 2.00 to 0.435 m, 1.85 deg leading-edge sweep,
    /// 15% thick, 5.3 deg washout. Part axes: origin at the root's mid-chord, +X along the root
    /// chord toward the leading edge (so the part's rotation carries the incidence), +Z up off the
    /// panel; the left panel spans +Y, the right -Y.
    /// </summary>
    public const string LtakLeftId = "Airships_Prefab_LtakWingL", LtakRightId = "Airships_Prefab_LtakWingR";
    public static readonly WingShape LtakShape = new(21.187, 1.9975, 0.435, 1.85, 0.15, 5.3);

    public static bool IsLtak(Part part) => part.Id == LtakLeftId || part.Id == LtakRightId;

    /// <summary>Washout of a wing part, degrees, in its own frame.</summary>
    public static double TwistDeg(Part part) =>
        ProcWing.Is(part) ? ProcWing.Shape(part).TwistDeg : IsLtak(part) ? LtakShape.TwistDeg : 0.0;

    public static WingPlanform? Find(Part? part)
    {
        if (part is null || part.IsSubPart) return null;
        if (ProcWing.Is(part)) return ProcWing.Shape(part).Planform(ProcWing.MassKgPerM2);
        if (IsLtak(part)) return LtakShape.Planform(ProcWing.MassKgPerM2);
        return WingPlanform.ForPart(part.Id);
    }

    /// <summary>
    /// The scale the wing model applies to the planform: the part's own for a fixed planform, unit
    /// for a procedural wing, whose Scale carries its shape instead.
    /// </summary>
    public static double3 PlanformScale(Part part) => ProcWing.Is(part) ? new double3(1.0, 1.0, 1.0) : part.Scale;

    public static bool Is(Part? part) => Find(part) is not null;

    /// <summary>Scales the authored mass by area: the wing is skin and spar, not solid.</summary>
    public static bool ApplyMass(Part part, WingPlanform w)
    {
        double3 s = PlanformScale(part);
        double chordSpan = (w.RootChord + w.TipChord) / 2.0;
        return InertMassWriter.Apply(part, w.MassKg * s.X * s.Y,
            new double3(chordSpan * s.X, w.Span * s.Y, w.Thickness * w.RootChord * s.Z),
            CentreOfLiftPart(part, w));
    }

    /// <summary>Where the lift acts, in the part frame, for this instance's scale.</summary>
    public static double3 CentreOfLiftPart(Part part, WingPlanform w)
    {
        double3 s = PlanformScale(part);
        (double x, double y) = w.CentreOfLift;
        // The owner's right panel spans -Y.
        if (part.Id == LtakRightId) y = -y;
        return new double3(x * s.X, y * s.Y, 0.0);
    }
}
