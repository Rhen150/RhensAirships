namespace Airships.Sim;

/// <summary>
/// A trapezoidal wing planform and the reference quantities the wing model needs. Span runs along
/// +Y from the root at y = 0, chord along X with the leading edge toward +X, and the sweep is the
/// leading edge's. The table must match blender/wings.json, which the mesh generator reads; a test
/// checks they agree.
/// </summary>
public sealed record WingPlanform(
    string Id, string Name, double Span, double RootChord, double TipChord, double SweepDeg,
    double Thickness, double MassKg)
{
    public static readonly WingPlanform[] All =
    {
        new("Rect", "Straight Wing", 8.0, 2.0, 2.0, 0.0, 0.12, 150),
        new("Taper", "Tapered Wing", 8.0, 2.6, 1.2, 6.0, 0.12, 140),
        new("Swept", "Swept Wing", 8.0, 2.6, 1.2, 30.0, 0.10, 140),
        new("Delta", "Delta Wing", 6.0, 5.0, 0.4, 37.5, 0.08, 170),
    };

    public string PartId => "Airships_Prefab_Wing" + Id;

    /// <summary>Area, m2, at a chord scale and a span scale.</summary>
    public double Area(double chordScale = 1.0, double spanScale = 1.0) =>
        Span * spanScale * (RootChord + TipChord) / 2.0 * chordScale;

    /// <summary>
    /// Aspect ratio of the whole wing this panel is half of, (2b)^2 / 2S: a panel flies with its
    /// mirror on the other side, and that pair sets the induced drag and lift slope.
    /// </summary>
    public double AspectRatio(double chordScale = 1.0, double spanScale = 1.0)
    {
        double b = Span * spanScale;
        return 2.0 * b * b / Area(chordScale, spanScale);
    }

    public double Taper => RootChord > 0.0 ? TipChord / RootChord : 1.0;

    /// <summary>Mean aerodynamic chord, m, unscaled.</summary>
    public double MeanChord =>
        2.0 / 3.0 * RootChord * (1.0 + Taper + Taper * Taper) / (1.0 + Taper);

    /// <summary>
    /// Where the lift acts, in the part frame at scale 1: a quarter of the mean chord behind the
    /// leading edge, at the mean chord's spanwise station. Scale it per axis for a resized wing.
    /// </summary>
    public (double X, double Y) CentreOfLift
    {
        get
        {
            double y = Span / 3.0 * (1.0 + 2.0 * Taper) / (1.0 + Taper);
            double leadingEdge = RootChord / 2.0 - y * Math.Tan(SweepDeg * Math.PI / 180.0);
            return (leadingEdge - 0.25 * MeanChord, y);
        }
    }

    /// <summary>
    /// Lift slope per radian of a swept wing: Helmbold's low-aspect formula with the quarter-chord
    /// sweep folded in (the DATCOM form for subsonic flow).
    /// </summary>
    public double LiftSlope(double chordScale = 1.0, double spanScale = 1.0)
    {
        double ar = AspectRatio(chordScale, spanScale);
        double tanLe = Math.Tan(SweepDeg * Math.PI / 180.0) * chordScale / spanScale;
        double tanQc = tanLe - 0.25 * (RootChord - TipChord) * chordScale / (Span * spanScale);
        double cosQc2 = 1.0 / (1.0 + tanQc * tanQc);
        return 2.0 * Math.PI * ar / (2.0 + Math.Sqrt(4.0 + ar * ar / cosQc2));
    }

    public static WingPlanform? ForPart(string partId)
    {
        foreach (WingPlanform w in All)
            if (w.PartId == partId) return w;
        return null;
    }
}
