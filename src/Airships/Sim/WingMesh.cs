namespace Airships.Sim;

/// <summary>
/// The shape of a procedural wing panel, and the triangle mesh for it. A trapezoid: span along +Y
/// from the root at y = 0, chord along X with the leading edge toward +X and the root chord centred
/// on the origin, a NACA 00xx section lofted from root to tip.
/// </summary>
/// <param name="TwistDeg">Washout: the tip set this many degrees nose-down from the root, about its quarter chord, linear between.</param>
public readonly record struct WingShape(double Span, double RootChord, double TipChord, double SweepDeg, double Thickness, double TwistDeg = 0.0)
{
    public const double MinTwistDeg = -15.0, MaxTwistDeg = 15.0;

    public static readonly WingShape Default = new(8.0, 2.5, 1.2, 10.0, 0.12);

    public const double MinSpan = 1.0, MaxSpan = 60.0;
    public const double MinChord = 0.2, MaxChord = 30.0;
    public const double MinSweepDeg = -30.0, MaxSweepDeg = 70.0;
    public const double MinThickness = 0.06, MaxThickness = 0.24;

    public WingShape Clamped() => new(
        Math.Clamp(Span, MinSpan, MaxSpan),
        Math.Clamp(RootChord, MinChord, MaxChord),
        Math.Clamp(TipChord, MinChord, Math.Min(MaxChord, RootChord)),
        Math.Clamp(SweepDeg, MinSweepDeg, MaxSweepDeg),
        Math.Clamp(Thickness, MinThickness, MaxThickness),
        Math.Clamp(TwistDeg, MinTwistDeg, MaxTwistDeg));

    /// <summary>The same shape in the reference terms the wing model uses.</summary>
    public WingPlanform Planform(double massKgPerM2) => new(
        "Proc", "Procedural Wing", Span, RootChord, TipChord, SweepDeg, Thickness,
        massKgPerM2 * Span * (RootChord + TipChord) / 2.0);

    /// <summary>Axis-aligned bounds in the part frame: (min, max).</summary>
    public ((double X, double Y, double Z) Min, (double X, double Y, double Z) Max) Bounds
    {
        get
        {
            double tanLe = Math.Tan(SweepDeg * Math.PI / 180.0);
            double tipLe = RootChord / 2.0 - Span * tanLe;
            double tipTe = tipLe - TipChord;
            double halfT = WingMesh.MaxHalfThickness(Thickness) * RootChord;
            return ((Math.Min(-RootChord / 2.0, tipTe), 0.0, -halfT), (Math.Max(RootChord / 2.0, tipLe), Span, halfT));
        }
    }
}

/// <summary>
/// Packs a <see cref="WingShape"/> into a part's Scale, the only per-part numbers a KSA craft file
/// keeps. Each axis stays within 1% of 1, so the part renders at its true size; the values ride in
/// the fraction. XML writes doubles round-trip, so nothing is lost: one axis holds two integers in
/// units of 1e-12 (millimetres and tenths of a degree or permille).
/// </summary>
public static class WingShapeCodec
{
    private const double Unit = 1e-12;
    private const long Split = 100_000;

    public static (double X, double Y, double Z) Encode(WingShape s)
    {
        WingShape c = s.Clamped();
        long span = (long)Math.Round(c.Span * 1000.0);
        long root = (long)Math.Round(c.RootChord * 1000.0);
        long tip = (long)Math.Round(c.TipChord * 1000.0);
        long sweep = (long)Math.Round((c.SweepDeg - WingShape.MinSweepDeg) * 10.0);
        long thick = (long)Math.Round(c.Thickness * 1000.0);
        long twist = (long)Math.Round((c.TwistDeg - WingShape.MinTwistDeg) * 10.0);
        return (1.0 + (span * Split + root) * Unit, 1.0 + (tip * Split + sweep) * Unit, 1.0 + (thick * Split + twist) * Unit);
    }

    /// <summary>The shape a scale carries, or the default for an untouched part at scale 1.</summary>
    public static WingShape Decode(double x, double y, double z)
    {
        long kx = (long)Math.Round((x - 1.0) / Unit);
        long ky = (long)Math.Round((y - 1.0) / Unit);
        long kz = (long)Math.Round((z - 1.0) / Unit);
        if (kx <= 0 || ky <= 0 || kz <= 0) return WingShape.Default;
        // Wings saved before twist carry the thickness alone (always under Split).
        (double thick, double twist) = kz < Split ? (kz / 1000.0, 0.0) : (kz / Split / 1000.0, kz % Split / 10.0 + WingShape.MinTwistDeg);
        return new WingShape(
            kx / Split / 1000.0, kx % Split / 1000.0,
            ky / Split / 1000.0, ky % Split / 10.0 + WingShape.MinSweepDeg,
            thick, twist).Clamped();
    }
}

/// <summary>Triangle mesh for a <see cref="WingShape"/>, in arrays a renderer can copy straight out.</summary>
public sealed class WingMesh
{
    public const int SectionPoints = 24;

    /// <summary>Vertices: two side rings and two caps of <see cref="RingSize"/> each.</summary>
    public static int RingSize => 2 * SectionPoints;
    public static int VertexCount => 4 * RingSize;

    /// <summary>Indices, both windings, so the panel shows whichever way the renderer culls.</summary>
    public static int IndexCount => 2 * (RingSize * 6 + 2 * (RingSize - 2) * 3);

    public readonly float[] Positions = new float[VertexCount * 3];
    public readonly float[] Normals = new float[VertexCount * 3];
    public readonly float[] Uvs = new float[VertexCount * 2];
    public readonly int[] Indices = new int[IndexCount];

    /// <summary>Half-thickness over chord at a chord fraction, NACA four-digit, closed trailing edge.</summary>
    public static double HalfThickness(double x, double t) =>
        5.0 * t * (0.2969 * Math.Sqrt(x) - 0.1260 * x - 0.3516 * x * x + 0.2843 * x * x * x - 0.1036 * x * x * x * x);

    public static double MaxHalfThickness(double t) => HalfThickness(0.3, t);

    /// <summary>
    /// Builds the mesh. Positions are divided by <paramref name="scale"/> per axis, because the part
    /// renders with its Scale applied and the codec keeps that a hair off 1.
    /// </summary>
    public static WingMesh Build(WingShape shape, (double X, double Y, double Z) scale)
    {
        var m = new WingMesh();
        WingShape s = shape.Clamped();
        double tanLe = Math.Tan(s.SweepDeg * Math.PI / 180.0);
        double[] xs = new double[SectionPoints + 1];
        for (int i = 0; i <= SectionPoints; i++) xs[i] = (1.0 - Math.Cos(Math.PI * i / SectionPoints)) / 2.0;

        // One ring: upper surface leading edge to trailing edge, then the lower surface back.
        (double X, double Z)[] Ring(double chord, double le)
        {
            var ring = new (double, double)[RingSize];
            for (int i = 0; i <= SectionPoints; i++)
                ring[i] = (le - xs[i] * chord, HalfThickness(xs[i], s.Thickness) * chord);
            for (int i = 1; i < SectionPoints; i++)
                ring[SectionPoints + i] = (le - xs[SectionPoints - i] * chord, -HalfThickness(xs[SectionPoints - i], s.Thickness) * chord);
            return ring;
        }

        var root = Ring(s.RootChord, s.RootChord / 2.0);
        var tip = Ring(s.TipChord, s.RootChord / 2.0 - s.Span * tanLe);
        if (s.TwistDeg != 0.0)
        {
            // Washout: the tip turned nose-down about its quarter chord.
            double th = s.TwistDeg * Math.PI / 180.0, c = Math.Cos(th), sn = Math.Sin(th);
            double xq = s.RootChord / 2.0 - s.Span * tanLe - 0.25 * s.TipChord;
            for (int i = 0; i < tip.Length; i++)
            {
                double dx = tip[i].X - xq, dz = tip[i].Z;
                tip[i] = (xq + dx * c + dz * sn, -dx * sn + dz * c);
            }
        }
        int n = RingSize;

        void Put(int v, double x, double y, double z, double nx, double ny, double nz)
        {
            m.Positions[3 * v] = (float)(x / scale.X);
            m.Positions[3 * v + 1] = (float)(y / scale.Y);
            m.Positions[3 * v + 2] = (float)(z / scale.Z);
            double len = Math.Sqrt(nx * nx + ny * ny + nz * nz);
            if (len < 1e-12) { nx = 0; ny = 0; nz = 1; len = 1; }
            m.Normals[3 * v] = (float)(nx / len);
            m.Normals[3 * v + 1] = (float)(ny / len);
            m.Normals[3 * v + 2] = (float)(nz / len);
            m.Uvs[2 * v] = (float)(x / s.RootChord + 0.5);
            m.Uvs[2 * v + 1] = (float)(y / s.Span);
        }

        // Sides: a smooth normal per ring point, from the section's tangent and the spanwise edge.
        for (int j = 0; j < n; j++)
        {
            var prev = root[(j - 1 + n) % n];
            var next = root[(j + 1) % n];
            double tx = next.X - prev.X, tz = next.Z - prev.Z;
            double ex = tip[j].X - root[j].X, ey = s.Span, ez = tip[j].Z - root[j].Z;
            // Section normal (tz, -tx) points outward for this ring order; tilt it by the edge.
            double nx = tz, nz = -tx;
            double ny = -(nx * ex + nz * ez) / ey;
            Put(j, root[j].X, 0.0, root[j].Z, nx, ny, nz);
            Put(n + j, tip[j].X, s.Span, tip[j].Z, nx, ny, nz);
        }
        // Caps: flat, their own vertices so the edge stays sharp.
        for (int j = 0; j < n; j++)
        {
            Put(2 * n + j, root[j].X, 0.0, root[j].Z, 0, -1, 0);
            Put(3 * n + j, tip[j].X, s.Span, tip[j].Z, 0, 1, 0);
        }

        int k = 0;
        void Tri(int a, int b, int c)
        {
            m.Indices[k++] = a; m.Indices[k++] = b; m.Indices[k++] = c;
            m.Indices[k++] = a; m.Indices[k++] = c; m.Indices[k++] = b;
        }
        for (int j = 0; j < n; j++)
        {
            int jn = (j + 1) % n;
            Tri(j, n + j, n + jn);
            Tri(j, n + jn, jn);
        }
        for (int j = 1; j < n - 1; j++)
        {
            Tri(2 * n, 2 * n + j + 1, 2 * n + j);
            Tri(3 * n, 3 * n + j, 3 * n + j + 1);
        }
        return m;
    }
}
