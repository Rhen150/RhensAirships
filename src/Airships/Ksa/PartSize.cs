using Brutal.Numerics;
using KSA;

namespace Airships;

/// <summary>
/// A part's size against its model: KSA draws a part at its Scale and scales its collider,
/// attachment points and authored mass to match (mass by the scale cubed), so a craft can be built
/// at any size from the same models. The mod's own figures follow the same way: lengths by the
/// scale, areas by its square, power, capacity and mass by its cube, and rotor speeds down by it
/// (the same tip speed). The scale is the largest axis, as KSA's (ScaleFactors(double3)).
/// Envelopes and wings scale per axis and keep their own rules.
/// </summary>
internal static class PartSize
{
    public static double Of(Part part)
    {
        double3 s = part.Scale;
        double m = Math.Max(s.X, Math.Max(s.Y, s.Z));
        return m > 0.0 ? m : 1.0;
    }

    public static double Area(Part part) { double s = Of(part); return s * s; }

    public static double Volume(Part part) { double s = Of(part); return s * s * s; }
}
