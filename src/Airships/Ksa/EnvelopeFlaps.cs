using System.Runtime.CompilerServices;
using Airships.Sim;
using Brutal.Numerics;
using HarmonyLib;
using KSA;

namespace Airships;

/// <summary>
/// The envelope's rudders and elevators. The four tail fins (the owner's shape) are baked into the
/// envelope mesh; their control surfaces are sub-parts (one mesh, Airships_EnvelopeFlap, hinged at
/// its origin with the span along +Y) turned about +X to 0, 90, 180 and 270 degrees. They show
/// what the forces hook actually applied: the rudder from the yaw keys, the elevators from the
/// pitch keys or the hold-pitch controller, and roll on all four at once, like ailerons. The fin physics in AirshipAero is unchanged; this is
/// the picture of it.
///
/// The envelope scales per axis, and KSA applies a parent's scale after a sub-part's rotation, so
/// a surface swung inside a stretched hull would shear. Each surface is therefore swung by the
/// angle that looks right after the stretch, and its chord rescaled to keep its length.
/// </summary>
internal static class EnvelopeFlaps
{
    /// <summary>
    /// Hinge of the surface on the +Y fin at envelope scale 1, part axes: the leading edge at its
    /// root (build_placeholders.py FIN_HINGE, from the owner's surfaces in EnvelopeFins.blend).
    /// </summary>
    private static readonly double3 Hinge = new(-9.2366, 0.6373, 0.0);

    /// <summary>How fast a surface moves, rad/s.</summary>
    private const double RateRad = 90.0 * Math.PI / 180.0;

    private sealed class Surface
    {
        public double AngleDeg = double.NaN;
        public bool Rudder;
        public double Sign;
        public double Shown;
        public long Ticks;
    }

    private static readonly ConditionalWeakTable<Part, AirshipControl.Settings> Owners = new();
    private static readonly ConditionalWeakTable<Part, Surface> Surfaces = new();

    /// <summary>Called each step by the prepare hook: which craft's controls this envelope shows.</summary>
    public static void Bind(Part envelope, AirshipControl.Settings settings)
    {
        if (!Owners.TryGetValue(envelope, out _))
            Log.Info($"envelope: {envelope.SubParts.Length} pieces (hull and four control surfaces expected)");
        Owners.AddOrUpdate(envelope, settings);
    }

    private static Surface Classify(Part piece)
    {
        if (Surfaces.TryGetValue(piece, out Surface? s)) return s;
        s = new Surface();
        string id = piece.Id;
        bool rudder = id.Contains("Rudder"), elevator = id.Contains("Elevator");
        if (rudder || elevator)
        {
            // Second of each pair sits on the opposite side (180 and 270 degrees), so the same
            // command swings it the other way about its own hinge.
            bool second = id.EndsWith("_2", StringComparison.Ordinal);
            s.Rudder = rudder;
            s.AngleDeg = (rudder ? 90.0 : 0.0) + (second ? 180.0 : 0.0);
            s.Sign = second ? -1.0 : 1.0;
        }
        Surfaces.AddOrUpdate(piece, s);
        return s;
    }

    private static void Place(Part piece, Part envelope, Surface s, AirshipControl.Settings settings)
    {
        long now = System.Diagnostics.Stopwatch.GetTimestamp();
        double dt = s.Ticks == 0 ? 0.0 : (now - s.Ticks) / (double)System.Diagnostics.Stopwatch.Frequency;
        s.Ticks = now;
        // In the surface's own frame a positive turn rolls the craft left, whichever fin it is on
        // (the four are the same surface turned about the axis), so roll right is a negative turn
        // on all four. The second of each pair turns the other way for yaw and pitch.
        double command = Math.Clamp(s.Sign * (s.Rudder ? settings.RudderShown : settings.ElevatorShown)
                                    - settings.RollShown, -1.0, 1.0);
        double target = command * AirshipAero.MaxControlDeflectionRad;
        double step = RateRad * Math.Min(dt, 0.1) * Universe.SimulationSpeed;
        s.Shown += Math.Clamp(target - s.Shown, -step, step);

        // Positive turns about the hinge (+Y in the surface's frame) lift the trailing edge on the
        // +Y fin and swing it to starboard (-Y) on the top fin: nose up and nose right.
        double theta = s.Shown;
        double3 scale = envelope.ScaleTotal;
        double chordScale = scale.X;
        double thickScale = s.AngleDeg % 180.0 == 0.0 ? scale.Z : scale.Y;
        double shown = Math.Atan(Math.Tan(theta) * chordScale / Math.Max(thickScale, 1e-6));
        double c = Math.Cos(shown), sn = Math.Sin(shown);
        double keep = chordScale / Math.Max(Math.Sqrt(chordScale * chordScale * c * c + thickScale * thickScale * sn * sn), 1e-6);

        doubleQuat rest = doubleQuat.CreateFromAxisAngle(double3.UnitX, s.AngleDeg * Math.PI / 180.0);
        // Written only when it moved: each of these setters makes KSA refill the whole craft's
        // part matrices for the next draw (see PartDrawHook), which a surface at rest need not cost.
        RotorPower.Set(piece, Hinge.Transform(rest), doubleQuat.Concatenate(doubleQuat.CreateFromAxisAngle(double3.UnitY, shown), rest));
        double3 scaleNow = new(keep, 1.0, 1.0);
        if (!piece.Scale.Equals(scaleNow)) piece.Scale = scaleNow;
    }

    private static bool _complained;

    /// <summary>
    /// Called by <see cref="PartDrawHook"/> for every part model of a part tree, before KSA brings
    /// the tree's draw batches up to date: swings the model's sub-part if it is a control surface.
    /// </summary>
    internal static void BeforeDraw(PartModelModule module)
    {
        try
        {
            Part piece = module.Parent;
            if (piece.PartParent is not { } envelope || !EnvelopePart.Is(envelope)) return;
            if (!Owners.TryGetValue(envelope, out AirshipControl.Settings? settings)) return;
            Surface s = Classify(piece);
            if (double.IsNaN(s.AngleDeg)) return;
            Place(piece, envelope, s, settings);
        }
        catch (Exception e)
        {
            if (_complained) return;
            _complained = true;
            Log.Error($"control surface draw hook failed, further errors suppressed: {e}");
        }
    }
}
