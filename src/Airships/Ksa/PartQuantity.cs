using System.Runtime.CompilerServices;
using BepuUtilities;
using Brutal.Numerics;
using KSA;

namespace Airships;

/// <summary>
/// One persisted quantity on a part instance (an envelope's helium, a tank's water). Unset until
/// the part first belongs to a named vehicle; then loaded from <see cref="PartStore"/> or seeded by
/// the caller, and written back on every change.
/// </summary>
internal sealed class PartQuantity
{
    private readonly string _name;
    private readonly Func<Part, bool> _isKind;
    private readonly ConditionalWeakTable<Part, Slot> _slots = new();

    private sealed class Slot
    {
        public double Value = double.NaN;
        public string? Key;
    }

    public PartQuantity(string name, Func<Part, bool> isKind)
    {
        _name = name;
        _isKind = isKind;
    }

    /// <summary>The value, or NaN while unset.</summary>
    public double Get(Part part) => Bound(part).Value;

    public void Set(Part part, double value)
    {
        Slot slot = Bound(part);
        slot.Value = value;
        if (slot.Key is not null) PartStore.Set(slot.Key, value);
    }

    /// <summary>Drops the cached value so the next read starts fresh, after the store was cleared.</summary>
    public void Reset(Part part)
    {
        if (_slots.TryGetValue(part, out Slot? slot))
        {
            slot.Value = double.NaN;
            slot.Key = null;
        }
    }

    private Slot Bound(Part part)
    {
        Slot slot = _slots.GetOrCreateValue(part);
        if (slot.Key is not null) return slot;
        string? id = part.Tree?.OwningVehicle?.Id;
        if (string.IsNullOrEmpty(id)) return slot;

        int ordinal = 0;
        ReadOnlySpan<Part> parts = part.Tree!.Parts;
        for (int i = 0; i < parts.Length && parts[i] != part; i++)
            if (_isKind(parts[i])) ordinal++;
        slot.Key = PartStore.Key(id, _name, ordinal);
        if (PartStore.TryGet(slot.Key, out double saved)) slot.Value = saved;
        return slot;
    }
}

/// <summary>
/// Writes a part's inert mass, with solid-ellipsoid inertia over the given extents, when it changed.
/// KSA rescales inert mass from the template on every rescale; callers re-assert it afterwards.
/// </summary>
internal static class InertMassWriter
{
    private sealed class Applied
    {
        public float MassKg = float.NaN;
        public double3 Extents;
        public double3 Centre;
    }

    private static readonly ConditionalWeakTable<Part, Applied> Last = new();

    /// <returns>True when the mass changed and the tree's static mass needs refreshing.</returns>
    /// <param name="centrePart">Where the mass sits in the part frame; the origin when omitted.</param>
    public static bool Apply(Part part, double massKg, double3 extents, double3 centrePart = default)
    {
        Applied a = Last.GetOrCreateValue(part);
        float mass = (float)massKg;
        bool sameShape = extents.X == a.Extents.X && extents.Y == a.Extents.Y && extents.Z == a.Extents.Z
                         && centrePart.X == a.Centre.X && centrePart.Y == a.Centre.Y && centrePart.Z == a.Centre.Z;
        if (sameShape && Math.Abs(mass - a.MassKg) < 0.05f) return false;

        var (ixx, iyy, izz) = Sim.EnvelopeMath.Inertia(mass, extents.X, extents.Y, extents.Z);
        var props = new OffsetMassProperties
        {
            Offset = float3.Pack(centrePart),
            Props = new MassProperties
            {
                Mass = mass,
                Inertia = new Symmetric3x3 { XX = (float)ixx, YY = (float)iyy, ZZ = (float)izz },
            },
        };
        part.SetInertMassPropertiesAsmb(in props);
        a.MassKg = mass;
        a.Extents = extents;
        a.Centre = centrePart;
        return true;
    }

    public static void MarkStale(Part part) => Last.GetOrCreateValue(part).MassKg = float.NaN;
}
