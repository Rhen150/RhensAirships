using System;
using System.Runtime.CompilerServices;
using KSA;

namespace Airships;

/// <summary>
/// Whether a craft carries any part of this mod. The physics hooks (AirshipPrepareHook) run before
/// every step of every craft in the world: a stock rocket, a spent stage, a piece of debris. For those there is
/// nothing for the mod to do, and before 2026-12-07 it still went through its whole step for each of
/// them, making some fifteen lists as it went (the game's recorder: 47 kB handed out a frame in "PrepareFrame" with one stock
/// rocket in the world). On a weak processor and with many craft about that is time taken from every frame for
/// nothing.
///
/// The answer is kept for each craft and worked out again when its number of parts changes, and every
/// <see cref="Recheck"/> askings besides, in case a part was swapped for another with the count unchanged. For
/// <see cref="Grace"/> askings after a craft has lost its last part of the mod's the answer stays yes, so the
/// hooks run through once more and clear what they had kept for it.
/// </summary>
internal static class ModCraft
{
    private const string Prefix = "Airships";
    private const int Recheck = 240, Grace = 4;

    private sealed class Seen { public PartTree? Tree; public int Count = -1, Asked, Lost; public bool Ours; }

    private static readonly ConditionalWeakTable<Vehicle, Seen> Cache = new();

    public static bool Carries(Vehicle vehicle)
    {
        Seen seen = Cache.GetOrCreateValue(vehicle);
        PartTree tree = vehicle.Parts;
        ReadOnlySpan<Part> parts = tree.Parts;
        if (!ReferenceEquals(seen.Tree, tree) || seen.Count != parts.Length || ++seen.Asked >= Recheck)
        {
            bool ours = false;
            for (int i = 0; i < parts.Length && !ours; i++) ours = parts[i].Template.Id.StartsWith(Prefix, StringComparison.Ordinal);
            if (seen.Ours && !ours) seen.Lost = Grace;
            seen.Tree = tree; seen.Count = parts.Length; seen.Asked = 0; seen.Ours = ours;
        }
        if (seen.Ours) return true;
        if (seen.Lost > 0) { seen.Lost--; return true; }
        return false;
    }
}
