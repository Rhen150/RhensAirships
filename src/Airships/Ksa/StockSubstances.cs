using System.Runtime.CompilerServices;
using KSA;

namespace Airships;

/// <summary>
/// Puts the mod's tank and envelope contents into KSA's own substance system, so they show in the
/// stock resources panel under KSA's names and colours (the owner's call, 2026-10-06): each
/// quantity gets a stock <see cref="Mole"/> of the matching substance phase on its part, and its
/// mass is written into the mole every physics step.
///
/// The mod's <see cref="PartQuantity"/> stays the record. The moles carry no weight of their own:
/// KSA counts mole mass only through tank modules (<c>ISubstanceStore</c>), and these parts have
/// none, so the contents' weight still comes from <see cref="InertMassWriter"/> and is not counted
/// twice. The moles are not saved either (only stock tanks save theirs); they are attached again
/// after a load, and after anything that rebuilds the part tree, from the persisted quantity.
///
/// Gas moles (helium and lift hydrogen in the envelopes) have no container volume: KSA does not
/// store gas, so its panel shows their mass beside an empty bar.
/// </summary>
internal static class StockSubstances
{
    /// <summary>The mod's quantity names and the stock substance phase each one is.</summary>
    private static readonly Dictionary<string, string> PhaseIds = new()
    {
        ["water"] = "H2O(l)",
        ["diesel"] = "Diesel(l)",     // the mod's own substance, AirshipsGameData.xml
        ["hydrogen"] = "H2(l)",
        ["gas"] = "He(g)",
        ["liftH2"] = "H2(g)",
    };

    private static readonly Dictionary<string, SubstancePhase?> Phases = new();
    private static readonly HashSet<string> Missing = new();
    private static readonly ConditionalWeakTable<Part, Dictionary<string, Mole>> Attached = new();

    /// <summary>
    /// Sets the stock mole for this quantity on this part to kg, attaching it first if the part
    /// does not carry it. capacityKg sizes a liquid's container (for the panel's bar).
    /// </summary>
    public static void Mirror(Part part, string quantity, double kg, double capacityKg = 0.0)
    {
        if (double.IsNaN(kg) || part.Tree is not { } tree) return;
        if (Phase(quantity) is not { } phase) return;

        Dictionary<string, Mole> moles = Attached.GetOrCreateValue(part);
        if (!moles.TryGetValue(quantity, out Mole? mole) || !Carries(part, mole))
        {
            float volume = phase is Liquid liquid ? liquid.ComputeVolume((float)Math.Max(capacityKg, kg)) : 0f;
            mole = new Mole(phase, 1f, volume) { Parent = part };
            mole.AddNewTo(part);
            moles[quantity] = mole;
        }
        var refs = tree.Moles.GetModuleAndAllMutableStatesForInitialization(mole);
        refs.State.Mass = (float)Math.Max(0.0, kg);
    }

    private static bool Carries(Part part, Mole mole)
    {
        if (part.Tree is null) return false;
        foreach (Mole m in part.Modules.Get<Mole>())
            if (ReferenceEquals(m, mole)) return true;
        return false;
    }

    private static SubstancePhase? Phase(string quantity)
    {
        if (Phases.TryGetValue(quantity, out SubstancePhase? phase)) return phase;
        if (!PhaseIds.TryGetValue(quantity, out string? id)) return Phases[quantity] = null;
        phase = SubstanceLibrary.TryGetSubstancePhase(KeyHash.Make(id.AsSpan()));
        if (phase is null && Missing.Add(id)) Log.Warn($"StockSubstances: no substance phase {id}; {quantity} stays off the resources panel");
        return Phases[quantity] = phase;
    }
}
