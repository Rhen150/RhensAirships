using KSA;

namespace Airships;

/// <summary>
/// Electric ducted fans. Each carries one of KSA's own PowerConsumer modules, so the game's
/// electrical system drains the craft's batteries and cuts the fan when they are flat. This sets
/// the consumer's draw from the throttle each frame and reads back what it was actually given.
/// Thrust points along the part's +X; the duct blows air out of -X.
/// </summary>
internal static class FanPart
{
    public readonly record struct Spec(string PartId, string Name, double DiameterM, double PowerW);

    public static readonly Spec[] Specs =
    {
        new("Airships_Prefab_FanE120", "E-120", 1.25, 120_000.0),
        new("Airships_Prefab_FanE460", "E-460", 4.66, 460_000.0),
    };

    public static Spec? Find(Part? part)
    {
        if (part is null || part.IsSubPart) return null;
        foreach (Spec s in Specs)
            if (part.Id == s.PartId) return s;
        return null;
    }

    private static PowerConsumer? Consumer(Part part)
    {
        Span<PowerConsumer> consumers = part.Modules.Get<PowerConsumer>();
        return consumers.Length > 0 ? consumers[0] : null;
    }

    /// <summary>Asks KSA's electrical system for this share of the fan's rated power.</summary>
    public static void Command(Part part, Spec spec, double throttle)
    {
        if (Consumer(part) is not { } c) return;
        float watts = (float)(spec.PowerW * Math.Clamp(throttle, 0.0, 1.0));
        c.Consumed = new Watts(watts);
        c.LightIsActive = watts > 0f;
    }

    /// <summary>The power KSA actually delivered last step, W: zero when the batteries are flat.</summary>
    public static double DeliveredW(Part part)
    {
        if (Consumer(part) is not { } c) return 0.0;
        ReadOnlySpan<PowerConsumerState> states = part.Tree.PowerConsumers.States;
        return (uint)c.StatesIdx < (uint)states.Length && states[c.StatesIdx].Active
            ? states[c.StatesIdx].Consumed.Value()
            : 0.0;
    }
}
