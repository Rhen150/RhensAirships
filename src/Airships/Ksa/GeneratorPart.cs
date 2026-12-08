using System.Collections.Concurrent;
using Airships.Sim;
using HarmonyLib;
using KSA;

namespace Airships;

/// <summary>
/// Generators: a diesel genset and a PEM fuel cell (<see cref="GeneratorSpec"/>). KSA's own
/// Generator module only runs as an alternator on a rocket engine, so the mod produces the power
/// itself, through the same PowerManager KSA's modules use, inside KSA's electrical update on the
/// worker thread. The joules actually stored come back to the main thread, which burns the fuel
/// for them and keeps the water.
/// </summary>
internal static class GeneratorPart
{
    /// <summary>One generator's order for this frame, read by the worker.</summary>
    public sealed class Order
    {
        public required PowerManager Power;
        public double Watts;
    }

    private static readonly System.Runtime.CompilerServices.ConditionalWeakTable<Part, Order> Orders = new();

    /// <summary>Joules each generator stored since the main thread last looked, by its order.</summary>
    private static readonly ConcurrentDictionary<Order, double> Produced = new();

    public static GeneratorSpec? Find(Part? part) =>
        part is null || part.IsSubPart ? null : GeneratorSpec.ForPart(part.Id);

    public static Order OrderFor(Part part) => Orders.GetValue(part, p => new Order { Power = new PowerManager(p) });

    /// <summary>Takes the joules stored since the last call.</summary>
    public static double TakeProduced(Order order) =>
        Produced.TryRemove(order, out double j) ? j : 0.0;

    [HarmonyPatch(typeof(PowerConsumer), nameof(PowerConsumer.UpdateModules))]
    private static class ElectricalHook
    {
        private static bool _complained;

        [HarmonyPostfix]
        private static void Postfix(in ModuleUpdateContext context)
        {
            try
            {
                if (AirshipForcesHook.ShapeFor(context.States.Props.TotalVolume) is not { Generators.Length: > 0 } shape) return;
                if (!ModuleStateful<Battery, BatteryState, EmptyStruct, EmptyStruct>.TryGetOrCreateFrom(context.Updaters, out var batteries)) return;
                double dt = context.Step.DeltaTime;
                foreach (Order o in shape.Generators)
                {
                    if (o.Watts <= 0.0) continue;
                    o.Power.Produce(batteries.GetNewStates(), new Joules((float)(o.Watts * dt)), out Joules stored);
                    double j = stored.Value();
                    if (j > 0.0) Produced.AddOrUpdate(o, j, (_, old) => old + j);
                }
            }
            catch (Exception e)
            {
                if (_complained) return;
                _complained = true;
                Log.Error($"generator hook failed, further errors suppressed: {e}");
            }
        }
    }
}
