using BepuPhysics.Collidables;
using Brutal.Numerics;
using HarmonyLib;
using KSA;

namespace Airships;

/// <summary>
/// Per-axis scaling for envelopes and wings. KSA renders a part with its full double3 Scale but
/// scales everything physical by the LARGEST axis (ScaleFactors(double3)), so a stretched envelope
/// or a long-span wing would get a collider and connectors far too big. These prefixes take over
/// for those parts only; every other part goes through KSA untouched.
/// </summary>
internal static class ScaleHooks
{
    private static readonly AccessTools.FieldRef<ColliderModule, ColliderTemplate> ColliderTemplateRef =
        AccessTools.FieldRefAccess<ColliderModule, ColliderTemplate>("_template");

    private static readonly AccessTools.FieldRef<ColliderModule, double> ColliderScaleRef =
        AccessTools.FieldRefAccess<ColliderModule, double>("_scale");

    private static readonly AccessTools.FieldRef<Part.Connector, Part.Connector.TemplateBase> ConnectorTemplateRef =
        AccessTools.FieldRefAccess<Part.Connector, Part.Connector.TemplateBase>("_template");

    private static readonly System.Reflection.MethodInfo ReleaseOwnedShape =
        AccessTools.Method(typeof(ColliderModule), "ReleaseOwnedShape");

    private static double3 PerAxis(double3 v, double3 s) => new(v.X * s.X, v.Y * s.Y, v.Z * s.Z);

    private static bool ScalesPerAxis(Part? part) => EnvelopePart.Is(part) || WingPart.Is(part);

    [HarmonyPatch(typeof(ColliderModule), nameof(ColliderModule.SetScale))]
    private static class ColliderSetScale
    {
        [HarmonyPrefix]
        private static bool Prefix(ColliderModule __instance)
        {
            Part part = __instance.Parent;
            if (!ScalesPerAxis(part)) return true;
            ColliderTemplate template = ColliderTemplateRef(__instance);
            if (template is BoxColliderTemplate box) return Box(__instance, part, box);
            if (template is not CapsuleColliderTemplate capsule) return true;

            try
            {
                double3 s = part.Scale;
                // The capsule is authored along collider Y, turned onto part X: its radius follows
                // the part's Y/Z scale and its overall length the part's X scale.
                double radius = (double)capsule.Radius * Math.Max(s.Y, s.Z);
                double overall = ((double)capsule.LengthY + 2.0 * (double)capsule.Radius) * s.X;
                double segment = Math.Max(0.0, overall - 2.0 * radius);

                __instance.PositionPartAsmb = PerAxis(capsule.ComputeAuthoredLocationPartAsmb(), s);
                ReleaseOwnedShape.Invoke(__instance, null);
                using (ShapesUnlock unlock = ConstraintSim.UnlockShapesBlocking())
                {
                    Capsule shape = new((float)radius, (float)segment);
                    __instance.Handle = unlock.Shapes.Add(in shape);
                }
                ColliderScaleRef(__instance) = Math.Max(s.X, Math.Max(s.Y, s.Z));
                __instance.NeedsColliderUpdate = true;
                return false;
            }
            catch (Exception e)
            {
                Log.Error($"envelope collider rescale failed, using KSA's: {e}");
                return true;
            }
        }

        /// <summary>A box authored axis-aligned in the part frame stretches by each axis's own scale.</summary>
        private static bool Box(ColliderModule module, Part part, BoxColliderTemplate box)
        {
            try
            {
                double3 s = part.Scale;
                double3 centre = PerAxis(box.ComputeAuthoredLocationPartAsmb(), s);
                double3 size = new((double)box.LengthX * s.X, (double)box.LengthY * s.Y, (double)box.LengthZ * s.Z);
                if (ProcWing.Is(part))
                {
                    // The scale carries the shape, not a size: box the planform itself.
                    var (mn, mx) = ProcWing.Shape(part).Bounds;
                    centre = new double3((mn.X + mx.X) / 2, (mn.Y + mx.Y) / 2, 0.0);
                    size = new double3(mx.X - mn.X, mx.Y - mn.Y, Math.Max(0.05, mx.Z - mn.Z));
                }
                module.PositionPartAsmb = centre;
                ReleaseOwnedShape.Invoke(module, null);
                using (ShapesUnlock unlock = ConstraintSim.UnlockShapesBlocking())
                {
                    BepuPhysics.Collidables.Box shape = new((float)size.X, (float)size.Y, (float)size.Z);
                    module.Handle = unlock.Shapes.Add(in shape);
                }
                ColliderScaleRef(module) = Math.Max(s.X, Math.Max(s.Y, s.Z));
                module.NeedsColliderUpdate = true;
                return false;
            }
            catch (Exception e)
            {
                Log.Error($"box collider rescale failed, using KSA's: {e}");
                return true;
            }
        }
    }

    [HarmonyPatch(typeof(Part.Connector), nameof(Part.Connector.SetScale))]
    private static class ConnectorSetScale
    {
        [HarmonyPrefix]
        private static bool Prefix(Part.Connector __instance)
        {
            Part part = __instance.Parent;
            if (!ScalesPerAxis(part)) return true;
            Part.Connector.TemplateBase template = ConnectorTemplateRef(__instance);
            __instance.PositionParentAsmb = PerAxis(template.Transform.PositionValue, part.Scale);
            return false;
        }
    }

    [HarmonyPatch(typeof(Part), nameof(Part.RefreshScale))]
    private static class PartRefreshScale
    {
        [HarmonyPostfix]
        private static void Postfix(Part __instance)
        {
            // RefreshScale has just let InertMass recompute from the template; take it back.
            if (EnvelopePart.Is(__instance))
            {
                InertMassWriter.MarkStale(__instance);
                EnvelopePart.ApplyMass(__instance, 0.0);
            }
            else if (WingPart.Find(__instance) is { } wing)
            {
                InertMassWriter.MarkStale(__instance);
                WingPart.ApplyMass(__instance, wing);
            }
        }
    }
}
