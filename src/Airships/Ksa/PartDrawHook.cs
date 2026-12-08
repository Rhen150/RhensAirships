using HarmonyLib;
using KSA;

namespace Airships;

/// <summary>
/// The one place the mod gets a look at every part model before it is drawn.
///
/// Up to KSA 2026.9 each PartModelModule queued its own draw every frame
/// (PartModelModule.UpdateRenderData), and each feature here patched that method. Since 2026.11
/// PartModelModule is a data holder and a part tree draws its models in batches kept from frame to
/// frame (PartTreeRenderData): PartTree.UpdateRenderData calls EnsureBuilt, which refills the
/// batches' part matrices only when a part's transform changed (the PositionParentAsmb,
/// Asmb2ParentAsmb and Scale setters mark the tree, Part.ResetCachedPosMatrixValues) and regroups
/// them only when the tree's membership was invalidated, then Compose, which copies every batch to
/// the viewport's instance lists. All of it runs on the main thread, once per viewport per frame;
/// EnsureBuilt does its work for the first viewport of a frame only.
///
/// So the features run here, in a prefix of PartTree.UpdateRenderData, over the same modules the
/// batches are built from, and before the batches are brought up to date:
///   - a changed transform is picked up by the rebuild that follows (control surfaces, rotors);
///   - a swapped PartModel needs RenderData.InvalidateMembership (procedural wings do that);
///   - a model hidden for a frame has no flag in the batch, see <see cref="NavLights"/>.
/// Each feature keeps its own error handling, so one failing does not stop the others.
/// </summary>
[HarmonyPatch(typeof(PartTree), nameof(PartTree.UpdateRenderData))]
internal static class PartDrawHook
{
    [HarmonyPrefix]
    private static void Prefix(PartTree __instance, int frameIndex)
    {
        NavLights.BeginTree(__instance);
        Span<PartModelModule> models = __instance.Modules.Get<PartModelModule>();
        for (int i = 0; i < models.Length; i++)
        {
            PartModelModule module = models[i];
            if (module.Parent is null) continue;
            EnvelopeFlaps.BeforeDraw(module);
            LiftPodPart.BeforeDraw(module, frameIndex);
            LiftRotorPart.BeforeDraw(module, frameIndex);
            PusherPropPart.BeforeDraw(module, frameIndex);
            ProcWing.BeforeDraw(module);
            NavLights.BeforeDraw(module);
        }
    }
}
