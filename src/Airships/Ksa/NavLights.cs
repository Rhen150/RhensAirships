using System.Collections;
using System.Reflection;
using System.Runtime.CompilerServices;
using Brutal.Numerics;
using HarmonyLib;
using KSA;

namespace Airships;

/// <summary>
/// The anti-collision beacons flash; the navigation lights burn steady. The owner's beacon part
/// (Airships_Prefab_Beacon) carries two lens sub-parts, lit (glowing, with a KSA point light) and
/// unlit; each frame draws one of them, and the lit lens's light shines only while it is drawn.
///
/// The light is easy: KSA still queues a light's instance every frame
/// (LightModule.UpdateRenderData), so skipping that call for a frame puts the light out for it.
///
/// The lens model is not. Up to KSA 2026.9 each model queued its own draw every frame too and
/// skipping the call hid it. Since 2026.11 a part tree keeps its models in batches from frame to
/// frame (PartTreeRenderData: one batch per PartModel, holding each part's matrix in the
/// vehicle's frame) and copies every slot of every batch to the viewport each frame; there is no
/// visibility flag and no public way to a slot. So a hidden lens is drawn collapsed to a point:
/// right after KSA brings a tree's batches up to date (a postfix on PartTreeRenderData.EnsureBuilt)
/// the hidden lens's slot matrix has its rotation and scale zeroed, which leaves triangles of no
/// area where the lens is, so nothing is drawn and no shadow cast. KSA refills a matrix only when a
/// transform in the tree changed, so a lens coming back asks for that
/// (PartTreeRenderData.InvalidateTransforms); the part itself is never touched, so nothing of this
/// reaches a save, the lens's light or its picking. The batches are private to KSA and are reached
/// by reflection: if a game update renames them the lenses stop hiding (both lenses of a beacon
/// show at once; the lights still flash) and the log says so once.
///
/// The flash runs on real time, not game time, so it looks the same at any time warp: one
/// <see cref="FlashOnS"/> flash every <see cref="FlashPeriodS"/> (about 50 a minute, inside the 40
/// to 100 aviation anti-collision lights use).
/// </summary>
internal static class NavLights
{
    public const string BeaconLensId = "Airships_Beacon_Lens_1", BeaconLensOffId = "Airships_Beacon_LensOff_1",
        FloodLensId = "Airships_LandingGear_FloodLens_1";

    /// <summary>
    /// The gear floodlights burn while their gear is down, like landing lights, and the craft's
    /// lights are on: KSA's own lights key (U, InputAction.ToggleLights, Vehicle.LightsOn), the
    /// owner's call.
    /// </summary>
    private static bool FloodOn(Part lens) => lens.PartParent is { } gear && LandingGear.IsDown(gear) && LandingGear.LightsOn(gear);
    private const double FlashPeriodS = 1.2, FlashOnS = 0.15;
    private static readonly System.Diagnostics.Stopwatch Clock = System.Diagnostics.Stopwatch.StartNew();

    public static bool FlashOn => Clock.Elapsed.TotalSeconds % FlashPeriodS < FlashOnS;

    /// <summary>Whether a lens was hidden the last time its tree was drawn, to know when it comes back.</summary>
    private static readonly ConditionalWeakTable<Part, StrongBox<bool>> WasHidden = new();

    /// <summary>The lenses of the tree being drawn that are hidden this frame, and whose batches they are in.</summary>
    private static readonly List<(PartModel Model, Part Lens)> Hide = new();
    private static PartTreeRenderData? _hideIn;
    private static bool _complained;

    /// <summary>Called by <see cref="PartDrawHook"/> as a part tree starts its draw.</summary>
    internal static void BeginTree(PartTree tree)
    {
        Hide.Clear();
        _hideIn = tree.RenderData;
    }

    /// <summary>
    /// Called by <see cref="PartDrawHook"/> for every part model of the tree, before KSA brings the
    /// tree's draw batches up to date: notes a lens that is to be hidden this frame.
    /// </summary>
    internal static void BeforeDraw(PartModelModule module)
    {
        try
        {
            Part lens = module.Parent;
            string id = lens.Id;
            bool show;
            if (id == BeaconLensId) show = FlashOn;
            else if (id == BeaconLensOffId) show = !FlashOn;
            else if (id == FloodLensId) show = FloodOn(lens);
            else return;
            if (_complained) show = true;

            StrongBox<bool> was = WasHidden.GetValue(lens, _ => new StrongBox<bool>(false));
            if (show)
            {
                // Its slot still holds the collapsed matrix: have KSA write the real one again.
                if (was.Value) _hideIn?.InvalidateTransforms();
                was.Value = false;
                return;
            }
            was.Value = true;
            Hide.Add((module.PartModel, lens));
        }
        catch (Exception e)
        {
            Complain(e);
        }
    }

    private static void Complain(Exception e)
    {
        if (_complained) return;
        _complained = true;
        Log.Error($"lens draw hook failed, lenses no longer hide, further errors suppressed: {e}");
    }

    /// <summary>
    /// KSA's private batches (PartTreeRenderData._batches, a list of its private Batch class, found
    /// through _batchIndexByModel), as of build 2026.11.16.5901.
    /// </summary>
    private static class Batches
    {
        private static readonly Type? BatchType = typeof(PartTreeRenderData).GetNestedType("Batch", BindingFlags.NonPublic);
        private static readonly FieldInfo? List = AccessTools.Field(typeof(PartTreeRenderData), "_batches");
        private static readonly FieldInfo? IndexByModel = AccessTools.Field(typeof(PartTreeRenderData), "_batchIndexByModel");
        private static readonly FieldInfo? Parts = BatchType is null ? null : AccessTools.Field(BatchType, "Parts");
        private static readonly FieldInfo? Matrices = BatchType is null ? null : AccessTools.Field(BatchType, "Matrices");
        private static readonly FieldInfo? Count = BatchType is null ? null : AccessTools.Field(BatchType, "Count");

        /// <summary>Collapses the lens's slot in the model's batch; false if the lens has no slot there.</summary>
        public static bool Collapse(PartTreeRenderData data, PartModel model, Part lens)
        {
            if (List is null || IndexByModel is null || Parts is null || Matrices is null || Count is null)
                throw new MissingFieldException("PartTreeRenderData's batches are not where build 2026.11.16.5901 had them");
            var index = (Dictionary<PartModel, int>)IndexByModel.GetValue(data)!;
            if (!index.TryGetValue(model, out int b)) return false;
            object batch = ((IList)List.GetValue(data)!)[b]!;
            var parts = (Part[])Parts.GetValue(batch)!;
            var matrices = (float4x4[])Matrices.GetValue(batch)!;
            int count = (int)Count.GetValue(batch)!;
            for (int i = 0; i < count; i++)
            {
                if (parts[i] != lens) continue;
                // Keep where it is (the fourth row), so its bounds stay on the craft; no rotation
                // or scale, so every vertex lands on that one point.
                float4x4 m = matrices[i];
                matrices[i] = new float4x4(0f, 0f, 0f, 0f, 0f, 0f, 0f, 0f, 0f, 0f, 0f, 0f, m.M41, m.M42, m.M43, m.M44);
                return true;
            }
            return false;
        }
    }

    /// <summary>
    /// Runs right after KSA has brought a tree's batches up to date and before it copies them to the
    /// viewport (PartTree.UpdateRenderData calls EnsureBuilt, then Compose), on the main thread.
    /// EnsureBuilt only does its work once a frame, but a collapsed slot stays collapsed until KSA
    /// refills it, so doing this again for a second viewport changes nothing.
    /// </summary>
    [HarmonyPatch(typeof(PartTreeRenderData), nameof(PartTreeRenderData.EnsureBuilt))]
    private static class BuiltHook
    {
        [HarmonyPostfix]
        private static void Postfix(PartTreeRenderData __instance)
        {
            if (Hide.Count == 0 || _complained || !ReferenceEquals(__instance, _hideIn)) return;
            try
            {
                foreach ((PartModel model, Part lens) in Hide) Batches.Collapse(__instance, model, lens);
            }
            catch (Exception e)
            {
                Complain(e);
                // Whatever is collapsed now would stay so: have KSA write every matrix again.
                __instance.InvalidateTransforms();
            }
            Hide.Clear();
        }
    }

    [HarmonyPatch(typeof(LightModule), nameof(LightModule.UpdateRenderData))]
    private static class LightHook
    {
        [HarmonyPrefix]
        private static bool Prefix(LightModule __instance) =>
            __instance.Parent.Id == BeaconLensId ? FlashOn
            : __instance.Parent.Id == FloodLensId ? FloodOn(__instance.Parent)
            : true;
    }
}
