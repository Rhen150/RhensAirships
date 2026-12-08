using Airships.Sim;
using Brutal.Numerics;
using Brutal.Render.Mesh;
using RenderCore;
using HarmonyLib;
using KSA;

namespace Airships;

/// <summary>
/// Procedural wings: every instance of the WingProc part gets its own mesh, built from the shape
/// its Scale carries (see <see cref="WingShapeCodec"/>).
///
/// KSA keeps every part mesh in one vertex buffer sized at load, so new geometry cannot be added
/// later. The atlas therefore ships <see cref="SlotCount"/> spare "slot" meshes with room to
/// spare; a wing borrows one, its vertices and indices are rewritten in place (CPU copy and GPU
/// upload through the mesh's own Bind), and the wing's subpart is pointed at a PartModel for that
/// slot. Picking and bounds read the same mesh, so the editor sees the true shape. A slot not drawn
/// for a while goes back to the pool. See docs/PHYSICS.md, "Procedural wings".
/// </summary>
internal static class ProcWing
{
    public const string PartId = "Airships_Prefab_WingProc";
    public const int SlotCount = 32;

    /// <summary>Skin, ribs and spar per m2 of planform.</summary>
    public const double MassKgPerM2 = 9.0;

    /// <summary>Frames a slot may go undrawn before another wing can take it.</summary>
    private const int ReclaimFrames = 240;

    private sealed class Slot
    {
        public required int Index;
        public required MeshReference Mesh;
        public PartModel? Model;
        public WeakReference<Part>? Owner;
        public WingShape Uploaded;
        public double3 UploadedScale;
        public bool Ready;
        public long LastSeen = long.MinValue;
    }

    private static readonly System.Runtime.CompilerServices.ConditionalWeakTable<PartModelModule, PartModel> Stock = new();

    private static Slot[]? _slots;
    private static bool _failed;
    private static long _frame;
    private static readonly Queue<(Slot Slot, WingShape Shape, double3 Scale)> Pending = new();

    public static bool Is(Part? part) => part is not null && !part.IsSubPart && part.Id == PartId;

    public static WingShape Shape(Part part) => WingShapeCodec.Decode(part.Scale.X, part.Scale.Y, part.Scale.Z);

    public static void SetShape(Part part, WingShape shape)
    {
        var (x, y, z) = WingShapeCodec.Encode(shape);
        part.Scale = new double3(x, y, z);
    }

    private static Slot[]? Slots()
    {
        if (_slots is not null || _failed) return _slots;
        try
        {
            var slots = new Slot[SlotCount];
            for (int k = 0; k < SlotCount; k++)
                slots[k] = new Slot { Index = k, Mesh = ModLibrary.Get<MeshReference>($"Airships_WingSlot_{k:00}") };
            _slots = slots;
            Log.Info($"procedural wings: {SlotCount} mesh slots of {slots[0].Mesh.HostMesh.GetVertexSpan<float3>(MeshAttribute.Position).Length} vertices");
        }
        catch (Exception e)
        {
            _failed = true;
            Log.Error($"procedural wings unavailable, wings keep their stock mesh: {e}");
        }
        return _slots;
    }

    /// <summary>
    /// Called as a wing's subpart is about to be drawn: makes sure it has a slot with its current
    /// shape, and points the subpart at it once the upload has happened.
    /// </summary>
    public static void BeforeDraw(PartModelModule module, Part subpart, Part wing)
    {
        if (Slots() is not { } slots) return;
        Slot? slot = SlotOf(wing, slots) ?? Claim(wing, slots);
        if (slot is null) return;
        slot.LastSeen = _frame;

        WingShape shape = Shape(wing);
        double3 scale = wing.Scale;
        bool current = slot.Ready && slot.Uploaded == shape && slot.UploadedScale.Equals(scale);
        if (!current)
        {
            if (!Pending.Any(p => p.Slot == slot)) Pending.Enqueue((slot, shape, scale));
            // Until its own mesh is in, show the stock wing rather than whatever the slot held.
            if (Stock.TryGetValue(module, out PartModel? stock) && module.PartModel != stock)
            {
                module.PartModel = stock;
                RestoreView(subpart, stock);
            }
            return;
        }

        if (!Stock.TryGetValue(module, out _)) Stock.Add(module, module.PartModel);

        slot.Model ??= PartModel.Get(new PartModelModule.Template
        {
            // KSA 2026.11: templates carry a Key (was Id), and the mesh is a DataReference to it
            Key = $"Airships_WingSlot_{slot.Index:00}_Model",
            Mesh = new DataReference<MeshReference> { Ref = slot.Mesh.Id, Value = slot.Mesh },
            Material = module.PartModel.Template.Material,
            ShadowCaster = true,
        });
        if (module.PartModel != slot.Model)
        {
            module.PartModel = slot.Model;
            Span<MeshViewModule> views = subpart.Modules.Get<MeshViewModule>();
            for (int i = 0; i < views.Length; i++) views[i].MeshView = slot.Mesh;
            wing.UpdateBounds();
        }
    }

    private static void RestoreView(Part subpart, PartModel stock)
    {
        Span<MeshViewModule> views = subpart.Modules.Get<MeshViewModule>();
        MeshReference? mesh = stock.Template.Mesh?.Value;
        if (mesh is null) return;
        for (int i = 0; i < views.Length; i++) views[i].MeshView = mesh;
    }

    private static Slot? SlotOf(Part wing, Slot[] slots)
    {
        foreach (Slot s in slots)
            if (s.Owner is not null && s.Owner.TryGetTarget(out Part? p) && p == wing) return s;
        return null;
    }

    private static Slot? Claim(Part wing, Slot[] slots)
    {
        Slot? free = null;
        foreach (Slot s in slots)
        {
            bool dead = s.Owner is null || !s.Owner.TryGetTarget(out Part? p) || p.Tree is null;
            if (dead || _frame - s.LastSeen > ReclaimFrames) { free = s; break; }
        }
        if (free is null) return null;
        free.Owner = new WeakReference<Part>(wing);
        free.Ready = false;
        return free;
    }

    /// <summary>
    /// Writes queued shapes into their slots. Runs after the frame was submitted, on the main
    /// thread; the upload waits on the graphics queue, which is why it is not done mid-draw.
    /// </summary>
    public static void AfterFrame()
    {
        _frame++;
        int budget = 4;
        while (Pending.Count > 0 && budget-- > 0)
        {
            (Slot slot, WingShape shape, double3 scale) = Pending.Dequeue();
            try
            {
                Upload(slot, WingMesh.Build(shape, (scale.X, scale.Y, scale.Z)));
                slot.Uploaded = shape;
                slot.UploadedScale = scale;
                slot.Ready = true;
            }
            catch (Exception e)
            {
                _failed = true;
                Log.Error($"procedural wing upload failed, disabling procedural wings: {e}");
            }
        }
    }

    private static void Upload(Slot slot, WingMesh mesh)
    {
        MeshReference r = slot.Mesh;
        MeshAsset host = r.HostMesh;
        Span<float3> pos = host.GetVertexSpan<float3>(MeshAttribute.Position);
        Span<float3> nrm = host.GetVertexSpan<float3>(MeshAttribute.Normal);
        Span<float2> uv = host.GetVertexSpan<float2>(MeshAttribute.Uv0);
        Span<int> idx = host.IndexBuffer.ToSpan<int>();
        int n = WingMesh.VertexCount, m = WingMesh.IndexCount;
        if (pos.Length < n || nrm.Length < n || uv.Length < n || idx.Length < m)
            throw new InvalidOperationException($"slot {slot.Index} too small: {pos.Length} vertices, {idx.Length} indices");

        for (int v = 0; v < pos.Length; v++)
        {
            int s = v < n ? v : 0;   // spare vertices sit on vertex 0, inside the bounds
            pos[v] = new float3(mesh.Positions[3 * s], mesh.Positions[3 * s + 1], mesh.Positions[3 * s + 2]);
            nrm[v] = new float3(mesh.Normals[3 * s], mesh.Normals[3 * s + 1], mesh.Normals[3 * s + 2]);
            uv[v] = new float2(mesh.Uvs[2 * s], mesh.Uvs[2 * s + 1]);
        }
        for (int i = 0; i < idx.Length; i++) idx[i] = i < m ? mesh.Indices[i] : 0;

        // Picking walks the triangle list; bounds and the shadow cull read these.
        var soup = new double3[m];
        double3 min = new(double.MaxValue), max = new(double.MinValue);
        for (int i = 0; i < m; i++)
        {
            soup[i] = double3.Unpack(in pos[mesh.Indices[i]]);
            min = double3.Min(min, soup[i]);
            max = double3.Max(max, soup[i]);
        }
        r.PositionsCompare[0] = soup;
        r.BoundsCenter = (min + max) * 0.5;
        r.BoundsRadius = (max - min).Length() * 0.5;
        r.BoundingSphereRadius = Math.Max(Math.Max(min.Length(), max.Length()), r.BoundsRadius);

        DeviceMeshInterleaved device = r.DeviceMeshInterleaved;
        device.Bind();
        device.IndexCount = m;
    }

    private static bool _complained;

    /// <summary>
    /// Called by <see cref="PartDrawHook"/> for every part model of a part tree, before KSA brings
    /// the tree's draw batches up to date: gives the model's sub-part its wing mesh if it is a wing's.
    /// </summary>
    internal static void BeforeDraw(PartModelModule module)
    {
        try
        {
            Part sub = module.Parent;
            if (sub.PartParent is { } wing && Is(wing)) BeforeDraw(module, sub, wing);
        }
        catch (Exception e)
        {
            if (_complained) return;
            _complained = true;
            Log.Error($"procedural wing draw hook failed, further errors suppressed: {e}");
        }
    }
}
