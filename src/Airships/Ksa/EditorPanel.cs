using Airships.Sim;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using KSA;

namespace Airships;

/// <summary>
/// Size sliders for the selected envelope or wing in the vehicle editor. The size is the part's own
/// Scale, which KSA saves with the craft; ScaleHooks makes the physics follow it per axis.
/// </summary>
internal static class EditorPanel
{
    public static void Draw()
    {
        Part? part = Program.Editor?.Selected;
        if (part is null) return;
        if (EnvelopePart.Is(part)) Window("Airship envelope", () => Envelope(part));
        else if (ProcWing.Is(part)) Window("Procedural wing", () => Procedural(part));
        else if (WingPart.Find(part) is { } wing) Window("Airship wing", () => Wing(part, wing));
    }

    private static void Window(string title, Action body)
    {
        // Top right, clear of KSA's own gauges on the left; the player can move it from there.
        var main = ImGui.GetMainViewport();
        ImGui.SetNextWindowPos(new float2(main.Pos.X + main.Size.X - 440f, main.Pos.Y + 120f), ImGuiCond.FirstUseEver);
        ImGui.SetNextWindowSize(new float2(420f, 0f), ImGuiCond.FirstUseEver);
        if (ImGui.Begin(title)) body();
        ImGui.End();
    }

    private static void Resize(Part part, double3 scale)
    {
        part.Scale = scale;
        part.RefreshScaleAndReposition();
        part.Tree.RefreshStaticMass();
    }

    private static void Envelope(Part part)
    {
        double3 s = part.Scale;
        float length = (float)EnvelopeMath.LengthM(s.X);
        float diameter = (float)EnvelopeMath.DiameterM(Math.Max(s.Y, s.Z));
        bool changed = ImGui.SliderFloat("Length m", ref length,
            (float)EnvelopeMath.LengthM(EnvelopeMath.MinScale), (float)EnvelopeMath.LengthM(EnvelopeMath.MaxScale));
        changed |= ImGui.SliderFloat("Diameter m", ref diameter,
            (float)EnvelopeMath.DiameterM(EnvelopeMath.MinScale), (float)EnvelopeMath.DiameterM(EnvelopeMath.MaxScale));
        if (changed)
        {
            double sx = Math.Clamp(length / EnvelopeMath.BaseLengthM, EnvelopeMath.MinScale, EnvelopeMath.MaxScale);
            double sd = Math.Clamp(diameter / EnvelopeMath.BaseDiameterM, EnvelopeMath.MinScale, EnvelopeMath.MaxScale);
            Resize(part, new double3(sx, sd, sd));
        }

        double volume = EnvelopePart.VolumeM3(part);
        double gas = EnvelopeMath.FullGasKg(volume, EnvelopeMath.SeaLevelAirDensity);
        ImGui.Separator();
        ImGui.Text($"Volume: {volume:N0} m3");
        ImGui.Text($"Structure: {EnvelopeMath.StructureMassKg(volume):N0} kg, helium when full at sea level {gas:N0} kg");
        ImGui.Text($"Sea-level lift with full cells: {EnvelopeMath.NetLiftKg(volume, gas, EnvelopeMath.SeaLevelAirDensity):N0} kg");
    }

    /// <summary>Applies to the part and its symmetry copies, the way KSA's own scale gizmo does.</summary>
    private static void ForSymmetry(Part part, Action<Part> act)
    {
        act(part);
        if (part.SymmetryLink is not { } link) return;
        foreach (Part.SymmetryData sym in link.Symmetries)
            foreach (Part other in sym.Parts)
                if (other != part) act(other);
    }

    private static void Procedural(Part part)
    {
        WingShape w = ProcWing.Shape(part);
        float span = (float)w.Span, root = (float)w.RootChord, tip = (float)w.TipChord;
        float sweep = (float)w.SweepDeg, thick = (float)(w.Thickness * 100.0);
        bool changed = ImGui.SliderFloat("Span m (one side)", ref span, (float)WingShape.MinSpan, (float)WingShape.MaxSpan);
        changed |= ImGui.SliderFloat("Root chord m", ref root, (float)WingShape.MinChord, (float)WingShape.MaxChord);
        changed |= ImGui.SliderFloat("Tip chord m", ref tip, (float)WingShape.MinChord, root);
        changed |= ImGui.SliderFloat("Leading-edge sweep deg", ref sweep, (float)WingShape.MinSweepDeg, (float)WingShape.MaxSweepDeg);
        changed |= ImGui.SliderFloat("Thickness % of chord", ref thick, (float)(WingShape.MinThickness * 100), (float)(WingShape.MaxThickness * 100));
        if (changed)
        {
            var shape = new WingShape(span, root, tip, sweep, thick / 100.0).Clamped();
            ForSymmetry(part, p =>
            {
                ProcWing.SetShape(p, shape);
                p.RefreshScaleAndReposition();
            });
            part.Tree.RefreshStaticMass();
        }

        WingPlanform pl = ProcWing.Shape(part).Planform(ProcWing.MassKgPerM2);
        ImGui.Separator();
        ImGui.Text($"Area {pl.Area():F1} m2, aspect ratio of the pair {pl.AspectRatio():F1}, mass {pl.MassKg:N0} kg");
        double lift = 0.5 * EnvelopeMath.SeaLevelAirDensity * 400.0 * pl.Area() * AirshipAero.WingCl(pl.LiftSlope(), 5.0 * Math.PI / 180.0);
        ImGui.Text($"Lift at 20 m/s, 5 deg nose up: {lift / 9.81:N0} kg");
        ImGui.TextDisabled("Applies to symmetry copies too. KSA's own scale tool would reset the shape.");
    }

    private const double WingMinScale = 0.25, WingMaxScale = 4.0;

    private static void Wing(Part part, WingPlanform w)
    {
        double3 s = part.Scale;
        float span = (float)(w.Span * s.Y);
        float chord = (float)(w.RootChord * s.X);
        float thick = (float)(s.Z * 100.0);
        bool changed = ImGui.SliderFloat("Span m (one side)", ref span, (float)(w.Span * WingMinScale), (float)(w.Span * WingMaxScale));
        changed |= ImGui.SliderFloat("Root chord m", ref chord, (float)(w.RootChord * WingMinScale), (float)(w.RootChord * WingMaxScale));
        changed |= ImGui.SliderFloat("Thickness %", ref thick, 50f, 200f);
        if (changed)
        {
            Resize(part, new double3(
                Math.Clamp(chord / w.RootChord, WingMinScale, WingMaxScale),
                Math.Clamp(span / w.Span, WingMinScale, WingMaxScale),
                Math.Clamp(thick / 100.0, 0.5, 2.0)));
        }

        s = part.Scale;
        double area = w.Area(s.X, s.Y);
        double slope = w.LiftSlope(s.X, s.Y);
        ImGui.Separator();
        ImGui.Text($"Area {area:F1} m2, aspect ratio of the pair {w.AspectRatio(s.X, s.Y):F1}, sweep {w.SweepDeg:F0} deg");
        ImGui.Text($"Mass {w.MassKg * s.X * s.Y:N0} kg");
        // Sea-level lift at 20 m/s and 5 degrees, a typical hybrid cruise.
        double lift = 0.5 * EnvelopeMath.SeaLevelAirDensity * 400.0 * area * AirshipAero.WingCl(slope, 5.0 * Math.PI / 180.0);
        ImGui.Text($"Lift at 20 m/s, 5 deg nose up: {lift / 9.81:N0} kg");
    }
}
