using Airships.Sim;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using KSA;

namespace Airships;

/// <summary>
/// The "Lift" window: what can hold the craft up right now, and where it stands in height. The
/// owner's brief (2026-10-06): compact, a lift budget and an altitude tape, the detail on hover.
/// A hybrid craft flies heavy on purpose, so gas lift alone (the old column) read "too heavy" in
/// normal flight and answered the wrong question.
///
/// - Lift budget: a bar against the craft's weight (the white marker), filled left to right by
///   what can carry it at this moment: the gas, hull and wing lift at this speed (full nose-up
///   trim), the pushers swung up for lift at this speed (PusherSpec.LiftTiltMaxDeg), and the lift
///   rotors (with the pushers thrusting up) at full power in this air. The margin is what is left
///   over the weight with all of it; the gas alone says how heavy or light it is.
/// - Altitude tape: height above the ground, the craft's mark, the height where the cells fill
///   (above it climbing vents gas: hatched orange), and the highest it can hold level at this
///   speed on gas, hull lift and pusher tilt (LiftReach's cruise ceiling at this speed). Linear,
///   on one of a few fixed ranges so the marks move on a steady scale.
/// - Above both, only when it is happening: venting, and the venting guard.
/// </summary>
internal static class BuoyancyGauge
{
    private const float BarHeight = 22f, TapeWidth = 70f, TapeHeight = 200f, FloorPx = 12f;
    private const double G0 = 9.80665;

    /// <summary>The tape's ranges above the ground, m.</summary>
    private static readonly double[] Ranges = { 250.0, 500.0, 1000.0, 2000.0, 4000.0, 8000.0 };
    private static double _range = 500.0;

    private static readonly ImColor8 Back = new(30, 32, 38);
    private static readonly ImColor8 GasInk = new(70, 120, 200);
    private static readonly ImColor8 SpeedInk = new(90, 185, 205);
    private static readonly ImColor8 TiltInk = new(95, 190, 135);
    private static readonly ImColor8 RotorInk = new(215, 160, 70);
    private static readonly ImColor8 Ink = new(235, 235, 235);
    private static readonly ImColor8 Air = new(55, 75, 105);
    private static readonly ImColor8 Ground = new(70, 140, 60);
    private static readonly ImColor8 Sea = new(25, 65, 115);
    private static readonly ImColor8 Vents = new(235, 140, 40);

    private static readonly float4 Orange = new(0.95f, 0.6f, 0.15f, 1f);
    private static readonly float4 Red = new(0.9f, 0.25f, 0.25f, 1f);
    private static readonly float4 Green = new(0.45f, 0.85f, 0.45f, 1f);

    public static void Window(Vehicle v, AirshipPrepareHook.Reading r)
    {
        var main = ImGui.GetMainViewport();
        ImGui.SetNextWindowPos(new float2(main.Pos.X + main.Size.X - 860f, main.Pos.Y + 0.05f * main.Size.Y), ImGuiCond.FirstUseEver);
        ImGui.SetNextWindowSize(new float2(400f, 0f), ImGuiCond.FirstUseEver);
        if (ImGui.Begin("LTAK lift", ImGuiWindowFlags.AlwaysAutoResize)) Draw(v, r);
        ImGui.End();
    }

    private static void Tip(string text)
    {
        if (ImGui.IsItemHovered()) ImGui.SetTooltip(text);
    }

    public static void Draw(Vehicle v, AirshipPrepareHook.Reading r)
    {
        double rho0 = AirDensity.SeaLevel(v.Parent);
        double asl = v.GetBarometricAltitude(), agl = v.GetRadarAltitude();
        if (!double.IsFinite(asl)) return;
        if (!double.IsFinite(agl)) agl = asl;
        double ground = asl - agl;
        double Altitude(double rho) => AirDensity.AltitudeOf(v.Parent, rho);
        double cellsFull = Altitude(r.PressureHeightDensity);
        double heliumVents = Altitude(r.HeliumFullDensity);
        AirshipControl.Settings set = AirshipControl.For(v);
        double speed = v.GetSurfaceVelocityCci().Length();

        // Only what is happening.
        ImGui.PushTextWrapPos(0f);
        if (r.VentHeliumKgPerS > 1e-3)
            ImGui.TextColored(Red, $"Venting helium {r.VentHeliumKgPerS:F2} kg/s: get below {cellsFull:N0} m");
        else if (r.VentHydrogenKgPerS > 1e-3)
            ImGui.TextColored(Orange, r.ValveVenting ? $"Valve venting hydrogen {r.VentHydrogenKgPerS:F2} kg/s"
                                                     : $"Cells full: venting hydrogen {r.VentHydrogenKgPerS:F2} kg/s; stop climbing");
        if (set.Guard > 0.0)
        {
            ImGui.TextColored(Orange, set.GuardBlocked is null ? "Venting guard holding it down" : "Venting guard cannot hold it");
            Tip(set.GuardBlocked is { } why ? $"Can't hold it below {heliumVents:N0} m, where helium vents: {why}."
                                            : $"Holding it below {heliumVents:N0} m, where helium would vent: lift rotors eased off or reversed, nose down.");
        }
        ImGui.PopTextWrapPos();

        // The budget, kg: gas, hull and wing lift at this speed, pusher tilt at this speed, rotors flat out.
        double weight = r.TotalMassKg;
        double gas = weight + r.NetLiftKg;
        double aero = 0.5 * r.AirDensity * speed * speed * r.AeroLiftPerQM2 / G0;
        double tilt = r.PusherPowerW > 0.0 && speed > 5.0
            ? r.PusherPowerW * PusherSpec.Efficiency / speed * Math.Sin(PusherSpec.LiftTiltMaxDeg * Math.PI / 180.0) / G0 : 0.0;
        AirshipPrepareHook.LiftUnit[] units = r.LiftUnits ?? Array.Empty<AirshipPrepareHook.LiftUnit>();
        double rated = units.Sum(x => x.PowerW);
        double share = rated > 0.0 ? Math.Min(1.0, r.GeneratorRatedW / rated) : 0.0;
        double rotors = units.Sum(x => RotorMath.ThrustN(x.PowerW * share, x.Efficiency, r.AirDensity, x.DiskM2, 0.0, 0.0)) / G0;
        if (!set.GeneratorsOn || !set.FansOn) tilt = rotors = 0.0;
        double total = gas + aero + tilt + rotors, margin = total - weight;

        ImGui.Text($"Weight {weight / 1000.0:N0} t");
        ImGui.SameLine();
        ImGui.TextColored(r.NetLiftKg >= 0.0 ? Green : Orange,
            r.NetLiftKg >= 0.0 ? $"gas alone: light by {r.NetLiftKg / 1000.0:N1} t" : $"gas alone: heavy by {-r.NetLiftKg / 1000.0:N1} t");
        Tip("The gas's lift against the weight, with nothing else helping.");

        float2 o = ImGui.GetCursorScreenPos();
        float barW = Math.Max(240f, ImGui.GetContentRegionAvail().X);
        ImGui.Dummy(new float2(barW, BarHeight));
        bool barHovered = ImGui.IsItemHovered();
        ImDrawListPtr dl = ImGui.GetWindowDrawList();
        double full = Math.Max(weight, total) * 1.08;
        float X(double kg) => o.X + (float)(Math.Clamp(kg / full, 0.0, 1.0) * barW);
        dl.AddRectFilled(o, new float2(o.X + barW, o.Y + BarHeight), Back);
        double at = 0.0;
        foreach ((double kg, ImColor8 ink) in new[] { (gas, GasInk), (aero, SpeedInk), (tilt, TiltInk), (rotors, RotorInk) })
        {
            if (kg <= 0.0) continue;
            dl.AddRectFilled(new float2(X(at), o.Y + 2f), new float2(X(at + kg), o.Y + BarHeight - 2f), ink);
            at += kg;
        }
        float wx = X(weight);
        dl.AddLine(new float2(wx, o.Y - 3f), new float2(wx, o.Y + BarHeight + 3f), Ink, 2.5f);
        if (barHovered)
            ImGui.SetTooltip($"What can hold it up now (white line: the weight):\n" +
                             $"  gas {gas / 1000.0:N0} t (blue)\n" +
                             $"  hull and wings at {speed:N0} m/s, nose fully up {aero / 1000.0:N0} t (cyan)\n" +
                             $"  pushers tilted {PusherSpec.LiftTiltMaxDeg:N0} deg up at this speed {tilt / 1000.0:N0} t (green)\n" +
                             $"  lift rotors and pushers straight up, full power {rotors / 1000.0:N0} t (amber)" +
                             (!set.GeneratorsOn || !set.FansOn ? "\n  (motors or generators off: no thrust)" : ""));
        ImGui.TextColored(margin >= 0.0 ? Green : Red, margin >= 0.0 ? $"Margin +{margin / 1000.0:N0} t with everything" : $"Short by {-margin / 1000.0:N0} t even with everything");
        Tip("All of the bar against the weight. Short: it will sink, whatever you do.");

        // The altitude tape: height above the ground on a fixed range.
        double holds = LiftReach.Of(v, r, Math.Max(speed, 1.0)).CruiseCeilingM;
        double need = 1.1 * Math.Max(agl, Math.Max(double.IsFinite(holds) ? holds - ground : 0.0, double.IsNaN(cellsFull) ? 0.0 : cellsFull - ground));
        if (need > _range) _range = Ranges.FirstOrDefault(x => x >= need, Ranges[^1]);
        else for (int k = Array.IndexOf(Ranges, _range) - 1; k >= 0 && need < 0.7 * Ranges[k]; k--) _range = Ranges[k];

        float2 t = ImGui.GetCursorScreenPos();
        ImGui.Dummy(new float2(TapeWidth + 200f, TapeHeight));
        bool tapeHovered = ImGui.IsItemHovered();
        float floorTop = t.Y + TapeHeight - FloorPx, x0 = t.X, x1 = t.X + TapeWidth, labels = x1 + 6f;
        float Y(double h) => floorTop - (float)Math.Clamp((h - ground) / _range, 0.0, 1.0) * (TapeHeight - FloorPx);
        dl.AddRectFilled(new float2(x0, t.Y), new float2(x1, floorTop), Air);
        bool sea = ground < 0.5;
        dl.AddRectFilled(new float2(x0, floorTop), new float2(x1, t.Y + TapeHeight), sea ? Sea : Ground);
        var marks = new List<(float y, string text, ImColor8 col)>();
        if (!double.IsNaN(cellsFull) && cellsFull - ground < _range)
        {
            float yFull = Math.Min(Y(Math.Max(cellsFull, ground)), floorTop);
            for (float k = -TapeHeight; k < TapeWidth; k += 9f)
            {
                float ax = x0 + k, bx = ax + (yFull - t.Y);
                float sa = Math.Max(0f, x0 - ax), sb = Math.Max(0f, bx - x1);
                if (bx - ax - sa - sb > 0f) dl.AddLine(new float2(ax + sa, yFull - sa), new float2(bx - sb, t.Y + sb), Vents, 1f);
            }
            dl.AddLine(new float2(x0, yFull), new float2(x1, yFull), Vents, 2f);
            marks.Add((yFull, cellsFull > ground ? $"vents above {cellsFull:N0} m" : "venting from the ground", Vents));
        }
        if (double.IsFinite(holds) && holds > ground && holds - ground < _range)
        {
            float yh = Y(holds);
            for (float x = x0; x < x1; x += 8f) dl.AddLine(new float2(x, yh), new float2(Math.Min(x + 4f, x1), yh), Ink, 1.5f);
            marks.Add((yh, $"holds to {holds:N0} m", Ink));
        }
        float yc = Math.Clamp(Y(asl), t.Y + 4f, floorTop - 2f);
        dl.AddTriangleFilled(new float2(x1 - 12f, yc), new float2(x1, yc - 6f), new float2(x1, yc + 6f), Ink);
        marks.Add((yc, $"{agl:N0} m up", Ink));
        marks.Add((floorTop + 6f, sea ? "sea" : $"ground {ground:N0} m", Ink));
        dl.AddText(new float2(x0 + 3f, t.Y + 2f), Ink, $"{ground + _range:N0}");
        marks.Sort((a, b) => a.y.CompareTo(b.y));
        // Labels at their marks, pushed apart 14 px, then back up so none falls off the bottom.
        var ys = new float[marks.Count];
        for (int k = 0; k < ys.Length; k++) ys[k] = Math.Max(marks[k].y - 7f, k > 0 ? ys[k - 1] + 14f : t.Y);
        for (int k = ys.Length - 1; k >= 0; k--) ys[k] = Math.Min(ys[k], k < ys.Length - 1 ? ys[k + 1] - 14f : t.Y + TapeHeight - 12f);
        for (int k = 0; k < ys.Length; k++) dl.AddText(new float2(labels, ys[k]), marks[k].col, marks[k].text);
        if (tapeHovered)
            ImGui.SetTooltip($"Height {asl:N0} m above sea level, {agl:N0} m above the ground.\n" +
                             "Orange: the cells are full above this line; climbing there vents lift gas.\n" +
                             $"Dashed: the highest it holds level at {speed:N0} m/s on gas, hull lift and pusher tilt (without the lift rotors).");
    }
}
