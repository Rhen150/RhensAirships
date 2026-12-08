using Airships.Sim;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using KSA;

namespace Airships;

/// <summary>
/// The "Airship map" window: KSA's terrain height map, sampled into an image and coloured by
/// what the craft can do over it (<see cref="LiftReach"/>), with the autopilot's destination and route.
///
/// - Green: it can land there on its gas and lift rotors, and fly there. Darker is higher.
/// - Yellow: it can fly over at cruise on gas plus hull and wing lift, but not land.
/// - Red: it cannot get over (too heavy at that height, or it would vent helium).
/// - The burn border: the edge of ground whose crossing takes the craft past full cells. The
///   autopilot burns that hydrogen in the fuel cells before it gets there, so it is fuel, not lost:
///   the border is yellow. It turns red while the craft is actually venting more than the fuel
///   cells take, wasting lift gas.
/// - Blue: sea, on bodies with an ocean, shaded by depth.
/// - A dashed white ring: how far the diesel aboard carries it with the generators flat out, at
///   its present speed or its cruise speed (AirshipPrepareHook.CruiseMps), whichever is more.
/// - Magenta: the autopilot's route and destination.
///
/// Left-click drops the destination pin, right-drag pans (which stops following the craft), the
/// wheel zooms. Kept to the map itself (the owner's brief, 2026-10-06): Follow and Lock pin on top,
/// the colours explained under a collapsed Legend, the autopilot in a line or two. The image covers twice the view and is resampled on a background thread when the
/// view leaves it or zooms well past its resolution; the colours redraw when the craft's reachable
/// heights move by more than a few metres. The window resizes and the map fills it.
/// </summary>
internal static class RangeMap
{
    /// <summary>Margin kept over the ground, m.</summary>
    public const double ClearanceM = 150.0;

    /// <summary>Hydrogen vented past what the fuel cells burn faster than this, kg/s, turns the burn border red.</summary>
    public const double WastingKgPerS = 1e-3;

    /// <summary>Cruise speed to fall back on with no power or drag to estimate one from, m/s (120 mph, AirshipTest9's).</summary>
    public const double DefaultCruiseMps = 53.6;

    private const int ImageW = 1024, ImageH = 684;
    private const float Aspect = 1.5f;
    private const double RecolourM = 5.0, MinHalfKm = 10.0;

    // The view: its centre and half its height on the ground, km.
    private static bool _follow = true;
    private static double _cLat = double.NaN, _cLon, _halfKm = 300.0;
    private static bool _scenarioZoomed;

    private sealed class Grid
    {
        public required string Body;
        public required double Lat0, Lon0, SpanLat, SpanLon;
        public required double[] Heights;
    }

    private static Grid? _grid, _colouredGrid;
    private static Task<Grid>? _sampling;
    private static MapTexture? _image;
    private static LiftReach _coloured = LiftReach.None;
    private static readonly (byte, byte, byte) BurnInk = (255, 235, 0), WasteInk = (255, 40, 40);
    private static bool _colouredWasting;

    private static readonly ImColor8 Ink = new(240, 240, 240);
    private static readonly ImColor8 RouteInk = new(235, 80, 220);

    private static void Tip(string text)
    {
        if (ImGui.IsItemHovered()) ImGui.SetTooltip(text);
    }

    public static void Draw(Vehicle v, AirshipPrepareHook.Reading r)
    {
        MapTexture.Tick();
        if (v.Orbit.Parent is not Celestial body) return;
        var main = ImGui.GetMainViewport();
        if (Scenario.MapLeft)
        {
            // A scripted run that screenshots the trip: the map large on the left, clear of the
            // other windows, wherever the player last left it; placed once, so it can still be moved and resized.
            ImGui.SetNextWindowPos(new float2(main.Pos.X + 20f, main.Pos.Y + 0.12f * main.Size.Y), ImGuiCond.Once);
            ImGui.SetNextWindowSize(new float2(900f, 0.55f * main.Size.Y), ImGuiCond.Once);
            if (!_scenarioZoomed) { _scenarioZoomed = true; _halfKm = 50.0; }
        }
        else
        {
            ImGui.SetNextWindowPos(new float2(main.Pos.X + main.Size.X - 1100f, main.Pos.Y + 0.5f * main.Size.Y), ImGuiCond.FirstUseEver);
            ImGui.SetNextWindowSize(new float2(560f, 640f), ImGuiCond.FirstUseEver);
        }
        if (!ImGui.Begin("LTAK map")) { ImGui.End(); return; }

        (double lat, double lon) = Autopilot.Where(v, body);
        double maxHalfKm = Math.PI * body.MeanRadius / 2000.0;
        Autopilot.State pin = Autopilot.For(AirshipControl.For(v));
        ImGui.Checkbox("Follow", ref _follow);
        Tip("Keep the craft in the middle of the map. Panning turns it off.");
        ImGui.SameLine();
        ImGui.Checkbox("Lock pin", ref pin.Locked);
        Tip("Lock the destination: clicks on the map do not move it, and Clear is off.");
        ImGui.SameLine();
        ImGui.TextDisabled("left-click: pin   right-drag: pan   wheel: zoom");
        _halfKm = Math.Clamp(_halfKm, MinHalfKm, maxHalfKm);
        if (_follow || double.IsNaN(_cLat)) (_cLat, _cLon) = (lat, lon);

        double speed = Math.Max(v.GetSurfaceVelocityCci().Length(), AirshipPrepareHook.CruiseMps(r, AirshipControl.For(v)));
        LiftReach reach = LiftReach.Of(v, r, speed);
        bool ocean = body.BodyTemplate.OceanReference is not null;

        // The view in degrees.
        double spanLat = Math.Min(180.0, 2.0 * _halfKm * 1000.0 / body.MeanRadius * 180.0 / Math.PI);
        _cLat = Math.Clamp(_cLat, -90.0 + spanLat / 2.0, 90.0 - spanLat / 2.0);
        double spanLon = Math.Min(360.0, spanLat * Aspect / Math.Max(0.05, Math.Cos(_cLat * Math.PI / 180.0)));
        Resample(body, spanLat, spanLon);
        bool wasting = r.VentHydrogenKgPerS > WastingKgPerS;
        Recolour(reach, ocean, wasting);

        // The legend only on request; the autopilot in a line or two; the map takes the rest.
        // Fuel range (FuelPlan): flat out at its cruise speed, and at its best range speed. Both
        // from the fuel aboard and the craft, not the present speed, so they hold steady in flight.
        FuelPlan.Model fuelModel = FuelPlan.ModelOf(r, AirshipControl.For(v));
        double bestMps = fuelModel.BestMps();
        double rangeM = fuelModel.RangeM(fuelModel.FullMps), bestRangeM = fuelModel.RangeM(bestMps);
        ImGui.PushTextWrapPos(0f);
        if (ImGui.CollapsingHeader("Legend"))
        {
            ImGui.TextColored(new float4(0.4f, 0.8f, 0.4f, 1f), double.IsFinite(reach.LandMaxM) && double.IsFinite(reach.CrossMaxM)
                ? $"Green: can land (gas and lift rotors), ground up to {Math.Min(reach.LandMaxM, reach.CrossMaxM):N0} m."
                : "Green: nowhere it can land.");
            ImGui.TextColored(new float4(0.9f, 0.8f, 0.2f, 1f), double.IsFinite(reach.CrossMaxM)
                ? $"Yellow: fly over only (gas, hull and wing lift at {reach.CruiseMps:N0} m/s), ground up to {reach.CrossMaxM:N0} m."
                : "Yellow: none; too heavy to hold height at cruise.");
            ImGui.TextColored(new float4(0.85f, 0.3f, 0.3f, 1f), "Red: too high to cross.");
            ImGui.TextColored(wasting ? new float4(1f, 0.25f, 0.25f, 1f) : new float4(1f, 0.92f, 0f, 1f), double.IsFinite(reach.VentLineM)
                ? $"Bright border: ground over {reach.VentLineM:N0} m, where crossing burns lift hydrogen as fuel. Red while gas is being wasted."
                : "No burn border.");
            ImGui.TextDisabled(rangeM > 0.0
                ? $"Rings: fuel range {rangeM / 1000.0:N0} km flat out ({fuelModel.FullMps:N0} m/s, dashed), " +
                  $"{bestRangeM / 1000.0:N0} km at the most efficient speed ({bestMps:N0} m/s, dotted)."
                : "No fuel range rings: no fuel or generators.");
            ImGui.TextDisabled(double.IsFinite(reach.CruiseCeilingM)
                ? $"Cruise ceiling {reach.CruiseCeilingM:N0} m: the highest it holds level at {reach.CruiseMps:N0} m/s without the lift rotors."
                : "No cruise ceiling: it needs the lift rotors to hold height.");
            ImGui.TextDisabled("Magenta: the autopilot's route and pin.");
        }
        AutopilotControls(v, r, body, lat, lon, reach, speed);
        ImGui.PopTextWrapPos();

        Grid? g = _colouredGrid;
        if (g is null || _image is null)
        {
            ImGui.Text("Sampling the height map...");
            ImGui.End();
            return;
        }

        // The map, as large as the window allows, showing the view's part of the image.
        float2 avail = ImGui.GetContentRegionAvail();
        float w = Math.Max(64f, Math.Min(avail.X, avail.Y * Aspect)), h = w / Aspect;
        float2 o = ImGui.GetCursorScreenPos();
        double latTop = _cLat + spanLat / 2.0, lonLeft = _cLon - spanLon / 2.0;
        var uv0 = new float2((float)((Geo.Wrap(lonLeft - g.Lon0) / g.SpanLon) + 0.5), (float)(0.5 - (latTop - g.Lat0) / g.SpanLat));
        var uv1 = new float2(uv0.X + (float)(spanLon / g.SpanLon), uv0.Y + (float)(spanLat / g.SpanLat));
        ImGui.Image(_image.Id, new float2(w, h), uv0, uv1);
        bool hovered = ImGui.IsItemHovered();
        ImDrawListPtr dl = ImGui.GetWindowDrawList();

        float2 Screen(double la, double lo) => new(
            o.X + (float)((Geo.Wrap(lo - _cLon) / spanLon + 0.5) * w),
            o.Y + (float)((0.5 - (la - _cLat) / spanLat) * h));
        (double La, double Lo) Geo0(float2 m) =>
            (_cLat + (0.5 - (m.Y - o.Y) / h) * spanLat, Geo.Wrap(_cLon + ((m.X - o.X) / w - 0.5) * spanLon));

        dl.PushClipRect(o, new float2(o.X + w, o.Y + h), true);
        void Ring(double m, int every, int dashOf, string label)
        {
            float2? last = null;
            for (int k = 0; k <= 360; k++)
            {
                (double la, double lo) = Geo.Destination(lat, lon, k * 1.0, m / body.MeanRadius);
                float2 p = Screen(la, lo);
                if (last is { } q && k % every < dashOf && Math.Abs(p.X - q.X) < w / 2f) dl.AddLine(q, p, Ink, 1.5f);
                last = p;
            }
            (double nla, double nlo) = Geo.Destination(lat, lon, 0.0, m / body.MeanRadius);
            float2 n = Screen(nla, nlo);
            dl.AddText(new float2(n.X + 4f, Math.Max(n.Y + 2f, o.Y + 2f)), Ink, label);
        }
        if (rangeM > 0.0)
        {
            Ring(rangeM, 6, 3, $"flat out {rangeM / 1000.0:N0} km");
            if (bestRangeM > rangeM * 1.02) Ring(bestRangeM, 4, 1, $"most efficient {bestRangeM / 1000.0:N0} km");
        }
        Autopilot.State ap = Autopilot.For(AirshipControl.For(v));
        if (ap.HasDestination)
        {
            float2 prev = Screen(lat, lon);
            for (int k = ap.Leg; k < ap.Route.Count; k++)
            {
                float2 p = Screen(ap.Route[k].Lat, ap.Route[k].Lon);
                if (Math.Abs(p.X - prev.X) < w / 2f) dl.AddLine(prev, p, RouteInk, 2.5f);
                dl.AddCircleFilled(p, 3f, RouteInk);
                prev = p;
            }
            float2 d = Screen(ap.DestLat, ap.DestLon);
            dl.AddCircle(d, 7f, RouteInk, 0, 2.5f);
            dl.AddLine(new float2(d.X - 10f, d.Y), new float2(d.X + 10f, d.Y), RouteInk, 2f);
            dl.AddLine(new float2(d.X, d.Y - 10f), new float2(d.X, d.Y + 10f), RouteInk, 2f);
        }
        float2 me = Screen(lat, lon);
        dl.AddCircleFilled(me, 4f, Ink);
        dl.AddCircle(me, 6f, new ImColor8(0, 0, 0), 0, 1.5f);
        dl.PopClipRect();

        if (hovered)
        {
            ImGuiIOPtr io = ImGui.GetIO();
            float2 m = ImGui.GetMousePos();
            if (ImGui.IsMouseDragging(ImGuiMouseButton.Right))
            {
                _follow = false;
                _cLat += io.MouseDelta.Y / h * spanLat;
                _cLon = Geo.Wrap(_cLon - io.MouseDelta.X / w * spanLon);
            }
            if (io.MouseWheel != 0f) _halfKm = Math.Clamp(_halfKm * (io.MouseWheel > 0f ? 0.8 : 1.25), MinHalfKm, maxHalfKm);
            (double la, double lo) = Geo0(m);
            if (ImGui.IsMouseClicked(ImGuiMouseButton.Left) && !ap.Locked)
                Autopilot.SetDestination(ap, body, lat, lon, la, lo, reach);
            double gm = Geo.Ground(body, la, lo);
            string what = ocean && gm < 0.0 ? "sea" : reach.CanLand(gm) ? "can land" : reach.CanCross(gm) ? "fly over only" : "cannot cross";
            ImGui.SetTooltip($"{la:F2}, {lo:F2}: ground {gm:N0} m, {what}, " +
                             $"{Geo.Angle(lat, lon, la, lo) * body.MeanRadius / 1000.0:N0} km away");
        }
        ImGui.End();
    }

    private static double RemainingKm(Celestial body, double lat, double lon, Autopilot.State ap)
    {
        double m = 0.0;
        (double pla, double plo) = (lat, lon);
        for (int k = Math.Max(0, ap.Leg); k < ap.Route.Count; k++)
        {
            m += Geo.Angle(pla, plo, ap.Route[k].Lat, ap.Route[k].Lon) * body.MeanRadius;
            (pla, plo) = ap.Route[k];
        }
        return m / 1000.0;
    }

    private static void AutopilotControls(Vehicle v, AirshipPrepareHook.Reading r, Celestial body, double lat, double lon, LiftReach reach, double speed)
    {
        AirshipControl.Settings set = AirshipControl.For(v);
        Autopilot.State ap = Autopilot.For(set);
        if (!ap.HasDestination)
        {
            ImGui.TextDisabled("No destination: left-click the map to drop a pin.");
            return;
        }
        double km = Geo.Angle(lat, lon, ap.DestLat, ap.DestLon) * body.MeanRadius / 1000.0;
        // Fuel: along the planned route once surveyed (its length and highest ground), else straight.
        bool surveyed = !double.IsNaN(ap.RouteM) && ap.Planning is null;
        double tripM = surveyed ? Math.Max(ap.RouteM, km * 1000.0) : km * 1000.0;
        if (ap.Engaged && ap.Route.Count > 0) tripM = Math.Max(km * 1000.0, RemainingKm(body, lat, lon, ap) * 1000.0);
        // Flying, the autopilot's own figure (the ground ahead, not the whole route's highest).
        FuelPlan.Advice fuel = ap.Engaged && ap.Fuel.FullMps > 0.0 ? ap.Fuel
            : FuelPlan.Advise(v, r, set, tripM, surveyed ? ap.RouteHighestM : 0.0);
        double fly = fuel.SpeedMps;

        if (ImGui.Button(ap.Engaged ? "Stop" : "Fly there"))
        {
            ap.Engaged = !ap.Engaged;
            if (!ap.Engaged) AirshipControl.SetThrottle(v, 0f);
        }
        Tip(ap.Engaged ? "Hand the controls back (throttle to zero)." : "The autopilot flies the route to the pin.");
        ImGui.SameLine();
        if (ImGui.Button("Replan")) Autopilot.SetDestination(ap, body, lat, lon, ap.DestLat, ap.DestLon, reach);
        Tip("Plan the route again from here.");
        if (!ap.Locked)
        {
            ImGui.SameLine();
            if (ImGui.Button("Clear")) Autopilot.Clear(ap);
            Tip("Remove the pin.");
        }
        ImGui.SameLine();
        ImGui.Text($"{tripM / 1000.0:N0} km, {tripM / fly / 3600.0:F1} h at {fly:N0} m/s");
        if (ap.Status.Length > 0)
            Tip($"{ap.DestLat:F2}, {ap.DestLon:F2}, bearing {Geo.Bearing(lat, lon, ap.DestLat, ap.DestLon):N0} deg. {ap.Status}");

        // One line for fuel, only when it matters; the detail on hover.
        if (fuel.FullRangeM <= 0.0)
            ImGui.TextColored(new float4(1f, 0.25f, 0.25f, 1f), "No fuel or generators: cannot fly there under power.");
        else if (fuel.Short(tripM))
        {
            ImGui.TextColored(new float4(1f, 0.25f, 0.25f, 1f), $"Too far: fuel runs out after about {fuel.ReachM / 1000.0:N0} km");
            Tip(double.IsNaN(fuel.SlowestMps)
                ? "It cannot hold height over the route's highest ground."
                : $"Even at {fly:N0} m/s, the slowest that saves fuel and still holds height.");
        }
        else if (fuel.Slowed)
        {
            ImGui.TextColored(new float4(0.95f, 0.75f, 0.2f, 1f), $"Slowing to {fly:N0} m/s to save fuel");
            Tip($"Flat out ({fuel.FullMps:N0} m/s) the fuel lasts {fuel.FullRangeM / 1000.0:N0} km; slower reaches it with {(FuelPlan.Reserve - 1.0) * 100.0:N0}% to spare.");
        }
    }

    /// <summary>
    /// Samples a new image twice the view on a background thread when the view has left the last
    /// one, zoomed out past it, or zoomed in past a quarter of it; takes it once done.
    /// </summary>
    private static void Resample(Celestial body, double spanLat, double spanLon)
    {
        if (_sampling is { IsCompleted: true } done)
        {
            if (done.IsCompletedSuccessfully) _grid = done.Result;
            else Log.Error($"map sampling failed: {done.Exception?.GetBaseException().Message}");
            _sampling = null;
        }
        if (_sampling is not null) return;
        Grid? g = _grid;
        if (g is not null && g.Body == body.Id && spanLat <= g.SpanLat && spanLat * 4.0 >= g.SpanLat &&
            Math.Abs(_cLat - g.Lat0) + spanLat / 2.0 <= g.SpanLat / 2.0 + 1e-9 &&
            (g.SpanLon >= 360.0 || Math.Abs(Geo.Wrap(_cLon - g.Lon0)) + spanLon / 2.0 <= g.SpanLon / 2.0 + 1e-9))
            return;

        double gLat = Math.Min(180.0, 2.0 * spanLat), gLon = Math.Min(360.0, 2.0 * spanLon);
        double lat0 = Math.Clamp(_cLat, -90.0 + gLat / 2.0, 90.0 - gLat / 2.0), lon0 = _cLon;
        string id = body.Id;
        _sampling = Task.Run(() =>
        {
            var heights = new double[ImageW * ImageH];
            Parallel.For(0, ImageH, row =>
            {
                double la = lat0 + (0.5 - (row + 0.5) / ImageH) * gLat;
                for (int col = 0; col < ImageW; col++)
                    heights[row * ImageW + col] = Geo.Ground(body, la, Geo.Wrap(lon0 + ((col + 0.5) / ImageW - 0.5) * gLon));
            });
            return new Grid { Body = id, Lat0 = lat0, Lon0 = lon0, SpanLat = gLat, SpanLon = gLon, Heights = heights };
        });
    }

    /// <summary>Colours the latest grid into the image when it or the reachable heights changed.</summary>
    private static void Recolour(LiftReach reach, bool ocean, bool wasting)
    {
        Grid? g = _grid;
        if (g is null) return;
        bool same = ReferenceEquals(g, _colouredGrid) && Close(reach.LandMaxM, _coloured.LandMaxM) &&
                    Close(reach.CrossMaxM, _coloured.CrossMaxM) && Close(reach.VentLineM, _coloured.VentLineM) &&
                    wasting == _colouredWasting;
        _colouredWasting = wasting;
        (byte, byte, byte) borderInk = wasting ? WasteInk : BurnInk;
        if (same && _image is not null) return;
        double land = Math.Min(reach.LandMaxM, reach.CrossMaxM), cross = reach.CrossMaxM;
        bool Sea(double ground) => ocean && ground < 0.0;
        bool Vents(int i) => !Sea(g.Heights[i]) && reach.CanCross(g.Heights[i]) && reach.Vents(g.Heights[i]);

        var rgba = new byte[ImageW * ImageH * 4];
        Parallel.For(0, ImageH, row =>
        {
            for (int col = 0; col < ImageW; col++)
            {
                int i = row * ImageW + col;
                double ground = g.Heights[i];
                // The vent border: a crossable pixel on the safe side next to one that vents.
                bool border = !Vents(i) && !Sea(ground) && reach.CanCross(ground) &&
                    ((col > 0 && Vents(i - 1)) || (col < ImageW - 1 && Vents(i + 1)) ||
                     (row > 0 && Vents(i - ImageW)) || (row < ImageH - 1 && Vents(i + ImageW)));
                (byte cr, byte cg, byte cb) =
                    Sea(ground) ? Shade((25, 65, 120), (10, 30, 70), Math.Clamp(-ground / 4000.0, 0.0, 1.0))
                    : border ? borderInk
                    : ground <= land ? Shade((90, 175, 85), (30, 85, 35), land > 0.0 ? Math.Clamp(ground / land, 0.0, 1.0) : 0.0)
                    : ground <= cross ? Shade((225, 200, 70), (165, 140, 30), Math.Clamp((ground - Math.Max(land, 0.0)) / Math.Max(1.0, cross - Math.Max(land, 0.0)), 0.0, 1.0))
                    : Shade((175, 50, 45), (110, 25, 25), Math.Clamp((ground - Math.Max(cross, 0.0)) / 3000.0, 0.0, 1.0));
                rgba[i * 4] = cr;
                rgba[i * 4 + 1] = cg;
                rgba[i * 4 + 2] = cb;
                rgba[i * 4 + 3] = 255;
            }
        });
        _image?.Retire();
        _image = new MapTexture(rgba, ImageW, ImageH, "Airships_RangeMap");
        _colouredGrid = g;
        _coloured = reach;
    }

    private static bool Close(double a, double b) =>
        a == b || (double.IsFinite(a) && double.IsFinite(b) && Math.Abs(a - b) < RecolourM);

    private static (byte, byte, byte) Shade((int R, int G, int B) low, (int R, int G, int B) high, double t) =>
        ((byte)(low.R + (high.R - low.R) * t), (byte)(low.G + (high.G - low.G) * t), (byte)(low.B + (high.B - low.B) * t));
}
