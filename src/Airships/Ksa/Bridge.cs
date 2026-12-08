using System.Globalization;
using Airships.Sim;
using System.Text.Json;
using Brutal.Numerics;
using KSA;

namespace Airships;

/// <summary>
/// Commands from outside the game, as files: tools/ksa-mcp/server.py writes one JSON object to
/// logs/airships-bridge/in/{id}.json, the mod carries it out on the game's own frame and answers in
/// logs/airships-bridge/out/{id}.json as {"id", "cmd", "ok", "error", "data"}.
///
/// Files and not a network port: nothing listens, so neither another machine nor a web page in the
/// browser can reach it (a local HTTP port can be reached by any page through the browser). The
/// pattern is KSArmory's (Ksa/Bridge.cs there). Ids must be plain file names; anything else is
/// refused, so a command cannot write outside the folder.
///
/// Commands: status, destination, autopilot, lock, controls, warp, console, screenshot, spawn,
/// control, vehicles, shadow. A command that takes frames (screenshot) answers when it is done; the next
/// waits for it.
/// </summary>
internal static class Bridge
{
    private const double PollS = 0.1, ScreenshotTimeoutS = 15.0;
    private static readonly string Root = Path.Combine(
        Environment.GetFolderPath(Environment.SpecialFolder.MyDocuments), "My Games", "Kitten Space Agency", "logs", "airships-bridge");
    private static string Inbox => Path.Combine(Root, "in");
    private static string Outbox => Path.Combine(Root, "out");
    private static readonly System.Diagnostics.Stopwatch Clock = System.Diagnostics.Stopwatch.StartNew();
    private static double _lastPoll;

    /// <summary>A command still working over frames: called each frame until it returns a reply.</summary>
    private static (string Id, string Cmd, Func<Reply?> Step)? _pending;

    private readonly record struct Reply(bool Ok, string? Error, object? Data);

    private static Reply Done(object? data) => new(true, null, data);
    private static Reply Failed(string why) => new(false, why, null);

    /// <summary>Once a frame, from AirshipsMod.OnAfterFrame (the game's thread).</summary>
    public static void Tick()
    {
        try
        {
            if (_pending is { } p)
            {
                if (p.Step() is { } done) { Answer(p.Id, p.Cmd, done); _pending = null; }
                return;
            }
            double now = Clock.Elapsed.TotalSeconds;
            if (now - _lastPoll < PollS) return;
            _lastPoll = now;
            if (!Directory.Exists(Inbox)) { Directory.CreateDirectory(Inbox); return; }
            string? next = Directory.GetFiles(Inbox, "*.json").Order(StringComparer.Ordinal).FirstOrDefault();
            if (next is null) return;
            string text = File.ReadAllText(next);
            File.Delete(next);
            Handle(text);
        }
        catch (Exception e)
        {
            Log.Warn($"bridge: {e.Message}");
        }
    }

    private static void Handle(string text)
    {
        JsonElement root;
        try { root = JsonDocument.Parse(text).RootElement.Clone(); }
        catch (JsonException e) { Log.Warn($"bridge: not JSON: {e.Message}"); return; }
        string id = Str(root, "id"), cmd = Str(root, "cmd").ToLowerInvariant();
        if (id.Length == 0 || id.Length > 64 || id.Any(c => !char.IsLetterOrDigit(c) && c is not '-' and not '_'))
        {
            Log.Warn("bridge: refused a command without a plain id");
            return;
        }
        Reply? reply;
        try
        {
            reply = cmd switch
            {
                "status" => Status(),
                "vehicles" => Vehicles(),
                "destination" => Destination(root),
                "autopilot" => AutopilotCmd(root),
                "lock" => Lock(root),
                "controls" => Controls(root),
                "warp" => Warp(root),
                "console" => Console(root),
                "screenshot" => Screenshot(id, cmd, root),
                "spawn" => Spawn(root),
                "control" => Control(root),
                "shadow" => Shadow(root),
                _ => Failed($"no command '{cmd}'"),
            };
        }
        catch (Exception e)
        {
            reply = Failed($"{e.GetType().Name}: {e.Message}");
        }
        if (reply is { } r) Answer(id, cmd, r);
    }

    private static void Answer(string id, string cmd, Reply r)
    {
        Directory.CreateDirectory(Outbox);
        string final = Path.Combine(Outbox, id + ".json"), part = final + ".part";
        File.WriteAllText(part, JsonSerializer.Serialize(new Dictionary<string, object?>
        {
            ["id"] = id, ["cmd"] = cmd, ["ok"] = r.Ok, ["error"] = r.Error, ["data"] = r.Data,
        }, new JsonSerializerOptions { WriteIndented = true, NumberHandling = System.Text.Json.Serialization.JsonNumberHandling.AllowNamedFloatingPointLiterals }));
        File.Move(part, final, overwrite: true);
        if (!r.Ok) Log.Warn($"bridge: {cmd} ({id}) failed: {r.Error}");
    }

    // ---- arguments ---------------------------------------------------------------------------

    private static string Str(JsonElement o, string name) =>
        o.TryGetProperty(name, out JsonElement e) && e.ValueKind == JsonValueKind.String ? e.GetString() ?? "" : "";

    private static double? Num(JsonElement o, string name) =>
        o.TryGetProperty(name, out JsonElement e) && e.ValueKind == JsonValueKind.Number ? e.GetDouble() : null;

    private static bool? Flag(JsonElement o, string name) =>
        o.TryGetProperty(name, out JsonElement e) && e.ValueKind is JsonValueKind.True or JsonValueKind.False ? e.GetBoolean() : null;

    private static double R(double x, int digits = 1) => double.IsFinite(x) ? Math.Round(x, digits) : double.NaN;

    // ---- the craft ---------------------------------------------------------------------------

    private static bool Flown(out Vehicle v, out AirshipPrepareHook.Reading r, out Celestial body, out string why)
    {
        v = Program.ControlledVehicle!;
        r = default;
        body = null!;
        why = "";
        if (v is null) { why = "no craft is being flown"; return false; }
        if (v.Orbit.Parent is not Celestial b) { why = "the craft is not near a body"; return false; }
        body = b;
        if (!AirshipPrepareHook.Last.TryGetValue(v, out r)) { why = $"'{v.Id}' is not an airship (or has not run a physics step yet)"; return false; }
        return true;
    }

    private static Reply Status()
    {
        var data = new Dictionary<string, object?>
        {
            ["sim_speed"] = Universe.SimulationSpeed,
            ["scenario_running"] = Scenario.Running,
            ["craft"] = Program.ControlledVehicle?.Id,
        };
        if (!Flown(out Vehicle v, out AirshipPrepareHook.Reading r, out Celestial body, out string why))
        {
            data["note"] = why;
            return Done(data);
        }
        AirshipControl.Settings set = AirshipControl.For(v);
        (double lat, double lon) = Autopilot.Where(v, body);
        double3 vel = v.GetSurfaceVelocityCci(), up = v.Orbit.StateVectors.PositionCci.Normalized();
        double vs = double3.Dot(vel, up);
        data["position"] = new { lat = R(lat, 4), lon = R(lon, 4), body = body.Id, asl_m = R(v.GetBarometricAltitude()), agl_m = R(v.GetRadarAltitude()), ground_m = R(Geo.Ground(body, lat, lon)) };
        data["motion"] = new { ground_speed_mps = R((vel - vs * up).Length()), vertical_mps = R(vs, 2), situation = r.Situation.ToString() };
        data["lift"] = new
        {
            net_lift_kg = R(r.NetLiftKg, 0), mass_kg = R(r.TotalMassKg, 0), gas_kg = R(r.GasKg, 0), lift_h2_kg = R(r.LiftH2Kg, 0),
            cells_full_pct = R(r.HullVolumeM3 > 0 ? 100.0 * r.GasVolumeM3 / r.HullVolumeM3 : 0.0, 0), air_density = R(r.AirDensity, 4),
            venting_h2_kgps = R(r.VentHydrogenKgPerS, 3), topping_up = set.TopUpOpen,
        };
        data["power"] = new
        {
            diesel_kg = R(r.DieselKg, 0), hydrogen_fuel_kg = R(r.HydrogenKg, 0), cryo_kg = R(r.CryoHydrogenKg, 0), water_kg = R(r.WaterKg, 0),
            generators_kw = R(r.GeneratorW / 1000.0, 0), rated_kw = R(r.GeneratorRatedW / 1000.0, 0), generators_on = set.GeneratorsOn,
            throttle = R(AirshipControl.Throttle(v), 2), pusher_mode = set.PusherModeActive.ToString(), pusher_mode_pick = set.PusherModePick.ToString(),
        };
        FuelPlan.Model fm = FuelPlan.ModelOf(r, set);
        double best = fm.BestMps();
        data["fuel_range"] = new
        {
            flat_out_mps = R(fm.FullMps), flat_out_km = R(fm.RangeM(fm.FullMps) / 1000.0, 0),
            most_efficient_mps = R(best), most_efficient_km = R(fm.RangeM(best) / 1000.0, 0),
        };
        Autopilot.State ap = Autopilot.For(set);
        if (ap.HasDestination)
            data["autopilot"] = new
            {
                engaged = ap.Engaged, locked = ap.Locked, dest_lat = R(ap.DestLat, 4), dest_lon = R(ap.DestLon, 4),
                straight_km = R(Geo.Angle(lat, lon, ap.DestLat, ap.DestLon) * body.MeanRadius / 1000.0),
                leg = ap.Leg + 1, legs = ap.Route.Count, status = ap.Status,
                speed_target_mps = double.IsNaN(ap.SpeedMps) ? (double?)null : R(ap.SpeedMps),
                holding_m = R(ap.TargetAlt, 0), replans = ap.Replans,
            };
        return Done(data);
    }

    private static Reply Vehicles()
    {
        var list = new List<object>();
        if (Universe.CurrentSystem is { } sys)
            foreach (Astronomical a in sys.All.AsSpan())
                if (a is Vehicle v)
                    list.Add(new { id = v.Id, airship = AirshipPrepareHook.Last.ContainsKey(v), flown = ReferenceEquals(v, Program.ControlledVehicle) });
        return Done(new { vehicles = list });
    }

    private static Reply Destination(JsonElement o)
    {
        if (!Flown(out Vehicle v, out AirshipPrepareHook.Reading r, out Celestial body, out string why)) return Failed(why);
        if (Num(o, "lat") is not { } la || Num(o, "lon") is not { } lo) return Failed("destination needs lat and lon");
        AirshipControl.Settings set = AirshipControl.For(v);
        Autopilot.State ap = Autopilot.For(set);
        if (ap.Locked && Flag(o, "force") != true) return Failed("the destination is locked; pass force=true or unlock it");
        (double lat, double lon) = Autopilot.Where(v, body);
        double speed = Math.Max(v.GetSurfaceVelocityCci().Length(), AirshipPrepareHook.CruiseMps(r, set));
        Autopilot.SetDestination(ap, body, lat, lon, la, lo, LiftReach.Of(v, r, speed));
        ap.OnwardM = 0.0;
        if (Flag(o, "engage") == true) ap.Engaged = true;
        double km = Geo.Angle(lat, lon, la, lo) * body.MeanRadius / 1000.0;
        FuelPlan.Advice f = FuelPlan.Advise(v, r, set, km * 1000.0, 0.0);
        return Done(new
        {
            straight_km = R(km), engaged = ap.Engaged,
            fuel = f.Short(km * 1000.0) ? "too far even at its most efficient speed" : f.Slowed ? $"will slow to {f.SpeedMps:F0} m/s to reach it" : "reaches it flat out",
            note = "route planning runs in the background; status shows the result",
        });
    }

    private static Reply AutopilotCmd(JsonElement o)
    {
        if (!Flown(out Vehicle v, out _, out _, out string why)) return Failed(why);
        Autopilot.State ap = Autopilot.For(AirshipControl.For(v));
        if (Flag(o, "clear") == true)
        {
            if (ap.Locked) return Failed("the destination is locked");
            Autopilot.Clear(ap);
            return Done(new { cleared = true });
        }
        if (Flag(o, "engage") is not { } on) return Failed("autopilot needs engage=true/false or clear=true");
        if (on && !ap.HasDestination) return Failed("no destination set");
        ap.Engaged = on;
        if (!on) AirshipControl.SetThrottle(v, 0f);
        return Done(new { engaged = ap.Engaged });
    }

    private static Reply Lock(JsonElement o)
    {
        if (!Flown(out Vehicle v, out _, out _, out string why)) return Failed(why);
        if (Flag(o, "locked") is not { } locked) return Failed("lock needs locked=true/false");
        Autopilot.For(AirshipControl.For(v)).Locked = locked;
        return Done(new { locked });
    }

    private static Reply Controls(JsonElement o)
    {
        if (!Flown(out Vehicle v, out _, out _, out string why)) return Failed(why);
        AirshipControl.Settings set = AirshipControl.For(v);
        if (Num(o, "throttle") is { } t) AirshipControl.SetThrottle(v, (float)Math.Clamp(t, 0.0, 1.0));
        if (Flag(o, "generators") is { } g) set.GeneratorsOn = g;
        if (Flag(o, "fans") is { } f) set.FansOn = f;
        if (Flag(o, "top_up") is { } tu) set.TopUpOpen = tu;
        if (Flag(o, "vent") is { } vent) set.VentOpen = vent;
        if (Flag(o, "gear_down") is { } gear) LandingGear.Set(v, gear);
        // KSA's own lights switch, as its U key does.
        if (Flag(o, "lights") is { } lights && lights != v.LightsOn) v.ToggleLights();
        if (Num(o, "pusher_angle") is { } angle) set.PusherManualSwingDeg = Math.Clamp(angle, -PusherSpec.MaxSwingDeg, PusherSpec.MaxSwingDeg);
        string mode = Str(o, "pusher_mode");
        if (mode.Length > 0)
        {
            if (!Enum.TryParse(mode, ignoreCase: true, out PusherMode m)) return Failed($"pusher_mode is one of {string.Join(", ", Enum.GetNames<PusherMode>())}");
            set.PusherModePick = m;
        }
        return Done(new { throttle = R(AirshipControl.Throttle(v), 2), generators = set.GeneratorsOn, fans = set.FansOn, pusher_mode = set.PusherModePick.ToString(), pusher_angle = R(set.PusherManualSwingDeg), lights = v.LightsOn });
    }

    private static Reply Warp(JsonElement o)
    {
        if (Num(o, "x") is not { } x || x <= 0.0) return Failed("warp needs x > 0");
        Program.TerminalInterface.Execute($"simspeed {x.ToString(CultureInfo.InvariantCulture)}");
        return Done(new { requested = x });
    }

    private static Reply Console(JsonElement o)
    {
        string line = Str(o, "command");
        if (line.Length == 0) return Failed("console needs a command");
        Program.TerminalInterface.Execute(line);
        return Done(new { ran = line, note = "KSA's console gives no output back; check status or the log" });
    }

    private static Reply? Screenshot(string id, string cmd, JsonElement o)
    {
        string dir = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.MyDocuments), "My Games", "Kitten Space Agency", "exports", "screenshots");
        var before = Directory.Exists(dir) ? Directory.GetFiles(dir, "*.png").ToHashSet() : new HashSet<string>();
        bool ui = Flag(o, "ui") ?? true;
        Program.TerminalInterface.Execute(ui ? "screenshot 1 ui" : "screenshot 1");
        double start = Clock.Elapsed.TotalSeconds;
        long lastSize = -1;
        _pending = (id, cmd, () =>
        {
            if (Clock.Elapsed.TotalSeconds - start > ScreenshotTimeoutS) return Failed("no screenshot appeared");
            if (!Directory.Exists(dir)) return null;
            string? file = Directory.GetFiles(dir, "*.png").Where(f => !before.Contains(f)).OrderBy(f => f, StringComparer.Ordinal).LastOrDefault();
            if (file is null) return null;
            long size = new FileInfo(file).Length;
            // Written over several frames: wait until two looks agree.
            if (size == 0 || size != lastSize) { lastSize = size; return null; }
            return Done(new { file });
        });
        return null;
    }

    private static Reply Spawn(JsonElement o)
    {
        string craft = Str(o, "craft");
        if (craft.Length == 0 || Num(o, "lat") is not { } la || Num(o, "lon") is not { } lo) return Failed("spawn needs craft, lat and lon");
        if (Universe.CurrentSystem is null) return Failed("no world is loaded");
        Scenario.SpawnCraft(craft, la, lo, Num(o, "agl_m") ?? 0.0);
        return Done(new { requested = craft, note = "it appears within a few frames; control it with control" });
    }

    private static Reply Shadow(JsonElement o)
    {
        ShadowFix.Set(Num(o, "normal_bias_cap_m") ?? double.NaN, Num(o, "normal_bias_texels") ?? double.NaN,
            Num(o, "const_bias") ?? double.NaN, Num(o, "slope_bias") ?? double.NaN);
        string filter = Str(o, "filter");
        if (filter == "stock") ShadowFix.FilterOverride = null;
        else if (filter.Length > 0)
        {
            if (!Enum.TryParse(filter, ignoreCase: true, out KSA.Rendering.Lighting.CascadedShadowSystem.Filter f)) return Failed("filter is Hard, Pcf, Pcss or stock");
            ShadowFix.FilterOverride = f;
        }
        if (Num(o, "ao_strength") is { } ao) ShadowFix.AoStrengthOverride = ao < 0.0 ? null : (float)ao;
        return Done(ShadowFix.Read());
    }

    private static Reply Control(JsonElement o)
    {
        string craft = Str(o, "craft");
        if (Universe.CurrentSystem?.All.TryGet(craft, out Astronomical? a) != true || a is null) return Failed($"no craft '{craft}'");
        if (Program.GetMainCamera() is not { } camera) return Failed("no camera");
        if (a is not Vehicle v)
        {
            // A planet or moon: only the camera follows it (for looking at a body from afar).
            camera.SetFollow(a, tidalLocking: false, changeControl: false);
            return Done(new { following = a.Id });
        }
        camera.SetFollow(v, tidalLocking: true);
        Program.ControlledVehicle = v;
        Program.MainViewport.OrbitController.DistancePower = v.OrbitView.DistancePower;
        return Done(new { flown = v.Id });
    }
}
