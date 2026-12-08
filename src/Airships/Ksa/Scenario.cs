using System.Linq;
using System.Diagnostics;
using System.Globalization;
using Airships.Sim;
using Brutal.Numerics;
using KSA;

namespace Airships;

/// <summary>
/// Flies one scripted test with nobody watching. tools/scenario.sh writes a one-line request
/// beside the log; this spawns the named craft from the player's vehicle library at a place, runs
/// the mode's script, samples once a second, and writes SCENARIO lines ending in PASS or FAIL.
///
/// Request: <c>&lt;craft&gt; &lt;lat,lon&gt; &lt;mode&gt; &lt;seconds&gt;</c>. Modes:
/// <list type="bullet">
/// <item><c>rise</c>: full cells, must climb.</item>
/// <item><c>heavy</c>: half the helium, must stay down.</item>
/// <item><c>saved</c>: whatever helium the store holds; after <c>heavy</c>, must stay down.</item>
/// <item><c>hover</c>: climbs 30 m, is set to neutral helium, must stay airborne and unfrozen.</item>
/// <item><c>drop</c>: starts heavy with water, dumps it, must climb.</item>
/// <item><c>vent</c>: climbs 30 m, opens the helium vent, must lose gas and come down.</item>
/// <item><c>power</c>: water tanks emptied; climbs, is set neutral, runs the fans flat out on the
/// generators; must burn fuel and catch exhaust water.</item>
/// <item><c>cruise</c>: hover, then fans flat out for two thirds of the time and right rudder for
/// the rest; must make way and turn right.</item>
/// <item><c>hybrid</c>: helium set 10% short of neutral, takes off on fans tilted up, then flies on
/// wing and hull lift with nose-up trim; must stay up and keep moving.</item>
/// <item><c>sas</c>: neutral, fans flat out; turns on KSA's stability assist, then a 5 s gust of
/// full right rudder the heading hold is not told about. Must swing back to the held heading
/// (within 2 degrees) and stay there.</item>
/// <item><c>vtol</c>: lift pods; helium 8% short of neutral. Pods straight up: the lift rotors
/// unfold and spin up and the craft climbs on them. At 50 m (or halfway through, if it never gets
/// there) it trims neutral and tilts the pods to cruise, which folds the lift rotors. Must lift off, end with the
/// blades folded, and make way nose first on the propellers.</item>
/// </list>
/// </summary>
internal static class Scenario
{
    private enum Phase { Off, WaitWorld, Spawned, Flying, Done }

    private static Phase _phase = Phase.Off;
    private static string _craft = "", _location = "", _mode = "";
    private static double _seconds;
    private static readonly Stopwatch Clock = new();
    private static double _nextSample, _flyStart, _startAlt, _maxAlt;
    private static int _frozenSamples;
    private static bool _shot, _trimmed, _transitioned;
    private static double _trimTime = double.NaN, _maxGroundSpeed, _turnStart = double.NaN;
    private static double3 _lastHeading;
    private static double _turned, _ventStartGas = double.NaN, _minVs;
    private static double _dieselAtStart = double.NaN, _waterAtStart = double.NaN, _maxGenW;
    private static double _liftoffClimb, _stowSpeed, _maxForward;
    private static bool _keepOpen, _stowed, _shot2, _sasOn, _sasStuck;
    private static double _kickTurn, _driftTurn, _netTurn;
    private static double _maxBank, _overshootBank, _endBankMax;
    private static double _minClimb = double.MaxValue;
    private static bool _layoutLogged;
    private static double _liftIntegral;
    // Optional request words: dest=LAT,LON (route), warp=N (simulation speed once the autopilot
    // is engaged), shots=S (a screenshot every S real seconds).
    private static double _destLat = double.NaN, _destLon = double.NaN, _warp = 1.0, _shotEvery;
    private static readonly Queue<(double Lat, double Lon)> _stops = new();

    /// <summary>Great-circle distance on from a stop through the stops still queued, m, plus 5% for detours.</summary>
    private static double OnwardM(Celestial body, double lat, double lon)
    {
        double m = 0.0;
        foreach ((double la, double lo) in _stops)
        {
            m += Geo.Angle(lat, lon, la, lo) * body.MeanRadius;
            (lat, lon) = (la, lo);
        }
        return 1.05 * m;
    }
    private static double _nextShot;
    private static double _gasShare = 1.0, _fuelShare = 1.0;

    /// <summary>
    /// Request word shotkm=K: a screenshot every K km over the ground (for a timelapse whose
    /// length is set by the route, not the time it takes). SF to NY, about 4,700 km, at 1.3 km
    /// is 3,600 frames: 2 minutes at 30 fps.
    /// </summary>
    private static double _shotKm, _shotRunM = double.NaN, _shotLat, _shotLon;

    /// <summary>
    /// Request word frames=N: N screenshots spread evenly over the trip's game time, estimated when
    /// the autopilot first engages (the route and any later stops, at the speed the fuel plan will
    /// fly, plus FramesTimeSlack for climbs and slowdowns). Even in time, so the timelapse shows the
    /// craft's speed: spaced by distance (shotkm), slow stretches flashed past. The owner's call.
    /// </summary>
    private static int _frames;
    private static double _frameEveryGameS = double.NaN, _gameS, _nextFrameGameS;
    private const double FramesTimeSlack = 1.15;
    private static bool _fuelCut;
    private static bool _loaded;
    private static bool _lightened;
    private static double3 _groundStartFlat;
    private static double _groundYawDeg, _groundPitchDeg, _groundPitchStart = double.NaN;
    private static bool _warped;
    /// <summary>Request word mapleft: the Airship map pinned large on the left for the screenshots.</summary>
    public static bool MapLeft;

    private static string RequestPath => Path.Combine(
        Path.GetDirectoryName(Log.FilePath) ?? ".", "airships_scenario.txt");

    public static void Load()
    {
        try
        {
            if (!File.Exists(RequestPath)) return;
            string[] f = File.ReadAllText(RequestPath).Trim().Split(' ', StringSplitOptions.RemoveEmptyEntries);
            File.Delete(RequestPath);
            _craft = f[0];
            _location = f[1];
            _mode = f[2];
            _seconds = double.Parse(f[3], CultureInfo.InvariantCulture);
            _keepOpen = false;
            for (int i = 4; i < f.Length; i++)
            {
                string w = f[i];
                if (w == "keep") _keepOpen = true;
                else if (w.StartsWith("dest="))
                {
                    // dest=LAT,LON or several stops, LAT,LON;LAT,LON: each flown to in turn.
                    foreach (string stop in w[5..].Split(';'))
                    {
                        string[] d = stop.Split(',');
                        _stops.Enqueue((double.Parse(d[0], CultureInfo.InvariantCulture), double.Parse(d[1], CultureInfo.InvariantCulture)));
                    }
                    (_destLat, _destLon) = _stops.Dequeue();
                }
                else if (w.StartsWith("warp=")) _warp = double.Parse(w[5..], CultureInfo.InvariantCulture);
                else if (w == "mapleft") MapLeft = true;
                // gas=F: a heavier load stood in for by less gas, F of the fly mode's fill.
                else if (w.StartsWith("gas=")) _gasShare = double.Parse(w[4..], CultureInfo.InvariantCulture);
                else if (w.StartsWith("fuel=")) _fuelShare = double.Parse(w[5..], CultureInfo.InvariantCulture);
                else if (w.StartsWith("shots=")) _shotEvery = double.Parse(w[6..], CultureInfo.InvariantCulture);
                else if (w.StartsWith("shotkm=")) _shotKm = double.Parse(w[7..], CultureInfo.InvariantCulture);
                else if (w.StartsWith("frames=")) _frames = int.Parse(w[7..], CultureInfo.InvariantCulture);
            }
            _phase = Phase.WaitWorld;
            Clock.Restart();
            Report($"REQUEST craft={_craft} location={_location} mode={_mode} seconds={_seconds}");
        }
        catch (Exception e)
        {
            Report($"FAIL bad request: {e.Message}");
            _phase = Phase.Done;
        }
    }

    private static void Report(string line) => Log.Info("SCENARIO " + line);

    public static void Tick()
    {
        if (_phase is Phase.Off or Phase.Done) return;
        double t = Clock.Elapsed.TotalSeconds;
        DismissUpdatePrompt();
        try
        {
            switch (_phase)
            {
                case Phase.WaitWorld:
                    if (Universe.CurrentSystem is null || t < 8.0) return;
                    Spawn();
                    _phase = Phase.Spawned;
                    return;
                case Phase.Spawned:
                    if (Find() is not { } v)
                    {
                        if (t > 60.0) Finish(false, "craft never appeared");
                        return;
                    }
                    Setup(v);
                    _flyStart = _nextSample = t;
                    _startAlt = _maxAlt = Height(v);
                    _phase = Phase.Flying;
                    Report($"SPAWNED alt={v.GetBarometricAltitude():F1}");
                    return;
                case Phase.Flying:
                    Fly(t);
                    return;
            }
        }
        catch (Exception e)
        {
            Finish(false, $"exception: {e}");
        }
    }

    private static readonly System.Reflection.FieldInfo? PopupList = HarmonyLib.AccessTools.Field(typeof(Popup), "Popups");

    /// <summary>
    /// KSA's launch-time update check ignores checkForUpdates and opens a prompt over the screen,
    /// which ruins every capture. Nobody is there to answer it during a scripted run.
    /// </summary>
    private static void DismissUpdatePrompt()
    {
        try
        {
            if (PopupList?.GetValue(null) is List<Popup> popups)
                foreach (Popup p in popups)
                    if (p is UpdateAvailablePopup) p.Active = false;
        }
        catch
        {
            // Purely cosmetic for a test run.
        }
    }

    /// <summary>True while a scripted run (tools/scenario.sh) is flying.</summary>
    public static bool Running => _phase is Phase.WaitWorld or Phase.Spawned or Phase.Flying;

    private static Vehicle? Find() =>
        Universe.CurrentSystem?.All.TryGet(_craft, out Astronomical? a) == true ? a as Vehicle : null;

    private static void Spawn()
    {
        string[] ll = _location.Split(',');
        SpawnCraft(_craft, double.Parse(ll[0], CultureInfo.InvariantCulture), double.Parse(ll[1], CultureInfo.InvariantCulture));
        Report($"SPAWN requested at {_location}");
    }

    /// <summary>
    /// How far the real ground (accurate, with procedural detail) stands above the raw height map
    /// anywhere within this radius of a point, m, plus a metre: the extra a spawn needs.
    /// </summary>
    private static double SpawnLiftM(Celestial body, double lat, double lon, double radiusM)
    {
        double worst = 0.0;
        for (int i = -2; i <= 2; i++)
        for (int j = -2; j <= 2; j++)
        {
            (double la, double lo) = Geo.Destination(lat, lon, Math.Atan2(j, i) * 180.0 / Math.PI,
                Math.Sqrt(i * i + j * j) / 2.0 * radiusM / body.MeanRadius);
            double3 dir = body.GetDirCcfFromLatLon(la, lo);
            worst = Math.Max(worst, body.GetTerrainHeightFromDirCcf(dir, accurate: true) - body.GetTerrainHeightFromDirCcf(dir));
        }
        return worst + 1.0;
    }

    /// <summary>
    /// Puts a craft from the vehicle library on the home body's ground at a latitude and longitude,
    /// or that many metres above it (aglM).
    /// </summary>
    public static void SpawnCraft(string craft, double lat, double lon, double aglM = 0.0)
    {
        VehicleSaves.Refresh();
        VehicleSave? save = null;
        foreach (VehicleSave s in VehicleSaves.AsSpan())
            if (s.Id == craft) save = s;
        if (save is null) throw new InvalidOperationException($"no craft '{craft}' in the vehicle library");

        PartTree tree = save.Load(Program.MainViewport) ?? throw new InvalidOperationException("craft failed to load");
        Celestial earth = (Celestial)Universe.CurrentSystem!.HomeBody!;

        OffsetMassProperties mp = tree.ComputeInertMassPropertiesAsmb() + tree.ComputePropellantMassPropertiesAsmb();
        (double3 min, double3 max) = tree.ComputeBoundingBoxAsmb();
        // KSA sets the craft down on the raw height map (GetTerrainHeightFromDirCcf without
        // accurate), but the ground it meets carries the procedural detail on top. Near sea level
        // with EarthCoastFix lowering Earth 10 m, a full-scale AirshipTest11 at SFO came in half
        // buried and was destroyed at once. Lower the box's bottom (vehicle +X is up) by however
        // much the real ground under its footprint stands above the raw map there, plus a metre.
        min = new double3(min.X - SpawnLiftM(earth, lat, lon, Math.Max(max.Z - min.Z, max.Y - min.Y) / 2.0) - Math.Max(0.0, aglM), min.Y, min.Z);
        Vehicle.InitialKinematicState ks = Vehicle.GetInitialKinematicStateForLocation(
            earth, Universe.GetNextSimStep().NextTime, lat, lon,
            min, max, double3.Unpack(in mp.Offset), new byte4(255, 200, 0, 255));
        InputEvents.CreateVehicleBuffer.Add(new InputEvents.CreateVehicleData
        {
            System = Universe.CurrentSystem,
            Parent = ks.Orbit.Parent,
            Id = craft,
            Body2Cce = ks.Body2Cce,
            BodyRates = ks.BodyRates,
            Orbit = ks.Orbit,
            Root = tree.Root,
        });
    }

    private static void Setup(Vehicle v)
    {
        if (_mode != "saved") AirshipPrepareHook.Refill(v);
        double rho = v.PhysicsEnvironment.AtmosphericDensity;
        switch (_mode)
        {
            case "heavy":
                ForEach(v, EnvelopePart.Is, p =>
                {
                    EnvelopePart.SetGasKg(p, 0.5 * EnvelopePart.GasKg(p, rho));
                    EnvelopePart.SetHydrogenKg(p, 0.5 * EnvelopePart.HydrogenKg(p, rho));
                });
                break;
            case "hybrid":
                SetNeutral(v, rho, 0.90);
                break;
            case "vtol":
                SetNeutral(v, rho, 0.92);
                break;
            case "ground":
                // A hair light, floating just off the ground as at a mast (on its wheels their grip
                // holds it): the pushers in ground handling do the work.
                SetNeutral(v, rho, 1.005);
                break;
            case "fly":
            case "ceiling":
            case "route":
                // 2% light, cells part full: it rises gently with room for the gas to swell, and the
                // pilot vents or uses the rotors to hold a height. Full cells on the ground put the
                // pressure height at the ground, so the first metre of climb vented helium.
                SetNeutral(v, rho, 1.02);
                break;
            case "gear":
                // Neutral while the gear comes down, then a little heavy: it must settle on its wheels.
                SetNeutral(v, rho, 1.0);
                break;
            case "power":
                ForEach(v, p => TankPart.Find(p)?.Contents == "water", p => TankPart.SetKg(p, TankPart.Find(p)!, 0.0));
                break;
        }
        ForEach(v, EnvelopePart.Is, p => Report($"SETUP helium={EnvelopePart.GasKg(p, rho):F1}kg hydrogen={EnvelopePart.HydrogenKg(p, rho):F1}kg volume={EnvelopePart.VolumeM3(p):F0}m3"));
    }

    private static void ForEach(Vehicle v, Func<Part, bool> kind, Action<Part> act)
    {
        ReadOnlySpan<Part> parts = v.Parts.Parts;
        for (int i = 0; i < parts.Length; i++)
            if (kind(parts[i])) act(parts[i]);
    }

    /// <summary>Sets every envelope's helium to a share of what holds the craft neutral.</summary>
    private static void SetNeutral(Vehicle v, double rho, double share)
    {
        double hull = 0.0, envelopes = 0.0;
        ForEach(v, EnvelopePart.Is, p =>
        {
            hull += EnvelopePart.VolumeM3(p);
            envelopes += EnvelopeMath.TotalMassKg(EnvelopePart.VolumeM3(p), EnvelopePart.GasKg(p, rho) + EnvelopePart.HydrogenKg(p, rho));
        });
        double other = v.TotalMass - envelopes + EnvelopeMath.StructureMassKg(hull);
        (double he, double h2) = EnvelopeMath.NeutralMixKg(hull, other, rho, share);
        if (double.IsNaN(he)) (he, h2) = EnvelopeMath.FillKg(hull, rho);
        double h = hull;
        ForEach(v, EnvelopePart.Is, p =>
        {
            EnvelopePart.SetGasKg(p, he * EnvelopePart.VolumeM3(p) / h);
            EnvelopePart.SetHydrogenKg(p, h2 * EnvelopePart.VolumeM3(p) / h);
        });
        Report($"TRIM gas to {share:P0} of neutral: helium {he:F1} kg, hydrogen {h2:F1} kg at rho={rho:F4}");
    }

    private static void Fly(double t)
    {
        if (Find() is not { } v)
        {
            Finish(false, "craft disappeared");
            return;
        }
        if (t < _nextSample) return;
        _nextSample = t + 1.0;
        double run = t - _flyStart;

        double alt = Height(v);
        double3 up = v.Orbit.StateVectors.PositionCci.Normalized();
        double3 surfVel = v.GetSurfaceVelocityCci();
        double vs = double3.Dot(surfVel, up);
        double gs = (surfVel - vs * up).Length();
        double climb = alt - _startAlt;
        _maxAlt = Math.Max(_maxAlt, alt);
        AirshipPrepareHook.Last.TryGetValue(v, out AirshipPrepareHook.Reading r);
        AirshipControl.Settings set = AirshipControl.For(v);
        if (v.Situation.IsOnRails() && climb > 5.0) _frozenSamples++;

        if (!_layoutLogged && r.Envelopes > 0)
        {
            _layoutLogged = true;
            // Vehicle axes: +X up, the nose toward -Z.
            double3 com = v.CenterOfMassAsmb, cb = r.BuoyancyCentreAsmb, pods = r.PodCentreAsmb;
            Report($"LAYOUT mass centre X={com.X:F3} Z={com.Z:F3}; buoyancy centre X={cb.X:F3} Z={cb.Z:F3}; " +
                   $"pod thrust centre X={pods.X:F3} Z={pods.Z:F3} (vehicle axes, +X up, nose toward -Z)");
            var props = v.GetPhysicsStatesMutable().Props;
            Report($"DRAG box+hull CdA pos={props.AerodynamicCdABody.Positive} neg={props.AerodynamicCdABody.Negative} " +
                   $"KSA skin={props.TotalSurfaceArea:F0}m2 (the mod zeroes it) mass={props.TotalMass:F0}kg");
        }
        Script(v, set, r, t, run, climb, gs);

        Report($"SAMPLE t={run:F0} climb={climb:F2}m vs={vs:F2}m/s gs={gs:F1}m/s tilt={Tilt(v, up):F1}deg " +
               $"fans={r.FanPowerW / 1000:F0}/{r.FanRatedW / 1000:F0}kW fanTilt={set.FanTiltDeg:F0} sit={v.Situation} " +
               $"rho={r.AirDensity:F4} h2={r.LiftH2Kg:F1}kg trim={r.TrimForeKg:F0}/{r.TrimAftKg:F0}kg guard={set.Guard:F2} autotrim={set.AutoTrimDir} " +
               $"ceilingRho={EnvelopeMath.CeilingDensity(r.HullVolumeM3, r.GasKg - r.LiftH2Kg, r.LiftH2Kg, r.TotalMassKg):F4} gas={r.GasKg:F1}kg fill={100 * r.GasVolumeM3 / Math.Max(1, r.HullVolumeM3):F0}% " +
               $"water={r.WaterKg:F2}kg diesel={r.DieselKg:F2}kg gen={r.GeneratorW / 1000:F0}kW " +
               $"mass={r.TotalMassKg:F0}kg netLift={r.NetLiftKg:F1}kg throttle={v.GetManualThrottle():F2} " +
               $" sas={v.IsStabilizationOn()} fc={v.FlightComputer.AttitudeMode}/{v.FlightComputer.AttitudeTrackTarget}" +
               (r.Pods > 0 ? $" pods={r.PodPowerW / 1000:F0}kW liftSpin={r.PodLiftSpin:F2} fold={r.PodFold:F2}" : "") +
               (_mode == "route" && r.Envelopes > 0 ? ReachText(v, r) : ""));

        if (!double.IsNaN(_frameEveryGameS))
        {
            // One sample a real second: that many game seconds at the present warp.
            _gameS += Universe.SimulationSpeed;
            if (_gameS >= _nextFrameGameS)
            {
                _nextFrameGameS = Math.Max(_nextFrameGameS + _frameEveryGameS, _gameS);
                Program.TerminalInterface.Execute("screenshot 1 ui");
            }
        }
        if (_shotKm > 0.0 && v.Orbit.Parent is Celestial shotBody)
        {
            (double sla, double slo) = Autopilot.Where(v, shotBody);
            if (double.IsNaN(_shotRunM)) (_shotRunM, _shotLat, _shotLon) = (_shotKm * 1000.0, sla, slo);
            _shotRunM += Geo.Angle(_shotLat, _shotLon, sla, slo) * shotBody.MeanRadius;
            (_shotLat, _shotLon) = (sla, slo);
            if (_shotRunM >= _shotKm * 1000.0)
            {
                _shotRunM -= _shotKm * 1000.0;
                Program.TerminalInterface.Execute("screenshot 1 ui");
            }
        }
        if (_shotEvery > 0 && run >= _nextShot)
        {
            _nextShot = run + _shotEvery;
            Program.TerminalInterface.Execute("screenshot 1 ui");
            Report($"CAPTURE requested (every {_shotEvery:F0} s) t={run:F0} alt={alt:F0}m gs={gs:F1}m/s simspeed={Universe.SimulationSpeed:F0}");
        }
        else if (_shotEvery <= 0 && (!_shot && run >= 12.0 || !_shot2 && run >= 0.8 * _seconds))
        {
            if (_shot) _shot2 = true;
            _shot = true;
            Program.TerminalInterface.Execute("screenshot 1 ui");
            Report("CAPTURE requested");
        }

        if (run < _seconds) return;
        AirshipControl.Override(v, null);
        double rise = _maxAlt - _startAlt;
        switch (_mode)
        {
            case "rise":
            case "drop":
                Finish(rise > 20.0, $"climbed {rise:F1} m");
                break;
            case "ground":
                Finish(Math.Abs(_groundYawDeg) > 10.0 && Math.Abs(_groundPitchDeg) > 3.0,
                    $"ground handling: full rudder turned it {_groundYawDeg:F1} deg in 10 s, full elevator pitched it {_groundPitchDeg:F1} deg in 30 s, " +
                    $"ground speed at most {_maxGroundSpeed:F1} m/s");
                break;
            case "heavy":
            case "saved":
                Finish(rise < 2.0, $"climbed {rise:F1} m");
                break;
            case "power":
                Finish(_maxGenW > 0.0 && r.DieselKg < _dieselAtStart - 0.1 && r.WaterKg > _waterAtStart + 0.1,
                    $"genset peaked at {_maxGenW / 1000:F0} kW; diesel {_dieselAtStart:F2} -> {r.DieselKg:F2} kg, " +
                    $"water {_waterAtStart:F2} -> {r.WaterKg:F2} kg (expect 1.24 kg water per kg fuel)");
                break;
            case "vent":
                Finish(!double.IsNaN(_ventStartGas) && r.GasKg < _ventStartGas && _minVs < -0.3,
                    $"helium {_ventStartGas:F1} -> {r.GasKg:F1} kg, fastest descent {-_minVs:F2} m/s");
                break;
            case "hover":
                Finish(_trimmed && _frozenSamples == 0 && climb > 10.0 && !v.Situation.IsOnRails(),
                    $"end {climb:F1} m above start, frozen samples {_frozenSamples}");
                break;
            case "cruise":
                Finish(_maxGroundSpeed > 5.0 && _turned > 20.0,
                    $"top speed {_maxGroundSpeed:F1} m/s, turned {_turned:F1} deg right under rudder in {t - _turnStart:F0} s");
                break;
            case "roll":
                Finish(v.IsStabilizationOn() && _maxBank > 3.0 && _endBankMax < 1.0,
                    $"stability assist {(v.IsStabilizationOn() ? "on" : "off")}; E rolled it {_maxBank:F1} deg right, " +
                    $"it swung back {_overshootBank:F1} deg past level and held within {_endBankMax:F2} deg over the last 20 s at {gs:F1} m/s");
                break;
            case "rollfree":
                Finish(_maxBank > 3.0, $"control run, stability assist off: E rolled it {_maxBank:F1} deg right, " +
                    $"it swung back {_overshootBank:F1} deg past level, within {_endBankMax:F2} deg over the last 20 s");
                break;
            case "gust":
                Finish(true, $"control run, stability assist off: the gust swung it {_kickTurn:F1} deg, it ends " +
                    $"{_netTurn:F2} deg from where it started");
                break;
            case "sas":
                Finish(_sasOn && v.IsStabilizationOn() && _kickTurn > 3.0 && Math.Abs(_netTurn) < 2.0 && Math.Abs(_driftTurn) < 2.0,
                    $"stability assist {(v.IsStabilizationOn() ? "on" : "off")}; the gust swung it {_kickTurn:F1} deg off, " +
                    $"it ends {_netTurn:F2} deg from the held heading, drifting {_driftTurn:F2} deg in the last 20 s at {gs:F1} m/s");
                break;
            case "gear":
                Finish(LandingGear.Wanted(v) && v.Situation.HasAnyContact() && Math.Abs(Tilt(v, v.Orbit.StateVectors.PositionCci.Normalized())) < 5.0,
                    $"gear {(LandingGear.Wanted(v) ? "down" : "up")}, {v.Situation}, {climb:F2} m from the start height (lowest {_minClimb:F2} m), " +
                    $"pitch {Tilt(v, v.Orbit.StateVectors.PositionCci.Normalized()):F1} deg");
                break;
            case "fly":
            case "ceiling":
                Finish(true, "free flight, still yours");
                break;
            case "route":
            {
                Autopilot.State ap = Autopilot.For(set);
                Finish(ap.Status == "arrived", $"autopilot: {ap.Status}");
                break;
            }
            case "vtol":
                Finish(_liftoffClimb > 20.0 && _stowed && r.PodFold >= 1.0 && _maxForward > 5.0,
                    $"lifted {_liftoffClimb:F1} m on the rotors, tilted to cruise at {_stowSpeed:F1} m/s, " +
                    $"top speed {_maxForward:F1} m/s nose first on the propellers, lift blades {r.PodFold * 100:F0}% folded");
                break;
            case "hybrid":
                Finish(_transitioned && climb > 20.0 && gs > 10.0,
                    $"end {climb:F1} m up at {gs:F1} m/s on wings, top speed {_maxGroundSpeed:F1} m/s");
                break;
            default:
                Finish(false, $"unknown mode {_mode}");
                break;
        }
    }

    private static void Script(Vehicle v, AirshipControl.Settings set, AirshipPrepareHook.Reading r,
        double t, double run, double climb, double gs)
    {
        switch (_mode)
        {
            case "ground":
            {
                // 5-15 s full right rudder, 35-65 s full up elevator, ground handling forced.
                set.FansOn = true;
                set.GeneratorsOn = true;
                set.PusherModePick = PusherMode.Ground;
                // A hybrid too heavy to float on its gas: lighten it from the cryotank until it is
                // a hair light, as it would be with the fuel burned off or the load set down.
                if (!_lightened && run >= 1.0 && r.NetLiftKg < 0.0)
                {
                    _lightened = true;
                    double drop = -r.NetLiftKg + 0.005 * r.TotalMassKg;
                    ForEach(v, p => TankPart.Find(p) == TankSpec.CryoHydrogen, p =>
                    {
                        double have = TankPart.Kg(p, TankSpec.CryoHydrogen), take = Math.Min(have, drop);
                        TankPart.SetKg(p, TankSpec.CryoHydrogen, have - take);
                        drop -= take;
                    });
                    Report($"GROUND lightened by {-r.NetLiftKg + 0.005 * r.TotalMassKg - drop:F0} kg of liquid hydrogen");
                }
                double3 upG = v.Orbit.StateVectors.PositionCci.Normalized();
                double3 f = Forward(v);
                double3 flat = (f - double3.Dot(f, upG) * upG).NormalizeOrZero();
                if (run >= 5.0 && _groundStartFlat.LengthSquared() < 0.5) _groundStartFlat = flat;
                if (run >= 35.0 && double.IsNaN(_groundPitchStart)) _groundPitchStart = Tilt(v, upG);
                if (run >= 5.0 && run < 15.0)
                {
                    AirshipControl.Override(v, new AirshipControl.Command(0.0, 1.0, 0.0, 0.0));
                    double s2 = double3.Dot(double3.Cross(_groundStartFlat, flat), upG);
                    _groundYawDeg = Math.Atan2(s2, double3.Dot(_groundStartFlat, flat)) * 180.0 / Math.PI;
                }
                else if (run >= 35.0 && run < 65.0)
                {
                    AirshipControl.Override(v, new AirshipControl.Command(0.0, 0.0, 1.0, 0.0));
                    _groundPitchDeg = Tilt(v, upG) - _groundPitchStart;
                }
                else AirshipControl.Override(v, null);
                _maxGroundSpeed = Math.Max(_maxGroundSpeed, gs);
                var units = new List<string>();
                ForEach(v, PusherPropPart.Is, p => units.Add($"{PusherPropPart.Push(p):F2}@{PusherPropPart.SwingDeg(p):F0}"));
                Report($"GROUND mode={set.PusherModeActive} yaw={_groundYawDeg:F1} pitch={_groundPitchDeg:F1} rudder={set.RudderShown:F2} " +
                       $"elev={set.ElevatorShown:F2} pushers={string.Join(" ", units)} podW={r.PodPowerW / 1000:F0}kW sit={v.Situation}");
                break;
            }
            case "drop":
                if (run >= 3.0 && !set.DumpOpen)
                {
                    set.DumpOpen = true;
                    Report("DUMP water");
                }
                break;

            case "power":
                if (!_trimmed && climb > 30.0 && r.AirDensity > 0.0)
                {
                    _trimmed = true;
                    SetNeutral(v, r.AirDensity, 1.0);
                    _dieselAtStart = r.DieselKg;
                    _waterAtStart = r.WaterKg;
                    set.FansOn = true;
                    set.GeneratorsOn = true;
                    Report($"POWER on with {r.DieselKg:F2} kg diesel, {r.WaterKg:F2} kg water");
                }
                if (_trimmed)
                {
                    AirshipControl.Override(v, new AirshipControl.Command(1.0, 0.0, 0.0, 0.0));
                    _maxGenW = Math.Max(_maxGenW, r.GeneratorW);
                }
                break;

            case "roll":
            case "rollfree":
                if (!_trimmed && climb > 30.0 && r.AirDensity > 0.0)
                {
                    _trimmed = true;
                    _trimTime = t;
                    SetNeutral(v, r.AirDensity, 1.0);
                }
                if (_trimmed)
                {
                    set.FansOn = true;
                    double since = t - _trimTime;
                    if (_mode == "roll" && since > 10.0 && !v.IsStabilizationOn() && !_sasOn)
                    {
                        _sasOn = true;
                        set.TestStabilityOn = true;
                        Report($"SAS on at {gs:F1} m/s");
                    }
                    // Full E for 4 s, then hands off.
                    bool held = since > 20.0 && since < 24.0;
                    double bank = BankRightDeg(v);
                    if (held) _maxBank = Math.Max(_maxBank, bank);
                    if (since >= 24.0) _overshootBank = Math.Max(_overshootBank, -bank);
                    if (run > _seconds - 20.0) _endBankMax = Math.Max(_endBankMax, Math.Abs(bank));
                    Report($"BANK {bank:F2} deg{(held ? " (E held)" : "")}");
                    AirshipControl.Override(v, new AirshipControl.Command(1.0, 0.0, 0.0, 0.0, held ? 1.0 : 0.0));
                }
                break;

            case "sas":
            case "gust":
                if (!_trimmed && climb > 30.0 && r.AirDensity > 0.0)
                {
                    _trimmed = true;
                    _trimTime = t;
                    SetNeutral(v, r.AirDensity, 1.0);
                    _lastHeading = Forward(v);
                }
                if (_trimmed)
                {
                    set.FansOn = true;
                    double since = t - _trimTime;
                    double3 now = Forward(v);
                    double turn = RightTurnDeg(_lastHeading, now, v.Orbit.StateVectors.PositionCci.Normalized());
                    _lastHeading = now;
                    if (!_sasOn && since > 10.0)
                    {
                        _sasOn = true;
                        Report($"SAS on at {gs:F1} m/s");
                    }
                    // "gust" is the control run: the same gust with stability assist left off.
                    if (_sasOn && !_sasStuck)
                    {
                        if (_mode == "gust" || v.IsStabilizationOn()) _sasStuck = since > 15.0;
                        else set.TestStabilityOn = true;
                        if (_sasStuck) Report($"HOLD from here: stability assist {v.IsStabilizationOn()} at {since:F0} s");
                    }
                    // A gust: full right rudder for 5 s that the heading hold is not told about. It
                    // must steer back to the heading it captured when it came on.
                    bool kick = since > 20.0 && since < 25.0;
                    set.TestGust = kick ? 1.0 : 0.0;
                    if (_sasStuck) _netTurn += turn;
                    if (kick) _kickTurn = Math.Max(_kickTurn, _netTurn);
                    if (run > _seconds - 20.0) _driftTurn += turn;
                    AirshipControl.Override(v, new AirshipControl.Command(1.0, 0.0, 0.0, 0.0));
                }
                break;

            case "hover":
            case "cruise":
                if (!_trimmed && climb > 30.0 && r.AirDensity > 0.0)
                {
                    _trimmed = true;
                    _trimTime = t;
                    SetNeutral(v, r.AirDensity, 1.0);
                }
                if (_mode == "cruise" && _trimmed)
                {
                    set.FansOn = true;
                    double cruiseEnd = (_seconds - (_trimTime - _flyStart)) * 2.0 / 3.0;
                    if (t - _trimTime < cruiseEnd)
                    {
                        AirshipControl.Override(v, new AirshipControl.Command(1.0, 0.0, 0.0, 0.0));
                        _maxGroundSpeed = Math.Max(_maxGroundSpeed, gs);
                    }
                    else
                    {
                        if (double.IsNaN(_turnStart))
                        {
                            _turnStart = t;
                            _lastHeading = Forward(v);
                            Report($"TURN starting at {gs:F1} m/s");
                        }
                        // Summed sample by sample, so a turn past 180 degrees does not wrap.
                        double3 now = Forward(v);
                        _turned += RightTurnDeg(_lastHeading, now, v.Orbit.StateVectors.PositionCci.Normalized());
                        _lastHeading = now;
                        AirshipControl.Override(v, new AirshipControl.Command(1.0, 1.0, 0.0, 0.0));
                    }
                }
                break;

            case "vent":
                if (double.IsNaN(_ventStartGas) && climb > 30.0)
                {
                    _ventStartGas = r.GasKg;
                    set.VentOpen = true;
                    Report($"VENT open at {climb:F0} m with {r.GasKg:F1} kg");
                }
                if (!double.IsNaN(_ventStartGas))
                    _minVs = Math.Min(_minVs, double3.Dot(v.GetSurfaceVelocityCci(), v.Orbit.StateVectors.PositionCci.Normalized()));
                break;

            case "gear":
                if (!_stowed && run >= 1.0)
                {
                    _stowed = true;
                    Report($"GEAR down on {LandingGear.Set(v, true)} unit(s)");
                }
                if (!_trimmed && run >= 8.0 && r.AirDensity > 0.0)
                {
                    _trimmed = true;
                    SetNeutral(v, r.AirDensity, 0.97);
                    Report("GEAR heavy by 3%: settling");
                }
                // Then the suspension settings: kneel to half height, then a stiffer spring.
                if (run >= 30.0 && set.GearRideHeight > 0.5)
                {
                    set.GearRideHeight = 0.5;
                    Report("GEAR ride height 50%");
                }
                if (run >= 45.0 && set.GearStiffnessKNPerM < 400.0)
                {
                    set.GearStiffnessKNPerM = 400.0;
                    Report("GEAR spring 400 kN/m");
                }
                Report($"GEAR {LandingGear.Describe(v)}");
                _minClimb = Math.Min(_minClimb, climb);
                break;

            case "fly":
            case "ceiling":
            case "route":
                // Hands-on: generators on once, motors off and throttle at zero, so the craft rises
                // on its gas alone; the motors and keys are the pilot's. Nothing is overridden.
                // (Running the lift rotors from the start carried it far past its ceiling, venting
                // helium it never got back.)
                if (!_stowed && r.TotalMassKg > 0.0)
                {
                    _stowed = true;
                    // Cells 95% full, helium and a fifth hydrogen; then water in
                    // the trim tanks until the craft is 2% light, split so it adds no pitch, and less
                    // gas only if the tanks cannot take enough. From the live mass: Setup's
                    // v.TotalMass can lag a freshly built craft. Climbing vents hydrogen only.
                    var trims = new List<(Part Part, TankSpec Spec, double Along)>();
                    ForEach(v, p => TankPart.Find(p)?.Trim == true, p => trims.Add((p, TankPart.Find(p)!,
                        double3.Dot(p.PositionVehicleAsmb - r.BuoyancyCentreAsmb, r.HullAxisAsmb))));
                    double water = 0.0, capacity = 0.0;
                    foreach (var tk in trims)
                    {
                        water += TankPart.Kg(tk.Part, tk.Spec);
                        capacity += tk.Spec.CapacityKg;
                    }
                    double dry = r.TotalMassKg - r.GasKg - water;
                    // 95% full: room for the gas to swell for about 400 m before any vents.
                    (double he, double h2) = EnvelopeMath.FillKg(r.HullVolumeM3, 0.95 * r.AirDensity);
                    double lift = EnvelopeMath.DisplacedAirKg(he, h2);
                    double wanted = Math.Clamp(lift / 1.02 - dry - he - h2, 0.0, capacity);
                    if (trims.Count == 2)
                    {
                        // Inversely to each tank's arm, so their moments about the lift cancel.
                        double a0 = Math.Abs(trims[0].Along), a1 = Math.Abs(trims[1].Along);
                        double share0 = a0 + a1 > 0.0 ? a1 / (a0 + a1) : 0.5;
                        double w0 = Math.Min(wanted * share0, trims[0].Spec.CapacityKg);
                        double w1 = Math.Min(wanted - w0, trims[1].Spec.CapacityKg);
                        TankPart.SetKg(trims[0].Part, trims[0].Spec, w0);
                        TankPart.SetKg(trims[1].Part, trims[1].Spec, w1);
                        wanted = w0 + w1;
                    }
                    else wanted = 0.0;
                    (double nhe, double nh2) = EnvelopeMath.NeutralMixKg(r.HullVolumeM3, dry + wanted, r.AirDensity, 1.02);
                    if (!double.IsNaN(nhe) && nhe < he) (he, h2) = (nhe, nh2);
                    double hv = r.HullVolumeM3;
                    ForEach(v, EnvelopePart.Is, p =>
                    {
                        EnvelopePart.SetGasKg(p, he * EnvelopePart.VolumeM3(p) / hv);
                        EnvelopePart.SetHydrogenKg(p, h2 * EnvelopePart.VolumeM3(p) / hv);
                    });
                    Report($"FLY: helium {he:F0} kg, hydrogen {h2:F0} kg, trim water {wanted:F0} kg: 2% light, " +
                           $"cells {EnvelopeMath.DisplacedAirKg(he, h2) / Math.Max(1.0, hv * r.AirDensity) * 100:F0}% full");
                    // Motors on at zero throttle: nothing turns until the pilot or the venting
                    // guard asks, and the guard needs them to hold the craft under full cells.
                    set.GeneratorsOn = true;
                    set.FansOn = true;
                    AirshipControl.SetThrottle(v, 0f);
                    Report("FLY: generators and motors on, throttle 0; the keys are yours");
                }
                // "route": at 10 s, a destination 6 km inland (west) and the autopilot engaged; it
                // must arrive within the run. Logged each second: its status.
                // gas=F once it rests on its gear: dropped in already loaded, the 5 m fall at spawn
                // hit the ground hard enough to break lift pods off.
                // fuel=F: diesel and hydrogen tanks cut to that share, the weight made up in water,
                // so a short run can test a trip too long for its fuel.
                if (_mode == "route" && _fuelShare < 1.0 && !_fuelCut && run >= 6.0)
                {
                    _fuelCut = true;
                    double cut = 0.0;
                    ForEach(v, p => TankPart.Find(p) is not null, p =>
                    {
                        TankSpec t = TankPart.Find(p)!;
                        if (t.Contents is not ("diesel" or "hydrogen")) return;
                        double kg = TankPart.Kg(p, t);
                        TankPart.SetKg(p, t, _fuelShare * kg);
                        cut += (1.0 - _fuelShare) * kg;
                    });
                    double water = cut;
                    ForEach(v, p => TankPart.Find(p) is not null, p =>
                    {
                        TankSpec t = TankPart.Find(p)!;
                        if (t.Contents != "water" || water <= 0.0) return;
                        double have = TankPart.Kg(p, t), add = Math.Min(water, t.CapacityKg - have);
                        TankPart.SetKg(p, t, have + add);
                        water -= add;
                    });
                    Report($"LOAD: fuel cut to {_fuelShare:P0}, {cut:F0} kg, made up in water ({cut - water:F0} kg)");
                }
                if (_mode == "route" && _gasShare < 1.0 && !_loaded && run >= 6.0)
                {
                    _loaded = true;
                    ForEach(v, EnvelopePart.Is, p =>
                    {
                        EnvelopePart.SetGasKg(p, _gasShare * EnvelopePart.GasKg(p, r.AirDensity));
                        EnvelopePart.SetHydrogenKg(p, _gasShare * EnvelopePart.HydrogenKg(p, r.AirDensity));
                    });
                    Report($"LOAD: gas cut to {_gasShare:P0} on the ground");
                }
                if (_mode == "route" && v.Orbit.Parent is Celestial routeBody)
                {
                    Autopilot.State ap = Autopilot.For(set);
                    if (!ap.HasDestination && run >= 10.0)
                    {
                        (double la, double lo) = Autopilot.Where(v, routeBody);
                        LiftReach reach = LiftReach.Of(v, r, Math.Max(gs, AirshipPrepareHook.CruiseMps(r, set)));
                        double dla = double.IsNaN(_destLat) ? la : _destLat, dlo = double.IsNaN(_destLat) ? lo - 0.06 : _destLon;
                        Autopilot.SetDestination(ap, routeBody, la, lo, dla, dlo, reach);
                        ap.OnwardM = OnwardM(routeBody, dla, dlo);
                        ap.Locked = true;
                        Report($"ROUTE destination {dla:F4}, {dlo:F4} from {la:F4}, {lo:F4}; reach: land up to {reach.LandMaxM:F0} m, " +
                               $"cross up to {reach.CrossMaxM:F0} m, vent line {reach.VentLineM:F0} m at {reach.CruiseMps:F0} m/s; " +
                               $"inputs: mass {r.TotalMassKg:F0} kg, gas {r.GasKg:F0} kg, displaced {r.PressureHeightDensity * r.HullVolumeM3:F0} kg, " +
                               $"pods {r.Pods}, generators rated {r.GeneratorRatedW / 1000:F0} kW, aero {r.AeroLiftPerQM2:F1} m2 at {r.MaxTrimDeg:F1} deg trim limit, cruise estimate {r.CruiseEstimateMps:F1} m/s");
                    }
                    if (ap.HasDestination && ap.Planning is null && !ap.Engaged && ap.Status != "arrived")
                    {
                        ap.Engaged = true;
                        if (_frames > 0 && double.IsNaN(_frameEveryGameS))
                        {
                            (double fla, double flo) = Autopilot.Where(v, routeBody);
                            double tripM = Autopilot.RemainingM(routeBody, fla, flo, ap.Route, 0) + ap.OnwardM;
                            double mps = FuelPlan.Advise(v, r, set, tripM, 0.0).SpeedMps;
                            _frameEveryGameS = tripM / Math.Max(mps, 1.0) * FramesTimeSlack / _frames;
                            Report($"FRAMES {_frames} over about {tripM / 1000.0:F0} km at {mps:F0} m/s: one every {_frameEveryGameS:F1} game s");
                        }
                        Report($"ROUTE engaged: {ap.Status}; {ap.Route.Count} legs: " +
                               string.Join(" ", ap.Route.Select(w => $"({w.Lat:F3},{w.Lon:F3})")));
                    }
                    if (ap.Engaged && !_warped && _warp > 1.0)
                    {
                        _warped = true;
                        Program.TerminalInterface.Execute($"simspeed {_warp.ToString(CultureInfo.InvariantCulture)}");
                        Report($"WARP requested x{_warp}");
                    }
                    Report($"ROUTE {ap.Status} [{ap.Takeoff}]");
                    if (ap.Status == "arrived" && _stops.Count > 0)
                    {
                        (double la, double lo) = Autopilot.Where(v, routeBody);
                        (double nla, double nlo) = _stops.Dequeue();
                        Autopilot.SetDestination(ap, routeBody, la, lo, nla, nlo, LiftReach.Of(v, r, Math.Max(gs, AirshipPrepareHook.CruiseMps(r, set))));
                        ap.OnwardM = OnwardM(routeBody, nla, nlo);
                        Report($"ROUTE stop reached at {la:F4}, {lo:F4}; on to {nla:F4}, {nlo:F4}");
                    }
                    else if (ap.Status == "arrived") _seconds = Math.Min(_seconds, run);
                }
                // "ceiling": then full power on the propellers, which must not move the gauge's ceiling.
                if (_mode == "ceiling" && run >= 30.0 && !set.FansOn)
                {
                    set.FansOn = true;
                    set.FanTiltDeg = 0.0;
                    set.PodTiltSet = true;
                    AirshipControl.SetThrottle(v, 1f);
                    Report("CEILING: motors on, pods to cruise, full throttle");
                }
                break;

            case "vtol":
            {
                set.FansOn = true;
                set.GeneratorsOn = true;
                double3 up = v.Orbit.StateVectors.PositionCci.Normalized();
                double vs = double3.Dot(v.GetSurfaceVelocityCci(), up);
                if (!_stowed && (climb >= 50.0 || run >= _seconds / 2.0))
                {
                    // Leaving vertical lift mode is all it takes: the lift rotors spin down and fold.
                    _stowed = true;
                    _stowSpeed = gs;
                    SetNeutral(v, Math.Max(r.AirDensity, 1e-6), 1.0);
                    set.FanTiltDeg = 0.0;
                    Report($"TILT to cruise at {climb:F0} m; lift rotors should fold on their own");
                }
                if (_stowed)
                {
                    // A heavy hybrid flies on its hull's lift once the rotors fold: hold about 150 m
                    // up with the nose-up trim.
                    set.PitchTrimDeg = Math.Clamp(0.05 * (150.0 - climb) - 2.0 * vs, -6.0, AirshipControl.PitchTrimMaxDeg);
                    _maxForward = Math.Max(_maxForward, double3.Dot(v.GetSurfaceVelocityCci(), Forward(v)));
                    AirshipControl.Override(v, new AirshipControl.Command(1.0, 0.0, 0.0, 0.0));
                    break;
                }
                set.FanTiltDeg = 90.0;
                _liftoffClimb = Math.Max(_liftoffClimb, climb);
                // Climb at 2 m/s; at 50 m the pods start tilting to cruise. Proportional plus a
                // running integral (one step per sample, a second apart), so it finds whatever
                // throttle this craft's rotors and heaviness need.
                double targetVs = 2.0;
                if (r.PodFold <= 0.0) _liftIntegral = Math.Clamp(_liftIntegral + 0.03 * (targetVs - vs), 0.0, 1.0);
                double throttle = r.PodFold > 0.0 ? 0.0 : Math.Clamp(_liftIntegral + 0.1 * (targetVs - vs), 0.0, 1.0);
                AirshipControl.Override(v, new AirshipControl.Command(throttle, 0.0, 0.0, 0.0));
                break;
            }

            case "hybrid":
                set.FansOn = true;
                AirshipControl.Override(v, new AirshipControl.Command(1.0, 0.0, 0.0, 0.0));
                _maxGroundSpeed = Math.Max(_maxGroundSpeed, gs);
                if (!_transitioned)
                {
                    set.FanTiltDeg = 60.0;
                    if (climb > 40.0)
                    {
                        _transitioned = true;
                        set.FanTiltDeg = 0.0;
                        set.PitchTrimDeg = 6.0;
                        Report($"TRANSITION to wing-borne at {climb:F0} m, {gs:F1} m/s");
                    }
                }
                break;
        }
    }

    /// <summary>
    /// Distance from the planet's centre, m. Only differences are used. KSA's barometric altitude
    /// jumped by hundreds of metres mid-flight on a steady craft, so climb is measured geometrically.
    /// </summary>
    private static double Height(Vehicle v) => v.Orbit.StateVectors.PositionCci.Length();

    /// <summary>Envelope nose angle above the horizon, in degrees: 0 is level, 90 is standing on its tail.</summary>
    private static double Tilt(Vehicle v, double3 upCci)
    {
        double3 f = Forward(v);
        return Math.Asin(Math.Clamp(double3.Dot(f, upCci), -1.0, 1.0)) * 180.0 / Math.PI;
    }

    /// <summary>The first envelope's nose direction in Cci.</summary>
    private static double3 Forward(Vehicle v) => EnvelopeAxis(v, double3.UnitX);

    /// <summary>One of the first envelope's axes in Cci.</summary>
    private static double3 EnvelopeAxis(Vehicle v, double3 axis)
    {
        ReadOnlySpan<Part> parts = v.Parts.Parts;
        for (int i = 0; i < parts.Length; i++)
            if (EnvelopePart.Is(parts[i]))
                return axis.Transform(parts[i].Asmb2VehicleAsmb).Transform(v.Body2Cce)
                    .Transform(v.Parent.GetCci2Cce().Inverse());
        return double3.Zero;
    }

    /// <summary>Bank, degrees, positive with the right side down.</summary>
    private static double BankRightDeg(Vehicle v)
    {
        double3 up = v.Orbit.StateVectors.PositionCci.Normalized();
        double3 left = double3.Cross(EnvelopeAxis(v, double3.UnitZ), Forward(v));
        return Math.Asin(Math.Clamp(double3.Dot(up, left), -1.0, 1.0)) * 180.0 / Math.PI;
    }

    /// <summary>Clockwise heading change seen from above, degrees.</summary>
    private static double RightTurnDeg(double3 from, double3 to, double3 up)
    {
        double3 a = (from - double3.Dot(from, up) * up).Normalized();
        double3 b = (to - double3.Dot(to, up) * up).Normalized();
        return -Math.Atan2(double3.Dot(double3.Cross(a, b), up), double3.Dot(a, b)) * 180.0 / Math.PI;
    }

    private static string ReachText(Vehicle v, AirshipPrepareHook.Reading r)
    {
        LiftReach k = LiftReach.Of(v, r, AirshipPrepareHook.CruiseMps(r, AirshipControl.For(v)));
        return $" reach land={k.LandMaxM:F0} cross={k.CrossMaxM:F0} vent={k.VentLineM:F0} rhoP={r.PressureHeightDensity:F4} " +
               $"displaced={r.PressureHeightDensity * r.HullVolumeM3:F0} pods={r.Pods}";
    }

    private static void Finish(bool pass, string why)
    {
        Report($"{(pass ? "PASS" : "FAIL")} {why}");
        Report("END");
        _phase = Phase.Done;
        PartStore.Flush(force: true);
        if (_keepOpen) return;
        try
        {
            Program.Instance.RequestExit(0);
        }
        catch (Exception e)
        {
            Log.Warn($"could not request exit: {e.Message}");
        }
    }
}
