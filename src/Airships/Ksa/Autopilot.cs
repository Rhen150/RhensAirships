using Airships.Sim;
using System.Runtime.CompilerServices;
using Brutal.Numerics;
using KSA;

namespace Airships;

/// <summary>Positions on a body in latitude and longitude, degrees, and great circles between them.</summary>
internal static class Geo
{
    public static double Wrap(double lon) => ((lon + 540.0) % 360.0) - 180.0;

    private const double Rad = Math.PI / 180.0;

    /// <summary>The point a great-circle angle (radians) away on a bearing (degrees from north).</summary>
    public static (double Lat, double Lon) Destination(double latDeg, double lonDeg, double bearingDeg, double angle)
    {
        double la = latDeg * Rad, lo = lonDeg * Rad, b = bearingDeg * Rad;
        double la2 = Math.Asin(Math.Sin(la) * Math.Cos(angle) + Math.Cos(la) * Math.Sin(angle) * Math.Cos(b));
        double lo2 = lo + Math.Atan2(Math.Sin(b) * Math.Sin(angle) * Math.Cos(la), Math.Cos(angle) - Math.Sin(la) * Math.Sin(la2));
        return (la2 / Rad, Wrap(lo2 / Rad));
    }

    /// <summary>Great-circle angle between two points, radians.</summary>
    public static double Angle(double lat1, double lon1, double lat2, double lon2)
    {
        double a = Math.Sin((lat2 - lat1) * Rad / 2.0), b = Math.Sin(Wrap(lon2 - lon1) * Rad / 2.0);
        double h = a * a + Math.Cos(lat1 * Rad) * Math.Cos(lat2 * Rad) * b * b;
        return 2.0 * Math.Asin(Math.Min(1.0, Math.Sqrt(h)));
    }

    /// <summary>Initial bearing from the first point to the second, degrees from north, clockwise.</summary>
    public static double Bearing(double lat1, double lon1, double lat2, double lon2)
    {
        double la1 = lat1 * Rad, la2 = lat2 * Rad, dl = Wrap(lon2 - lon1) * Rad;
        double y = Math.Sin(dl) * Math.Cos(la2), x = Math.Cos(la1) * Math.Sin(la2) - Math.Sin(la1) * Math.Cos(la2) * Math.Cos(dl);
        return (Math.Atan2(y, x) / Rad + 360.0) % 360.0;
    }

    /// <summary>
    /// Ground height above sea level, metres. Bicubic: the bilinear sample read Tehachapi ground
    /// 110 m low and an autopilot flew into it.
    ///
    /// KSA's terrain height is measured from the body's mean sphere. On a round Earth that is sea
    /// level; with the OblateEarth mod, sea level is an ellipsoid up to 14 km off the sphere, and
    /// the barometric altitude this is compared with is measured from it. So the sea level's
    /// offset is subtracted, asked from OblateEarth.SeaLevel by reflection (0 without the mod).
    /// </summary>
    public static double Ground(Celestial body, double lat, double lon)
    {
        double3 dir = body.GetDirCcfFromLatLon(lat, lon);
        return body.GetTerrainHeightFromDirCcf(dir, accurate: true) - SeaLevelOffset(body, dir);
    }

    private static Func<object, double3, double>? _seaLevel;
    private static bool _seaLevelLooked;

    private static double SeaLevelOffset(Celestial body, double3 dirCcf)
    {
        if (!_seaLevelLooked)
        {
            _seaLevelLooked = true;
            try
            {
                Type? t = AppDomain.CurrentDomain.GetAssemblies()
                    .FirstOrDefault(a => a.GetName().Name == "OblateEarth")?.GetType("OblateEarth.SeaLevel");
                _seaLevel = t?.GetMethod("OffsetM")?.CreateDelegate<Func<object, double3, double>>();
                if (_seaLevel is not null) Log.Info("OblateEarth found: ground heights are measured from its sea level");
            }
            catch (Exception e)
            {
                Log.Warn($"OblateEarth's sea level could not be bound: {e.Message}");
            }
        }
        return _seaLevel?.Invoke(body, dirCcf) ?? 0.0;
    }
}

/// <summary>
/// Flies the craft to a destination picked on the Airship map.
///
/// - Route: planned on a background thread over a 200 x 200 grid of KSA's height map covering
///   start and destination with room either side: A* through cells the craft can cross without
///   venting (ground at least RangeMap.ClearanceM under the height where its cells fill, or sea),
///   then cut to the fewest legs that still keep to those cells. With no such route it flies
///   straight and says so.
/// - Steering: rudder toward the bearing of the next leg's end, with the yaw rate damped. The
///   pilot's own A/D still wins while held.
/// - Height: the elevators trim the nose to hold 300 m over the ground, looking along the route
///   up to <see cref="ProfileAheadM"/> and climbing early enough to reach each rise at
///   a share of the climb gradient it has seen this craft manage (Settings.ClimbGradientSeen); never above 80 m under the height where helium would start to
///   vent (the venting guard is still there above that). Looking only 8 km ahead along the
///   current leg, a loaded craft began its climb too late for a ridge and needed the rotors.
/// - Power: pods to cruise, motors on, gear up; on arrival (within 1.5 km) the throttle goes to
///   zero and the autopilot lets go. Full throttle while the fuel reaches the destination flat out;
///   otherwise it holds the speed that just reaches it (FuelPlan), but never slower than it needs
///   to hold height over the ground ahead. The throttle follows that speed by feedback.
///   Flat out all the way, AirshipTest11 ran dry 1,190 km short of New York and sank to the ground.
/// - Takeoff: a craft heavier than its gas, too slow for its hull and wings to carry the rest,
///   climbs on its lift rotors to <see cref="TakeoffAglM"/> over the ground before tilting the
///   pods to cruise, and goes back to the rotors if it sinks under <see cref="LowAglM"/> while
///   still that slow. Tilting to cruise at once from the ground sank a loaded craft into the
///   hills while it gathered speed, and the impact broke lift pods off.
/// - Terrain escape: under <see cref="EscapeAglM"/> over the ground at any speed, back to the
///   lift rotors until <see cref="TakeoffAglM"/>. On hull lift a loaded craft climbs 1 to 1.5 m/s,
///   less once its cells fill and it vents, and rising ground outran it into a hillside.
/// </summary>
internal static class Autopilot
{
    public const double ArriveM = 1500.0, WaypointM = 1000.0;
    public const double TerrainMarginM = 300.0, LookAheadM = 8000.0, UnderFullCellsM = 80.0, UnderH2FullM = 30.0;

    /// <summary>How far along the route the height profile looks, m, and its sample spacing.</summary>
    public const double ProfileAheadM = 40000.0, ProfileStepM = 500.0;

    /// <summary>
    /// The share of the climb gradient it has seen (Settings.ClimbGradientSeen) the profile plans
    /// for, so it starts early; and how fast that estimate follows what it sees.
    /// </summary>
    private const double ProfileGradientShare = 0.75, GradientLearnPerS = 0.02, CruiseLearnPerS = 0.01;

    /// <summary>The profile is worked out again after this much ground, m, or a new leg.</summary>
    private const double ProfileEveryM = 300.0;
    private const double HeadingFullDeg = 15.0, YawRateGain = 3.0;
    private const double ClimbGainDegPerM = 0.03, ClimbDampDegPerMps = 1.5;
    /// <summary>Fallback trim limit, degrees, before the craft's own (Reading.MaxTrimDeg) is known.</summary>
    public const double MaxTrimDeg = 6.0;
    public const double MaxSinkMps = 2.0;

    /// <summary>
    /// The rotors' climb is held to what their spin-down lets them stop within RotorOvershootM:
    /// leaving the rotors, the craft keeps rising for about half the spin-down time
    /// (LiftPodSpec.LiftSpinUpS). RotorThrottleGain: how fast their throttle follows a climb error
    /// (per m/s, per second).
    /// </summary>
    public const double RotorOvershootM = 30.0, RotorThrottleGain = 0.05;
    public static double RotorClimbMps => 2.0 * RotorOvershootM / LiftPodSpec.LiftSpinUpS;

    /// <summary>
    /// Lift rotor throttle that carries this shortfall, kg, with the hover margin: rotor thrust goes
    /// as power to the two-thirds, and the motors' power as throttle.
    /// </summary>
    private static double HoverThrottle(AirshipPrepareHook.Reading r)
    {
        AirshipPrepareHook.LiftUnit[] units = r.LiftUnits ?? Array.Empty<AirshipPrepareHook.LiftUnit>();
        double full = units.Sum(x => RotorMath.ThrustN(x.PowerW, x.Efficiency, r.AirDensity, x.DiskM2, 0.0, 0.0)) / 9.80665;
        if (full <= 0.0) return 1.0;
        double need = Math.Max(0.0, -r.NetLiftKg) * LiftReach.HoverMargin;
        return Math.Clamp(Math.Pow(need / full, 1.5), 0.15, 1.0);
    }

    private static double TrimLimit(AirshipPrepareHook.Reading r) => r.MaxTrimDeg > 0.0 ? r.MaxTrimDeg : MaxTrimDeg;
    public const double TakeoffAglM = 150.0, LowAglM = 40.0, EscapeAglM = 80.0, EscapeAheadM = 1500.0;

    /// <summary>
    /// Ground over the hydrogen vent line costs up to this many times its length: in full from
    /// <see cref="VentFullOverM"/> above the line, in proportion below that. What a crossing vents
    /// grows with how far past full cells the craft must climb, not with how long it stays there.
    /// Owner's figure, 50 (was 12, and a flat 4 per km before that): the lift gas burned to cross
    /// is lift lost for the rest of the trip, and a loaded AirshipTest9 went from 3.4 t to 6.5 t
    /// short of floating after venting 250 kg of hydrogen over the Tehachapis.
    /// </summary>
    private const double VentCost = 50.0, VentFullOverM = 300.0;

    /// <summary>
    /// Lift hydrogen short of the flight's start by more than this, kg, and the craft back under
    /// full cells: the autopilot opens the top-up from the cryotanks.
    /// </summary>
    private const double TopUpShortKg = 5.0;

    /// <summary>
    /// How fast the propeller throttle follows the fuel-saving speed, per m/s of error per second,
    /// and the least it goes to.
    /// </summary>
    private const double SpeedThrottleGain = 0.002, MinSpeedThrottle = 0.1;

    /// <summary>
    /// The slow correction's limit either side of the fuel model's throttle, and how fast the
    /// throttle may move, per second of game time.
    /// </summary>
    private const double SpeedTrimMax = 0.25, ThrottleRatePerS = 0.02;

    /// <summary>
    /// It climbs at full throttle with the nose-up trim past this share of its limit, or further
    /// under the height it is holding than this, m.
    /// </summary>
    private const double SpeedClimbTrimShare = 0.9, SpeedClimbOffShare = 0.6, SpeedClimbSlackM = 150.0;

    /// <summary>The pushers start swinging up for lift past this share of the trim limit, and swing this fast, deg/s.</summary>
    private const double LiftTiltFromTrimShare = 0.5, LiftTiltRateDegPerS = 3.0;

    /// <summary>The cruise speed is learned only while the speed changes slower than this, m/s per second.</summary>
    private const double SteadyAccelMps2 = 0.03;

    /// <summary>
    /// How far along the route the lift-gas plan looks for its highest ground, m. The fuel cells
    /// burn about 1.9 kg of hydrogen a kilometre, so 150 km lets them use some 280 kg of lift gas
    /// before a climb that would otherwise vent it.
    /// </summary>
    public const double GasPlanAheadM = 150000.0;

    /// <summary>
    /// Share of what the fuel cells burn per metre at present (generator output, the fuel cell's
    /// kg per joule, the speed) the lift-gas plan counts on, so it starts early enough.
    /// </summary>
    public const double BurnShare = 0.6;

    /// <summary>
    /// The route is planned again after this much ground, m, or this much game time, s (for slow
    /// flight and rotor climbs), or sooner when what the craft can
    /// cross, land on or the vent line has moved by more than the shifts below, m: fuel burned,
    /// gas topped up or vented all change them over a long flight.
    /// </summary>
    public const double ReplanEveryM = 10000.0, ReplanEverySimS = 600.0, ReplanReachShiftM = 100.0, ReplanVentShiftM = 50.0;

    /// <summary>A replanned route replaces the one being flown only if this much shorter, unless the craft's reach has shrunk.</summary>
    private const double ReplanGain = 0.03;

    /// <summary>A straightened leg may cost this much more than the grid path it replaces.</summary>
    private const double LegCostSlack = 0.02;
    private const int GridN = 200;

    /// <summary>
    /// The route's next <see cref="FineAheadM"/> is planned again on cells of at most
    /// <see cref="FineCellM"/> (a 200 x 200 grid over LA to San Jose made them 2.7 km), the rest
    /// on the coarse grid; replanning every kilometre slides the fine stretch along.
    /// </summary>
    private const double FineAheadM = 100000.0, FineCellM = 500.0, FineMarginDeg = 0.15, ShortMarginDeg = 0.3;
    private const int FineGridMax = 400;

    public sealed class State
    {
        public double DestLat = double.NaN, DestLon = double.NaN;
        public List<(double Lat, double Lon)> Route = new();
        public int Leg;
        public bool Engaged;
        /// <summary>Pin locked: a right-click on the map does not move it and Clear is off.</summary>
        public bool Locked;
        public string Status = "";
        public Task<(List<(double, double)> Route, string Status)>? Planning;
        public bool Replanning;
        public double PlannedLat = double.NaN, PlannedLon;
        public LiftReach PlannedReach = LiftReach.None;
        /// <summary>The vent line when the destination was set, m: replans judge high ground by it.</summary>
        public double BaseVentLineM = double.NaN;
        public int Replans;
        public double SimSecondsSincePlan, LastSimDt;
        public long LastStepMs = -1;
        public bool ReachShrank;
        public string LastReplan = "";
        public double TargetAlt = double.NaN;
        public bool OnRotors;
        public double StartLiftH2Kg = double.NaN;
        /// <summary>Lift hydrogen that just fills the cells at the height the route needs next, kg.</summary>
        public double TargetLiftH2Kg = double.NaN;
        public double NeedAltM = double.NaN;
        public double CruiseCeiling = double.PositiveInfinity;
        public double ProfileLat = double.NaN, ProfileLon, ProfileHighest;
        public int ProfileLeg = -1;
        public string Takeoff = "";
        /// <summary>Speed the autopilot holds to save fuel, m/s, or NaN for full throttle.</summary>
        public double SpeedMps = double.NaN;
        public double SpeedThrottle = 1.0, SpeedTrim, LastTrim, LastAirspeed;
        public bool Climbing;
        public FuelPlan.Advice Fuel;
        /// <summary>The planned route's length, m, and its highest ground, m, once surveyed.</summary>
        public Task<(double M, double HighestM)>? Survey;
        public double RouteM = double.NaN, RouteHighestM = double.NaN;
        /// <summary>Distance still to fly past this destination to later stops, m, for the fuel plan.</summary>
        public double OnwardM;

        public bool HasDestination => !double.IsNaN(DestLat);
    }

    private static readonly ConditionalWeakTable<AirshipControl.Settings, State> States = new();

    public static State For(AirshipControl.Settings set) => States.GetValue(set, _ => new State());

    /// <summary>Sets the destination and starts planning a route from where the craft is.</summary>
    public static void SetDestination(State s, Celestial body, double fromLat, double fromLon, double lat, double lon, LiftReach reach)
    {
        s.DestLat = lat;
        s.DestLon = lon;
        s.Route = new List<(double, double)> { (lat, lon) };
        s.Leg = 0;
        s.Status = "planning a route...";
        s.Planning = Task.Run(() => Plan(body, fromLat, fromLon, lat, lon, reach));
        s.Replanning = false;
        if (double.IsNaN(s.BaseVentLineM) || !s.Engaged) s.BaseVentLineM = reach.VentLineM;
        (s.PlannedLat, s.PlannedLon, s.PlannedReach) = (fromLat, fromLon, reach);
    }

    public static void Clear(State s)
    {
        s.DestLat = s.DestLon = double.NaN;
        s.Route.Clear();
        s.Engaged = false;
        s.Status = "";
    }

    /// <summary>The craft's position on its body, degrees.</summary>
    public static (double Lat, double Lon) Where(Vehicle v, Celestial body)
    {
        double3 ccf = v.Orbit.StateVectors.PositionCci.Transform(body.GetCci2Ccf());
        return (Celestial.GetLatitudeFromCcf(ccf), Celestial.GetLongitudeFromCcf(ccf));
    }

    /// <summary>
    /// Once a physics step from the prepare hook: steers and sets power, returns the nose-up trim
    /// to hold height, degrees, or NaN when the autopilot is not flying.
    /// </summary>
    /// <param name="fullCellsAlt">Height above sea level where helium would start to vent, m, or NaN.</param>
    public static double Step(Vehicle v, AirshipControl.Settings set, ref AirshipControl.Command cmd, AirshipPrepareHook.Reading r, double fullCellsAlt)
    {
        double3 hullAxisAsmb = r.HullAxisAsmb;
        State s = For(set);
        if (s.Planning is { IsCompleted: true } p)
        {
            if (s.Replanning)
            {
                // A replan in flight: take it if the craft's reach shrank (the old route may no
                // longer be safe) or it is clearly shorter; otherwise keep flying the old one.
                if (p.IsCompletedSuccessfully && v.Orbit.Parent is Celestial pb)
                {
                    (List<(double, double)> route, string status) = p.Result;
                    (double cla, double clo) = Where(v, pb);
                    double oldM = RemainingM(pb, cla, clo, s.Route, s.Leg), newM = RemainingM(pb, cla, clo, route, 0);
                    if (s.ReachShrank || newM < (1.0 - ReplanGain) * oldM)
                    {
                        s.Route = route;
                        s.Leg = 0;
                        s.Replans++;
                        s.LastReplan = $"replanned ({status})";
                    }
                }
                s.Replanning = false;
                s.ReachShrank = false;
            }
            else
            {
                if (p.IsCompletedSuccessfully)
                {
                    (List<(double, double)> route, string status) = p.Result;
                    s.Route = route;
                    s.Status = status;
                    if (v.Orbit.Parent is Celestial sb)
                    {
                        (double sla, double slo) = Where(v, sb);
                        List<(double, double)> copy = new(route);
                        s.Survey = Task.Run(() => SurveyRoute(sb, sla, slo, copy));
                    }
                }
                else s.Status = $"route planning failed: {p.Exception?.GetBaseException().Message}";
                s.Leg = 0;
            }
            s.Planning = null;
        }
        if (s.Survey is { IsCompleted: true } sv)
        {
            if (sv.IsCompletedSuccessfully) (s.RouteM, s.RouteHighestM) = sv.Result;
            s.Survey = null;
        }
        if (!s.Engaged || !s.HasDestination || v.Orbit.Parent is not Celestial body)
        {
            set.LiftThrottleAuto = double.NaN;
            set.PusherLiftTiltDeg = 0.0;
            return double.NaN;
        }

        (double lat, double lon) = Where(v, body);
        long nowMs = Environment.TickCount64;
        s.LastSimDt = s.LastStepMs >= 0 ? Math.Min(2.0, (nowMs - s.LastStepMs) / 1000.0 * Universe.SimulationSpeed) : 0.0;
        s.SimSecondsSincePlan += s.LastSimDt;
        s.LastStepMs = nowMs;
        double toDest = Geo.Angle(lat, lon, s.DestLat, s.DestLon) * body.MeanRadius;
        if (toDest < ArriveM)
        {
            s.Engaged = false;
            s.Status = "arrived";
            set.LiftThrottleAuto = double.NaN;
            AirshipControl.SetThrottle(v, 0f);
            return double.NaN;
        }
        while (s.Leg < s.Route.Count - 1 &&
               Geo.Angle(lat, lon, s.Route[s.Leg].Lat, s.Route[s.Leg].Lon) * body.MeanRadius < WaypointM)
            s.Leg++;
        (double wlat, double wlon) = s.Route.Count > 0 ? s.Route[Math.Min(s.Leg, s.Route.Count - 1)] : (s.DestLat, s.DestLon);
        double want = Geo.Bearing(lat, lon, wlat, wlon);

        // Power: cruise on the propellers, unless it is too heavy and slow to fly on its hull yet.
        // Height over the ground: below, and over the next EscapeAheadM along the track, so a steep
        // slope ahead calls the rotors before it is underneath.
        double agl = v.GetRadarAltitude();
        double asl = v.GetBarometricAltitude();
        if (!double.IsFinite(agl)) agl = asl - Math.Max(Geo.Ground(body, lat, lon), 0.0);
        double3 vel = v.GetSurfaceVelocityCci();
        double3 velFlat = vel - double3.Dot(vel, v.Orbit.StateVectors.PositionCci.Normalized()) * v.Orbit.StateVectors.PositionCci.Normalized();
        if (velFlat.Length() > 5.0)
        {
            double3 upC = v.Orbit.StateVectors.PositionCci.Normalized();
            double3 poleC = double3.UnitZ.Transform(body.GetCci2Ccf().Inverse());
            double3 eastC = double3.Cross(poleC, upC).NormalizeOrZero(), northC = double3.Cross(upC, eastC);
            double track = (Math.Atan2(double3.Dot(velFlat, eastC), double3.Dot(velFlat, northC)) * 180.0 / Math.PI + 360.0) % 360.0;
            for (double d = 250.0; d <= EscapeAheadM; d += 250.0)
            {
                (double la, double lo) = Geo.Destination(lat, lon, track, d / body.MeanRadius);
                agl = Math.Min(agl, asl - Geo.Ground(body, la, lo));
            }
        }
        double airspeed = v.GetSurfaceVelocityCci().Length();
        // Hull and wing lift at this speed, plus what the pushers give swung fully up for lift.
        double hullLiftKg = 0.5 * r.AirDensity * airspeed * airspeed * r.AeroLiftPerQM2 / 9.80665 +
            (r.PusherPowerW > 0.0 && airspeed > 5.0
                ? r.PusherPowerW * PusherSpec.Efficiency / airspeed * Math.Sin(PusherSpec.LiftTiltMaxDeg * Math.PI / 180.0) / 9.80665
                : 0.0);
        bool slow = r.Pods > 0 && r.NetLiftKg < 0.0 && hullLiftKg < 0.9 * -r.NetLiftKg;
        // Ground ahead needing more height than the craft can hold level on hull lift (its cruise
        // ceiling): the rotors come in at TakeoffAglM rather than waiting for EscapeAglM.
        bool overCeiling = s.ProfileHighest + RangeMap.ClearanceM > s.CruiseCeiling;
        // Leaving the rotors slow, it sinks while the propellers build speed: climb higher first.
        if (s.OnRotors && agl >= (slow || overCeiling ? TerrainMarginM : TakeoffAglM)) s.OnRotors = false;
        else if (!s.OnRotors && r.Pods > 0 &&
                 ((slow && agl < LowAglM) || agl < (overCeiling ? TakeoffAglM : EscapeAglM))) s.OnRotors = true;
        s.Takeoff = $"radar {v.GetRadarAltitude():F0} m, asl {asl:F0} m, ground {Geo.Ground(body, lat, lon):F0} m, agl {agl:F0} m, hull lift {hullLiftKg:F0} of {-r.NetLiftKg:F0} kg short, pods {r.Pods}, on rotors {s.OnRotors}";
        set.FansOn = true;
        set.FanTiltDeg = s.OnRotors ? AirshipControl.FanTiltMaxDeg : 0.0;
        // On the rotors, their throttle holds a climb of RotorClimbMps (less as the exit height
        // nears) rather than full power: two 900 kW rotors flat out carried a loaded craft 1,600 m
        // past its target and vented most of its hydrogen.
        double vs = double3.Dot(v.GetSurfaceVelocityCci(), v.Orbit.StateVectors.PositionCci.Normalized());
        if (s.OnRotors)
        {
            if (double.IsNaN(set.LiftThrottleAuto)) set.LiftThrottleAuto = HoverThrottle(r) + 0.1;
            double exitAgl = slow || overCeiling ? TerrainMarginM : TakeoffAglM;
            double vsWant = Math.Clamp(2.0 / LiftPodSpec.LiftSpinUpS * (exitAgl + RotorOvershootM - agl), 0.5, RotorClimbMps);
            set.LiftThrottleAuto = Math.Clamp(set.LiftThrottleAuto + RotorThrottleGain * (vsWant - vs) * s.LastSimDt, 0.15, 1.0);
        }
        else set.LiftThrottleAuto = double.NaN;
        // Propellers: full, or following the fuel-saving speed. Slow and heavy (taking off, or
        // back on the rotors) it needs the speed for hull lift, so full then too.
        // Climbing too, judged by the trim: nose most of the way up means it needs the speed.
        // Slowed to 30 m/s a loaded AirshipTest11 held level but could not climb the Grapevine on
        // hull lift, and went back to the rotors three times. Judged by height under the target
        // instead, the 40 m it settles under it in level flight kept it flat out all the way.
        // On past SpeedClimbTrimShare of the trim, off again only under SpeedClimbOffShare, so it
        // does not flick between the two.
        double under = double.IsNaN(s.TargetAlt) ? 0.0 : s.TargetAlt - v.GetBarometricAltitude();
        if (s.LastTrim >= SpeedClimbTrimShare * TrimLimit(r) || under > SpeedClimbSlackM) s.Climbing = true;
        else if (s.LastTrim < SpeedClimbOffShare * TrimLimit(r) && under < SpeedClimbSlackM / 2.0) s.Climbing = false;
        // The throttle the target speed needs by the fuel model (pusher power goes as the throttle
        // cubed), a slow correction on top for what the model misses, and the whole moved no faster
        // than ThrottleRatePerS. A plain integrator on the speed error swung it between 10% and
        // 90%: the hull takes most of a minute to change speed, so the error kept building.
        double throttleWant;
        if (s.OnRotors || slow || s.Climbing || double.IsNaN(s.SpeedMps)) { throttleWant = 1.0; s.SpeedTrim = 0.0; }
        else
        {
            FuelPlan.Model m = FuelPlan.ModelOf(r, set);
            double share = m.FullW > 0.0 ? m.PowerW(s.SpeedMps) / m.FullW : 1.0;
            double ff = Math.Cbrt(Math.Clamp(share, 0.0, 1.0));
            s.SpeedTrim = Math.Clamp(s.SpeedTrim + SpeedThrottleGain * (s.SpeedMps - airspeed) * s.LastSimDt, -SpeedTrimMax, SpeedTrimMax);
            throttleWant = Math.Clamp(ff + s.SpeedTrim, MinSpeedThrottle, 1.0);
        }
        double rate = ThrottleRatePerS * s.LastSimDt;
        s.SpeedThrottle += Math.Clamp(throttleWant - s.SpeedThrottle, -rate, rate);
        AirshipControl.SetThrottle(v, (float)s.SpeedThrottle);
        if (LandingGear.Wanted(v)) LandingGear.Set(v, false);

        // Hydrogen top-up: once it has vented lift hydrogen and is back under full cells (not
        // venting), refill from the cryotanks to the flight's starting amount.
        // Lift gas plan: hold the lift hydrogen at what just fills the cells at the highest height
        // the route needs over the next GasPlanAheadM (or the present height, if higher). More than
        // that the fuel cells burn first, so the climb vents nothing; less, and low enough that the
        // cells have room, the cryotanks top it up. The gas is fuel either way.
        if (double.IsNaN(s.StartLiftH2Kg)) s.StartLiftH2Kg = r.LiftH2Kg;
        bool venting = r.VentHydrogenKgPerS > 0.0 || r.VentHeliumKgPerS > 0.0;
        bool underFull = r.AirDensity > r.PressureHeightDensity * 1.02;
        double targetH2 = s.TargetLiftH2Kg;
        if (double.IsNaN(targetH2))
        {
            set.LiftFuelKg = 0.0;
            if (set.TopUpOpen && (r.LiftH2Kg >= s.StartLiftH2Kg || venting)) set.TopUpOpen = false;
        }
        else
        {
            set.LiftFuelKg = Math.Max(0.0, r.LiftH2Kg - targetH2);
            if (set.TopUpOpen && (r.LiftH2Kg >= targetH2 || venting || s.Fuel.Slowed)) set.TopUpOpen = false;
            // Not while short of fuel: the cryotanks are the fuel cells' hydrogen too. Slowed to
            // 27 m/s, AirshipTest11 bobbed 100 m about full cells, topping up low and venting high,
            // and the cycle burned through its fuel in 60 km.
            else if (!set.TopUpOpen && !venting && underFull && r.CryoHydrogenKg > 0.0 && !s.Fuel.Slowed &&
                     r.LiftH2Kg < targetH2 - TopUpShortKg) set.TopUpOpen = true;
        }

        // Steering, unless the pilot is on the rudder keys.
        doubleQuat toCci = doubleQuat.Concatenate(v.Body2Cce, body.GetCci2Cce().Inverse());
        double3 up = v.Orbit.StateVectors.PositionCci.Normalized();
        double3 pole = double3.UnitZ.Transform(body.GetCci2Ccf().Inverse());
        double3 east = double3.Cross(pole, up).NormalizeOrZero(), north = double3.Cross(up, east);
        double3 nose = hullAxisAsmb.Transform(toCci);
        double heading = (Math.Atan2(double3.Dot(nose, east), double3.Dot(nose, north)) * 180.0 / Math.PI + 360.0) % 360.0;
        double error = ((want - heading + 540.0) % 360.0) - 180.0;
        double turningRight = -double3.Dot(v.BodyRates, up.Transform(toCci.Inverse()));
        if (cmd.Yaw == 0.0)
            cmd = cmd with { Yaw = Math.Clamp(error / HeadingFullDeg - YawRateGain * turningRight, -1.0, 1.0) };

        // Height: clear the ground along the route, climbing early for rises ahead; stay under
        // full cells.
        if (s.ProfileLeg != s.Leg || double.IsNaN(s.ProfileLat) || s.SimSecondsSincePlan > ReplanEverySimS ||
            Geo.Angle(lat, lon, s.ProfileLat, s.ProfileLon) * body.MeanRadius > ProfileEveryM)
        {
            s.ProfileHighest = Profile(s, body, lat, lon, want, ProfileGradientShare * set.ClimbGradientSeen);
            // What the fuel cells burn per metre at present, from the craft's own generators and speed,
            // and a share of it to plan with.
            double burnPerM = r.HydrogenKg + r.CryoHydrogenKg > 0.0
                ? BurnShare * r.GeneratorW * GeneratorSpec.FuelCellStack.FuelKgPerJ / Math.Max(airspeed, AirshipPrepareHook.CruiseMps(r, set))
                : 0.0;
            (s.TargetLiftH2Kg, s.NeedAltM) = GasTarget(s, body, r, lat, lon, v.GetBarometricAltitude(), burnPerM);
            LiftReach now = LiftReach.Of(v, r, Math.Max(airspeed, AirshipPrepareHook.CruiseMps(r, set)));
            s.CruiseCeiling = now.CruiseCeilingM;
            // High ground costs lift whether its gas is vented or burned as fuel first: replans keep
            // the vent line the flight began with. Using the current one, burning gas raised the line,
            // the replan took the straight route over the mountains, and that burned more: 268 kg.
            if (!double.IsNaN(s.BaseVentLineM)) now = now with { VentLineM = Math.Min(now.VentLineM, s.BaseVentLineM) };
            // Replan: after ReplanEveryM, or when the reach has moved.
            LiftReach was = s.PlannedReach;
            bool shifted = Math.Abs(now.CrossMaxM - was.CrossMaxM) > ReplanReachShiftM ||
                           Math.Abs(now.LandMaxM - was.LandMaxM) > ReplanReachShiftM ||
                           Math.Abs(now.VentLineM - was.VentLineM) > ReplanVentShiftM;
            if (s.Planning is null && !double.IsNaN(s.PlannedLat) &&
                (shifted || s.SimSecondsSincePlan > ReplanEverySimS ||
                 Geo.Angle(lat, lon, s.PlannedLat, s.PlannedLon) * body.MeanRadius > ReplanEveryM))
            {
                s.ReachShrank = now.CrossMaxM < was.CrossMaxM - ReplanReachShiftM || now.VentLineM < was.VentLineM - ReplanVentShiftM;
                double dla = s.DestLat, dlo = s.DestLon;
                s.Planning = Task.Run(() => Plan(body, lat, lon, dla, dlo, now));
                s.Replanning = true;
                s.SimSecondsSincePlan = 0.0;
                (s.PlannedLat, s.PlannedLon, s.PlannedReach) = (lat, lon, now);
            }
            (s.ProfileLat, s.ProfileLon, s.ProfileLeg) = (lat, lon, s.Leg);

            // Fuel: the speed that reaches the destination on what is left, but never under what
            // holds height over the ground ahead.
            s.Fuel = FuelPlan.Advise(v, r, set, RemainingM(body, lat, lon, s.Route, s.Leg) + s.OnwardM, s.ProfileHighest);
            s.SpeedMps = s.Fuel.Slowed ? s.Fuel.SpeedMps : double.NaN;
        }
        // Preferred TerrainMarginM over the ground, but kept under the height where the cells fill
        // (where hydrogen starts to vent) down to RangeMap.ClearanceM over it: only ground that needs
        // more takes it past full cells. Holding 300 m regardless vented 274 kg of hydrogen up the
        // coast on ground the planner had down as clear, and left the craft 6.6 t short of floating.
        double target = s.ProfileHighest + TerrainMarginM;
        double h2Full = AirshipPrepareHook.FullCellsAltitude(v, r.PressureHeightDensity);
        if (!double.IsNaN(h2Full))
            target = Math.Max(Math.Min(target, h2Full - UnderH2FullM), s.ProfileHighest + RangeMap.ClearanceM);
        if (!double.IsNaN(fullCellsAlt)) target = Math.Min(target, fullCellsAlt - UnderFullCellsM);
        s.TargetAlt = target;
        double alt = v.GetBarometricAltitude();
        double climb = double3.Dot(v.GetSurfaceVelocityCci(), up);
        s.Status = s.OnRotors
            ? $"climbing on the lift rotors to {TakeoffAglM:N0} m over the ground ({agl:N0} m now), then cruise"
            : $"flying leg {s.Leg + 1} of {s.Route.Count}, {toDest / 1000.0:N1} km to go, holding {target:N0} m, cruise ceiling {s.CruiseCeiling:N0} m, " +
              $"lift H2 {r.LiftH2Kg:N0} of {s.TargetLiftH2Kg:N0} kg for {s.NeedAltM:N0} m{(set.LiftFuelKg > 0.5 ? ", burning it" : set.TopUpOpen ? ", topping up" : "")}" +
              (double.IsNaN(s.SpeedMps) ? "" : $", slowed to {s.SpeedMps:N0} m/s to save fuel") +
              (set.PusherLiftTiltDeg > 0.5 ? $", pushers {set.PusherLiftTiltDeg:N0} deg up for lift" : "") +
              (s.Replans > 0 ? $", {s.Replans} replans, last {s.LastReplan}" : "");
        if (s.OnRotors) { set.PusherLiftTiltDeg = 0.0; return 0.0; }
        double maxTrim = TrimLimit(r);
        // Hull lift per degree goes as the speed squared: the gains rise as it slows, so the height
        // loop behaves the same. At their cruise values, 27 m/s bobbed 100 m.
        double gainScale = Math.Clamp(Math.Pow(AirshipPrepareHook.CruiseMps(r, set) / Math.Max(airspeed, 1.0), 2.0), 1.0, 4.0);
        double trim = Math.Clamp(gainScale * (ClimbGainDegPerM * (target - alt) - ClimbDampDegPerMps * climb), -maxTrim, maxTrim);
        // Learn: the climb it gets with the nose all the way up, and the speed it holds at full
        // throttle, while flying on hull and wing lift.
        double gsNow = (v.GetSurfaceVelocityCci() - climb * up).Length();
        if (!s.OnRotors && gsNow > 10.0 && s.LastSimDt > 0.0)
        {
            if (trim >= 0.95 * maxTrim && climb > 0.0)
                set.ClimbGradientSeen += Math.Clamp(GradientLearnPerS * s.LastSimDt, 0.0, 1.0) * (climb / gsNow - set.ClimbGradientSeen);
            // Only once the speed has settled: learning from the first level second after takeoff,
            // still gathering speed, put AirshipTest11's cruise at 30 m/s when it holds 51.
            double accel = (airspeed - s.LastAirspeed) / s.LastSimDt;
            if (Math.Abs(climb) < 1.0 && Math.Abs(trim) < 0.8 * maxTrim && s.SpeedThrottle >= 0.99 && Math.Abs(accel) < SteadyAccelMps2)
                set.CruiseMpsSeen = set.CruiseMpsSeen <= 0.0 ? airspeed
                    : set.CruiseMpsSeen + Math.Clamp(CruiseLearnPerS * s.LastSimDt, 0.0, 1.0) * (airspeed - set.CruiseMpsSeen);
            set.ClimbGradientSeen = Math.Clamp(set.ClimbGradientSeen, 0.005, 0.1);
        }
        s.LastAirspeed = airspeed;
        // Sinking faster than MaxSinkMps, nose up however far over the target it is: a 5 m/s dive
        // toward a valley met the rising ground beyond it.
        if (climb < -MaxSinkMps) trim = Math.Max(trim, maxTrim * Math.Min(1.0, (-MaxSinkMps - climb) / 2.0));
        s.LastTrim = trim;

        // Lift in order: speed (the throttle stays full while climbing), then the nose-up trim
        // for hull and wing lift, then the pushers swung up together, then the lift rotors only
        // for takeoff, landing and terrain escapes. The tilt starts once the trim passes
        // LiftTiltFromTrimShare of its limit and is full at the limit, or full while well under
        // the height wanted; it moves at LiftTiltRateDegPerS. Flown SF to LA at full scale
        // without it, the craft sat on its lift rotors over the coast ranges.
        double tiltWant = s.Climbing && !double.IsNaN(s.TargetAlt) && alt < s.TargetAlt - SpeedClimbSlackM
            ? PusherSpec.LiftTiltMaxDeg
            : PusherSpec.LiftTiltMaxDeg * Math.Clamp((trim / maxTrim - LiftTiltFromTrimShare) / (1.0 - LiftTiltFromTrimShare), 0.0, 1.0);
        double tiltStep = LiftTiltRateDegPerS * s.LastSimDt;
        set.PusherLiftTiltDeg += Math.Clamp(tiltWant - set.PusherLiftTiltDeg, -tiltStep, tiltStep);
        return trim;
    }

    /// <summary>
    /// The height the ground asks for now, m: over the next <see cref="LookAheadM"/> on the present
    /// bearing, and along the route's remaining legs up to <see cref="ProfileAheadM"/>, each sample's
    /// ground less what the craft can climb before it gets there.
    /// </summary>
    /// <summary>A route's length from a point, m, and the highest ground along it, m (sea as 0), every 2 km.</summary>
    private static (double M, double HighestM) SurveyRoute(Celestial body, double lat, double lon, List<(double Lat, double Lon)> route)
    {
        bool ocean = body.BodyTemplate.OceanReference is not null;
        double m = 0.0, highest = double.NegativeInfinity;
        (double pla, double plo) = (lat, lon);
        foreach ((double wla, double wlo) in route)
        {
            double legM = Geo.Angle(pla, plo, wla, wlo) * body.MeanRadius, b = Geo.Bearing(pla, plo, wla, wlo);
            for (double d = 0.0; d <= legM; d += 2000.0)
            {
                (double la, double lo) = Geo.Destination(pla, plo, b, d / body.MeanRadius);
                double g = Geo.Ground(body, la, lo);
                highest = Math.Max(highest, ocean ? Math.Max(g, 0.0) : g);
            }
            m += legM;
            (pla, plo) = (wla, wlo);
        }
        return (m, highest);
    }

    /// <summary>Length of a route from a point through its legs from <paramref name="leg"/> on, m.</summary>
    internal static double RemainingM(Celestial body, double lat, double lon, List<(double Lat, double Lon)> route, int leg)
    {
        double m = 0.0;
        (double pla, double plo) = (lat, lon);
        for (int k = Math.Max(0, leg); k < route.Count; k++)
        {
            m += Geo.Angle(pla, plo, route[k].Lat, route[k].Lon) * body.MeanRadius;
            (pla, plo) = route[k];
        }
        return m;
    }

    /// <summary>
    /// The lift hydrogen to hold now, kg, and the height that sets it, m: for each point along the
    /// route over the next <see cref="GasPlanAheadM"/>, what just fills the cells at its ground plus
    /// <see cref="RangeMap.ClearanceM"/>, plus what the fuel cells can burn before getting there
    /// (a share, BurnShare, of what they burn now); the least of those, and of what fills them where the craft is.
    /// Burning to the lowest point's level at once threw away 90 kg of lift 150 km early.
    /// </summary>
    private static (double Kg, double AltM) GasTarget(State s, Celestial body, AirshipPrepareHook.Reading r, double lat, double lon, double altNow, double burnKgPerM)
    {
        bool ocean = body.BodyTemplate.OceanReference is not null;
        double best = LiftH2ToFillAt(body, r, altNow), bestAlt = altNow, run = 0.0;
        (double pla, double plo) = (lat, lon);
        for (int k = Math.Min(s.Leg, s.Route.Count - 1); k >= 0 && k < s.Route.Count && run < GasPlanAheadM; k++)
        {
            (double wla, double wlo) = s.Route[k];
            double legM = Geo.Angle(pla, plo, wla, wlo) * body.MeanRadius;
            double b = Geo.Bearing(pla, plo, wla, wlo);
            for (double d = 1000.0; d <= legM && run + d <= GasPlanAheadM; d += 1000.0)
            {
                (double la, double lo) = Geo.Destination(pla, plo, b, d / body.MeanRadius);
                double g = Geo.Ground(body, la, lo);
                double need = (ocean ? Math.Max(g, 0.0) : g) + RangeMap.ClearanceM;
                double kg = LiftH2ToFillAt(body, r, need) + burnKgPerM * (run + d);
                if (kg < best) (best, bestAlt) = (kg, need);
            }
            run += legM;
            (pla, plo) = (wla, wlo);
        }
        return (best, bestAlt);
    }

    /// <summary>
    /// Lift hydrogen that, with the helium aboard, just fills the cells at <paramref name="altM"/>,
    /// kg: the cells' air-equivalent volume at that height, less the helium's, in hydrogen.
    /// </summary>
    private static double LiftH2ToFillAt(Celestial body, AirshipPrepareHook.Reading r, double altM)
    {
        if (r.HullVolumeM3 <= 0.0) return double.NaN;
        double rho = AirDensity.Density(body, altM);
        if (!(rho > 0.0)) return double.NaN;
        double helium = r.GasKg - r.LiftH2Kg;
        return Math.Max(0.0, (r.HullVolumeM3 * rho - helium / EnvelopeMath.HeliumToAir) * EnvelopeMath.HydrogenToAir);
    }

    private static double Profile(State s, Celestial body, double lat, double lon, double bearing, double gradient)
    {
        bool ocean = body.BodyTemplate.OceanReference is not null;
        double Ground(double la, double lo) => ocean ? Math.Max(Geo.Ground(body, la, lo), 0.0) : Geo.Ground(body, la, lo);
        double highest = double.NegativeInfinity;
        for (double d = 0.0; d <= LookAheadM; d += ProfileStepM)
        {
            (double la, double lo) = Geo.Destination(lat, lon, bearing, d / body.MeanRadius);
            highest = Math.Max(highest, Ground(la, lo) - gradient * d);
        }
        double run = 0.0;
        (double pla, double plo) = (lat, lon);
        for (int k = Math.Min(s.Leg, s.Route.Count - 1); k >= 0 && k < s.Route.Count && run < ProfileAheadM; k++)
        {
            (double wla, double wlo) = s.Route[k];
            double legM = Geo.Angle(pla, plo, wla, wlo) * body.MeanRadius;
            double b = Geo.Bearing(pla, plo, wla, wlo);
            for (double d = ProfileStepM; d <= legM && run + d <= ProfileAheadM; d += ProfileStepM)
            {
                (double la, double lo) = Geo.Destination(pla, plo, b, d / body.MeanRadius);
                highest = Math.Max(highest, Ground(la, lo) - gradient * (run + d));
            }
            run += legM;
            (pla, plo) = (wla, wlo);
        }
        return highest;
    }

    /// <summary>
    /// The route: <see cref="PlanGrid"/> over the whole way on the coarse grid, then again from the
    /// craft to the point <see cref="FineAheadM"/> along that route on fine cells; the fine legs,
    /// then the coarse legs after that point. A trip shorter than that is planned fine throughout.
    /// </summary>
    private static (List<(double, double)>, string) Plan(Celestial body, double lat1, double lon1, double lat2, double lon2, LiftReach reach)
    {
        double total = Geo.Angle(lat1, lon1, lat2, lon2) * body.MeanRadius;
        if (total <= FineAheadM)
            return PlanGrid(body, lat1, lon1, lat2, lon2, reach, FineCells(total, ShortMarginDeg), ShortMarginDeg);
        (List<(double, double)> coarse, string status) = PlanGrid(body, lat1, lon1, lat2, lon2, reach, GridN, 0.5);
        if (status.StartsWith("flying straight")) return (coarse, status);

        // The point FineAheadM along the coarse route, and the legs after it.
        double run = 0.0;
        (double pla, double plo) = (lat1, lon1);
        for (int k = 0; k < coarse.Count; k++)
        {
            (double wla, double wlo) = coarse[k];
            double legM = Geo.Angle(pla, plo, wla, wlo) * body.MeanRadius;
            if (run + legM >= FineAheadM)
            {
                double f = (FineAheadM - run) / Math.Max(1.0, legM);
                (double hla, double hlo) = Geo.Destination(pla, plo, Geo.Bearing(pla, plo, wla, wlo), f * legM / body.MeanRadius);
                (List<(double, double)> fine, string fineStatus) = PlanGrid(body, lat1, lon1, hla, hlo, reach,
                    FineCells(Geo.Angle(lat1, lon1, hla, hlo) * body.MeanRadius, FineMarginDeg), FineMarginDeg);
                if (fineStatus.StartsWith("flying straight")) return (coarse, status);
                var joined = new List<(double, double)>(fine);
                joined.AddRange(coarse.Skip(k));
                return (joined, status + $"; next {FineAheadM / 1000.0:N0} km on {FineCellM:N0} m cells");
            }
            run += legM;
            (pla, plo) = (wla, wlo);
        }
        return (coarse, status);
    }

    /// <summary>Grid size for fine cells over a stretch of this length, with its margin.</summary>
    private static int FineCells(double lengthM, double marginDeg) =>
        Math.Clamp((int)((lengthM + 2.0 * marginDeg * 111000.0) / FineCellM), GridN, FineGridMax);

    /// <summary>
    /// A route from start to destination over ground the craft can cross (<see cref="LiftReach"/>),
    /// keeping off ground that would vent hydrogen where a way round is not much longer, with a
    /// warning when the destination is not somewhere the lift rotors can land.
    /// </summary>
    private static (List<(double, double)>, string) PlanGrid(Celestial body, double lat1, double lon1, double lat2, double lon2, LiftReach reach,
        int n, double minMarginDeg)
    {
        var direct = new List<(double, double)> { (lat2, lon2) };
        bool ocean = body.BodyTemplate.OceanReference is not null;
        double destGround = Geo.Ground(body, lat2, lon2);
        string landing = ocean && destGround < 0.0 ? "; destination is sea: no landing there"
            : reach.CanLand(destGround) ? ""
            : double.IsFinite(reach.LandMaxM)
                ? $"; WARNING: the lift rotors cannot land at the destination (ground {destGround:N0} m, landing up to {reach.LandMaxM:N0} m)"
                : "; WARNING: the lift rotors cannot land it anywhere";
        if (!double.IsFinite(reach.CrossMaxM)) return (direct, "flying straight: too heavy to hold any height at cruise" + landing);

        // A box round both ends, a quarter of the distance (at least 0.5 deg) to spare each side.
        double dLon = Geo.Wrap(lon2 - lon1);
        double margin = Math.Max(minMarginDeg, 0.25 * Math.Max(Math.Abs(lat2 - lat1), Math.Abs(dLon)));
        double latMin = Math.Max(-89.0, Math.Min(lat1, lat2) - margin), latMax = Math.Min(89.0, Math.Max(lat1, lat2) + margin);
        double lonMin = Math.Min(lon1, lon1 + dLon) - margin, lonMax = Math.Max(lon1, lon1 + dLon) + margin;
        double LatOf(int r) => latMax - (r + 0.5) / n * (latMax - latMin);
        double LonOf(int c) => lonMin + (c + 0.5) / n * (lonMax - lonMin);
        var ok = new bool[n * n];
        var vents = new bool[n * n];
        var ventCost = new double[n * n];
        // Two threads at most: on every core, a plan every kilometre took frames from the game.
        Parallel.For(0, n, new ParallelOptions { MaxDegreeOfParallelism = 2 }, r =>
        {
            for (int c = 0; c < n; c++)
            {
                // The highest of four samples in the cell, so a peak between centres still counts.
                double dla = 0.25 * (latMax - latMin) / n, dlo = 0.25 * (lonMax - lonMin) / n;
                double g = Math.Max(
                    Math.Max(Geo.Ground(body, LatOf(r) - dla, Geo.Wrap(LonOf(c) - dlo)), Geo.Ground(body, LatOf(r) - dla, Geo.Wrap(LonOf(c) + dlo))),
                    Math.Max(Geo.Ground(body, LatOf(r) + dla, Geo.Wrap(LonOf(c) - dlo)), Geo.Ground(body, LatOf(r) + dla, Geo.Wrap(LonOf(c) + dlo))));
                bool sea = ocean && g < 0.0;
                ok[r * n + c] = sea || reach.CanCross(g);
                vents[r * n + c] = !sea && reach.Vents(g);
                ventCost[r * n + c] = vents[r * n + c]
                    ? 1.0 + (VentCost - 1.0) * Math.Min(1.0, (g - reach.VentLineM) / VentFullOverM)
                    : 1.0;
            }
        });
        int Cell(double la, double lo) =>
            Math.Clamp((int)((latMax - la) / (latMax - latMin) * n), 0, n - 1) * n +
            Math.Clamp((int)((lo - lonMin) / (lonMax - lonMin) * n), 0, n - 1);
        int start = Cell(lat1, lon1), goal = Cell(lat2, lon1 + dLon);
        ok[start] = ok[goal] = true;

        // A* on the grid, eight neighbours, costs in metres on the ground.
        double cellLat = (latMax - latMin) / n * Math.PI / 180.0 * body.MeanRadius;
        double cellLonEq = (lonMax - lonMin) / n * Math.PI / 180.0 * body.MeanRadius;
        double Step(int r, int dr, int dc)
        {
            double x = dc * cellLonEq * Math.Cos(LatOf(r) * Math.PI / 180.0), y = dr * cellLat;
            return Math.Sqrt(x * x + y * y);
        }
        double H(int i) => Geo.Angle(LatOf(i / n), LonOf(i % n), LatOf(goal / n), LonOf(goal % n)) * body.MeanRadius;
        var cost = new double[n * n];
        Array.Fill(cost, double.PositiveInfinity);
        var from = new int[n * n];
        var open = new PriorityQueue<int, double>();
        cost[start] = 0.0;
        open.Enqueue(start, H(start));
        bool found = false;
        while (open.TryDequeue(out int i, out _))
        {
            if (i == goal) { found = true; break; }
            int r = i / n, c = i % n;
            for (int dr = -1; dr <= 1; dr++)
            for (int dc = -1; dc <= 1; dc++)
            {
                if (dr == 0 && dc == 0) continue;
                int rr = r + dr, cc = c + dc;
                if (rr < 0 || rr >= n || cc < 0 || cc >= n) continue;
                int j = rr * n + cc;
                if (!ok[j]) continue;
                double g = cost[i] + Step(r, dr, dc) * ventCost[j];
                if (g >= cost[j]) continue;
                cost[j] = g;
                from[j] = i;
                open.Enqueue(j, g + H(j));
            }
        }
        if (!found) return (direct, "flying straight: no way over or round the high ground" + landing);

        var path = new List<int>();
        for (int i = goal; i != start; i = from[i]) path.Add(i);
        path.Add(start);
        path.Reverse();

        // Fewest legs: from each point, the farthest later point in a clear straight line that
        // costs no more (vent cost included) than the A* path between them. Allowing a line any
        // vent ground once the path crossed some, a replan's 2-leg route from Big Sur to Los
        // Angeles went straight over the coast ranges, 1,700 m ground, and burned 36 t of lift.
        bool Clear(int ia, int ib)
        {
            int a = path[ia], b = path[ib];
            int ra = a / n, ca = a % n, rb = b / n, cb = b % n;
            int steps = 2 * Math.Max(Math.Abs(rb - ra), Math.Abs(cb - ca)) + 1;
            double lineLen = Geo.Angle(LatOf(ra), LonOf(ca), LatOf(rb), LonOf(cb)) * body.MeanRadius, lineCost = 0.0;
            for (int k = 0; k <= steps; k++)
            {
                double t = (double)k / steps;
                int rr = (int)Math.Round(ra + (rb - ra) * t), cc = (int)Math.Round(ca + (cb - ca) * t);
                if (!ok[rr * n + cc]) return false;
                if (k > 0) lineCost += lineLen / steps * ventCost[rr * n + cc];
            }
            return lineCost <= (cost[b] - cost[a]) * (1.0 + LegCostSlack) + 1.0;
        }
        var legs = new List<(double, double)>();
        int at = 0;
        while (at < path.Count - 1)
        {
            int next = path.Count - 1;
            while (next > at + 1 && !Clear(at, next)) next--;
            at = next;
            legs.Add(at == path.Count - 1 ? (lat2, lon2) : (LatOf(path[at] / n), Geo.Wrap(LonOf(path[at] % n))));
        }
        double km = 0.0;
        (double pl, double po) = (lat1, lon1);
        foreach ((double la, double lo) in legs)
        {
            km += Geo.Angle(pl, po, la, lo) * body.MeanRadius / 1000.0;
            (pl, po) = (la, lo);
        }
        // Vent ground along the legs as flown, sampled every half cell.
        double ventKm = 0.0;
        (double vla, double vlo) = (lat1, lon1);
        foreach ((double la, double lo) in legs)
        {
            double legM = Geo.Angle(vla, vlo, la, lo) * body.MeanRadius, b = Geo.Bearing(vla, vlo, la, lo);
            double stepM = 0.5 * cellLat;
            for (double d = stepM / 2.0; d < legM; d += stepM)
            {
                (double sla, double slo) = Geo.Destination(vla, vlo, b, d / body.MeanRadius);
                int ci = Cell(sla, lon1 + Geo.Wrap(slo - lon1));
                if (vents[ci]) ventKm += stepM / 1000.0;
            }
            (vla, vlo) = (la, lo);
        }
        string venting = ventKm > 0.0 ? $"; {ventKm:N0} km over ground that vents hydrogen" : "";
        return (legs, (legs.Count == 1
            ? $"route clear: straight there, {km:N0} km"
            : $"route: {legs.Count} legs round high ground, {km:N0} km") + venting + landing);
    }
}
