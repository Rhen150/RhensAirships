using HarmonyLib;
using KSA;

namespace Airships;

/// <summary>
/// The pushers' flight modes (AirshipControl.Settings.PusherModePick). Manual: the pilot sets one
/// swing angle for every pusher (Settings.PusherManualSwingDeg, the panel's slider, or KSA's
/// translate up/down keys, K and I by default); the throttle sets the thrust; no assist moves them.
/// </summary>
internal enum PusherMode { Auto, Cruise, Ground, MaxLift, Manual }

/// <summary>
/// What the pilot is asking an airship to do. Throttle, steering and fan tilt come from KSA's own
/// keys, driving-game style on the default bindings: Shift/Ctrl or the Up/Down arrows throttle (AirshipKeys), A/D turn, W/S climb and
/// descend, Q/E roll, translate up/down tilt the fans. The rest are panel switches. The fans also need the panel's master switch, because
/// KSA's throttle starts at 100%.
/// </summary>
internal static class AirshipControl
{
    /// <param name="Pitch">
    /// Climb keys, 1 (W, climb) to -1 (S, descend). KSA calls W "pitch down", the way a rocket
    /// flies; an airship pilot pushing W wants to go up. Cruising, it lifts the nose; in vertical
    /// lift mode it drives the lift rotors (LiftPodSpec.LiftThrottle) and the nose stays level.
    /// </param>
    /// <param name="Tilt">Fan tilt keys, -1 (down) to 1 (up): moves the tilt setting while held.</param>
    /// <param name="Roll">Roll keys, 1 (E, right side down) to -1 (Q).</param>
    public readonly record struct Command(double Throttle, double Yaw, double Pitch, double Tilt, double Roll = 0.0);

    /// <summary>Per-craft switches and settings from the panel.</summary>
    public sealed class Settings
    {
        public bool FansOn;

        /// <summary>
        /// How the separate lift rotors fold when stowed: true sideways in the rotor plane to lie
        /// aft (Osprey), false along the shaft toward the motor (streamline).
        /// </summary>
        public bool FoldOsprey = true;

        /// <summary>
        /// What the pushers do. Cruise: thrust ahead, swinging up to CruiseSwingDeg for pitch and
        /// roll, the sides' thrust split a little for yaw. Ground handling: the rear pair swung
        /// vertical, pushing or pulling for pitch; the front pair level, one pushing and one
        /// pulling for yaw. Maximum lift: all swung vertical, on the lift rotors' throttle. Auto
        /// picks one (AirshipPrepareHook.PickPusherMode); the panel can force one.
        /// </summary>
        public PusherMode PusherModePick = PusherMode.Auto;
        public PusherMode PusherModeActive = PusherMode.Cruise;
        /// <summary>
        /// Manual mode's swing, degrees from level: positive tips each pusher's thrust up (these
        /// are lift engines; the owner will mark parts lift or steer, and reversible, in the
        /// vehicle builder later).
        /// </summary>
        public double PusherManualSwingDeg;
        /// <summary>Cruise lift tilt the autopilot asks of the pushers, degrees up (PusherSpec.LiftTiltMaxDeg at most).</summary>
        public double PusherLiftTiltDeg;
        public bool HoldLevel = true;
        public double PitchTrimDeg;
        public double FanTiltDeg;
        /// <summary>The vent valve: lets out hydrogen only, never helium.</summary>
        public bool VentOpen;

        /// <summary>
        /// Top-up: boils liquid hydrogen from the cryotanks into the lift cells' hydrogen, the
        /// reverse of the vent (rise). Stops when the cells are full or the tanks empty.
        /// </summary>
        public bool TopUpOpen;

        /// <summary>
        /// Lift rotor throttle set by the autopilot, 0 to 1, or NaN for the pilot's (the throttle
        /// and climb keys). With separate pushers the main throttle stays on them.
        /// </summary>
        public double LiftThrottleAuto = double.NaN;

        /// <summary>
        /// What the autopilot has seen this craft do, learned in flight: its cruise airspeed at full
        /// throttle, m/s (0 until seen), and the climb per metre flown it manages on hull and wing
        /// lift alone with the nose all the way up (starting low, so it climbs early at first).
        /// </summary>
        public double CruiseMpsSeen, ClimbGradientSeen = 0.015;

        /// <summary>
        /// Lift hydrogen the hydrogen fuel cells should burn before the tanks, kg: set by the
        /// autopilot when the cells hold more than will fit at the height the route needs next,
        /// so that gas becomes fuel instead of being vented on the climb.
        /// </summary>
        public double LiftFuelKg;

        /// <summary>Gas the valves have let out this flight, kg.</summary>
        public double VentedHeliumKg, VentedHydrogenKg;

        /// <summary>Trim pump: 1 pumps water to the foremost trim tank, -1 to the aftmost, 0 off.</summary>
        public int TrimPump;

        /// <summary>
        /// Auto trim: with the manual pump off, pump water fore or aft until the mass centre sits
        /// under the gas, as far as the water aboard allows. AutoTrimDir is what it is doing.
        /// </summary>
        public bool AutoTrim = true;
        public int AutoTrimDir;

        /// <summary>
        /// Venting guard: an autopilot that keeps the craft below the height where its cells fill,
        /// so no gas vents: the lift rotors throttle back and then reverse, and in forward flight
        /// the elevators push the nose down. Guard is how hard it is acting, 0 to 1.
        /// </summary>
        public bool VentGuard = true;
        public double Guard;

        /// <summary>Why the guard has nothing to push down with, or null when it does.</summary>
        public string? GuardBlocked;
        public bool DumpOpen;
        public bool GeneratorsOn;

        /// <summary>
        /// Landing gear suspension, one setting for every leg aboard: spring rate per leg, kN/m;
        /// damping as a share of critical (1 settles without a bounce); ride height as a share of
        /// the leg's travel (1 is fully out, less kneels); and the wheel brakes.
        /// </summary>
        public double GearStiffnessKNPerM = 150.0;
        public double GearDamping = 0.7;
        public double GearRideHeight = 1.0;
        public bool GearBrakes;

        /// <summary>Set once a craft with lift pods has had its tilt put to vertical lift mode.</summary>
        public bool PodTiltSet;

        /// <summary>
        /// Rudder and elevator the forces hook last applied, -1 to 1 (the elevator includes the
        /// hold-pitch controller). Written on physics workers, read when the tail is drawn.
        /// </summary>
        public double RudderShown, ElevatorShown;

        /// <summary>Roll the tail surfaces last applied, -1 to 1, positive rolling right.</summary>
        public double RollShown;

        /// <summary>
        /// The heading KSA's stability assist (T) holds, as the hull's nose direction in the physics
        /// frame; zero when nothing is held. Written by the forces hook on physics workers.
        /// </summary>
        public double HeadingX, HeadingY, HeadingZ;

        /// <summary>Scripted tests only: rudder added on top of everything as a disturbance, -1 to 1.</summary>
        public double TestGust;

        /// <summary>
        /// Scripted tests only: turn KSA's stability assist on at the next physics step. KSA copies
        /// its flight computer back from the physics worker each step, so a switch thrown anywhere
        /// but its own input handler or this point is lost.
        /// </summary>
        public bool TestStabilityOn;
    }

    public const double FanTiltMinDeg = -30.0;
    public const double FanTiltMaxDeg = 90.0;
    public const double FanTiltRateDegPerS = 30.0;
    public const double PitchTrimMaxDeg = 12.0;

    private static readonly AccessTools.FieldRef<Vehicle, ManualControlInputs> Inputs =
        AccessTools.FieldRefAccess<Vehicle, ManualControlInputs>("_manualControlInputs");

    private static readonly Dictionary<Vehicle, Settings> All = new();
    private static readonly Dictionary<Vehicle, Command> Overrides = new();

    public static Settings For(Vehicle v)
    {
        if (!All.TryGetValue(v, out Settings? s)) All[v] = s = new Settings();
        return s;
    }

    /// <summary>Replaces the keys for a scripted test. Null hands control back.</summary>
    public static void Override(Vehicle v, Command? command)
    {
        if (command is { } c) Overrides[v] = c;
        else Overrides.Remove(v);
    }

    /// <summary>Sets KSA's own throttle, the one Shift and Ctrl move.</summary>
    public static void SetThrottle(Vehicle v, float throttle) => Inputs(v).EngineThrottle = throttle;

    /// <summary>KSA's own throttle, 0 to 1.</summary>
    public static float Throttle(Vehicle v) => Inputs(v).EngineThrottle;

    public static Command Read(Vehicle v)
    {
        if (Overrides.TryGetValue(v, out Command o)) return o;

        ManualControlInputs input = Inputs(v);
        ThrusterMapFlags f = input.ThrusterCommandFlags;
        double Axis(ThrusterMapFlags plus, ThrusterMapFlags minus) =>
            (f.HasFlag(plus) ? 1.0 : 0.0) - (f.HasFlag(minus) ? 1.0 : 0.0);
        double throttle = For(v).FansOn ? Math.Clamp(input.EngineThrottle, 0f, 1f) : 0.0;
        return new Command(throttle,
            Axis(ThrusterMapFlags.YawRight, ThrusterMapFlags.YawLeft),
            Axis(ThrusterMapFlags.PitchDown, ThrusterMapFlags.PitchUp),
            Axis(ThrusterMapFlags.TranslateUp, ThrusterMapFlags.TranslateDown),
            Axis(ThrusterMapFlags.RollRight, ThrusterMapFlags.RollLeft));
    }
}
