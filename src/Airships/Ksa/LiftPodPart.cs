using System.Runtime.CompilerServices;
using Airships.Sim;
using Brutal.Numerics;
using HarmonyLib;
using KSA;

namespace Airships;

/// <summary>
/// The LTAK lift pod (see <see cref="LiftPodSpec"/>). One part whose sub-parts are the moving
/// pieces of the owner's model: the strut, the tilting nacelle, two spinners, three folding lift
/// blades and six pitching propeller blades. KSA animates part pieces by setting each sub-part's
/// transform, the way its own KeyframeAnimationModule does, so the mod places every piece from
/// code instead of using the Blender rig's bones. The physics step advances the pod's state; the
/// pieces are placed from <see cref="PartDrawHook"/> (a prefix on PartTree.UpdateRenderData), right
/// before KSA refills the craft's part matrices for the frame's draw, so they move every frame and
/// nothing KSA does to sub-part transforms between steps shows.
///
/// Part axes (blender/source/lift_pod.json): origin on the tilt pivot, +X forward, +Z up, the
/// strut out along -Y to its mount. The motor leans LiftPodSpec.CantDeg about +X, top toward the
/// strut, and the tilt hinge leans with it: the tilt turns about the leaning +Y, so the shaft
/// leans in hover and points straight ahead in cruise. Leaving vertical lift mode, the pod holds
/// still until the lift blades have folded, then swings; coming back, it swings up first and the
/// blades unfold once it is there.
///
/// The lift rotors of a pair overlap, so they are synchronised like an intermeshing helicopter's:
/// one rotor angle per craft, each pod turning it its own way, the second pod half a turn on.
/// For three blades half a turn is a sixth: when one rotor's blade crosses the plane between the
/// pods the other's are 60 degrees either side of it, so they never meet. The mirror pod is the same part
/// turned 180 degrees about Z; the mod finds "forward" from the hull, not from the part, so it
/// tilts the right way on either side and spins the other way.
/// </summary>
internal static class LiftPodPart
{
    /// <summary>Hinge of lift blade 1, part axes, m, at the scale the build gives the model. The others are 120 and 240 degrees round Z.</summary>
    private static readonly double3 LiftHinge = LiftPodSpec.ModelScale * new double3(-0.0106, -1.1227, -2.1622);

    /// <summary>Hinge of propeller blade 1, part axes, m. The others follow every 60 degrees.</summary>
    private static readonly double3 PropHinge = LiftPodSpec.ModelScale * new double3(0.3661, 0.0, 2.1156);

    /// <summary>Both blade meshes hinge about their own +X: fold (tips down) and pitch are positive turns.</summary>
    private static readonly double3 BladeAxis = double3.UnitX;

    private sealed class Pod
    {
        public LiftPodState State;
        public bool Started;
        public double CommandedW;
        public bool LoggedPieces;

        /// <summary>Tilt angle about part +Y, radians, and spin direction: set by the physics step.</summary>
        public double Phi, Spin = 1.0;

        /// <summary>Where the tilt drive has the nacelle, degrees: chases the tilt setting.</summary>
        public double TiltDeg;

        /// <summary>The craft's controls, whose rotor angles this pod turns with.</summary>
        public AirshipControl.Settings? Owner;
    }

    /// <summary>One craft's rotor angles, radians, advanced once per drawn frame.</summary>
    private sealed class Sync
    {
        public double LiftAngle, PropAngle;
        public int Frame = int.MinValue;
        public long Ticks;
    }

    private static readonly ConditionalWeakTable<AirshipControl.Settings, Sync> Syncs = new();

    private static readonly doubleQuat Cant = doubleQuat.CreateFromAxisAngle(double3.UnitX, LiftPodSpec.CantDeg * Math.PI / 180.0);

    /// <summary>Which moving piece a sub-part is, and which blade.</summary>
    private enum Kind { Static, Nacelle, LiftSpinner, PropSpinner, LiftBlade, PropBlade }

    private static readonly ConditionalWeakTable<Part, StrongBox<(Kind Kind, int Index)>> Pieces = new();

    private static readonly ConditionalWeakTable<Part, Pod> Pods = new();

    public static bool Is(Part? part) => part is { IsSubPart: false } && part.Id == LiftPodSpec.PartId;

    private static Pod For(Part part) => Pods.GetValue(part, _ => new Pod());

    public static LiftPodState State(Part part) => For(part).State;

    /// <summary>The pod's pose for a craft's first step: what its tilt asks for, already reached.</summary>
    private static void Start(Pod pod, double tiltDeg)
    {
        if (pod.Started) return;
        pod.Started = true;
        pod.TiltDeg = tiltDeg;
        pod.State = LiftPodState.AtRest(tiltDeg);
    }

    /// <summary>
    /// Runs the pod for one step and returns the thrust axis and shaft powers for the forces hook.
    /// </summary>
    /// <param name="forward">The craft's nose direction, vehicle axes.</param>
    /// <param name="lateral">Any fixed sideways direction of the craft, vehicle axes: pods on
    /// opposite sides see it opposite ways round, which sets their spin.</param>
    /// <param name="tiltDeg">The panel's tilt: 90 thrusts straight up, 0 straight ahead.</param>
    public static AirshipForcesHook.LiftPod Step(Part part, AirshipControl.Settings owner, double3 forward,
        double3 lateral, double tiltDeg, double throttle, double liftThrottle, double airspeed, double dt, bool liftReverse = false)
    {
        Pod pod = For(part);
        pod.Owner = owner;
        Start(pod, tiltDeg);
        // The pilot's tilt says whether the lift rotor should run; the nacelle gets there in order.
        bool liftWanted = LiftPodSpec.LiftRotorWanted(tiltDeg) && LiftPodSpec.LiftRotorWanted(pod.TiltDeg);
        double target = !LiftPodSpec.LiftRotorWanted(tiltDeg) && pod.State.Fold < 1.0 ? pod.TiltDeg : tiltDeg;
        double step = LiftPodSpec.TiltRateDegPerS * dt;
        pod.TiltDeg += Math.Clamp(target - pod.TiltDeg, -step, step);
        tiltDeg = pod.TiltDeg;
        doubleQuat q = part.Asmb2VehicleAsmb;
        double3 x = double3.UnitX.Transform(q), y = double3.UnitY.Transform(q), z = double3.UnitZ.Transform(q);
        double ahead = double3.Dot(x, forward) >= 0.0 ? 1.0 : -1.0;
        double spin = double3.Dot(y, lateral) >= 0.0 ? 1.0 : -1.0;

        // Turning +Z about +Y by phi gives (sin phi, 0, cos phi): straight up at 90 deg of tilt,
        // straight ahead (whichever way the part faces) at 0. The lean is outermost: turning that
        // about +X by the cant gives (sin phi, -sin c cos phi, cos c cos phi).
        double phi = ahead * (90.0 - tiltDeg) * Math.PI / 180.0;
        double cant = LiftPodSpec.CantDeg * Math.PI / 180.0;
        double3 axis = Math.Sin(phi) * x - Math.Sin(cant) * Math.Cos(phi) * y + Math.Cos(cant) * Math.Cos(phi) * z;

        pod.State.Step(liftWanted, throttle, liftThrottle, dt, airspeed * Math.Max(0.0, Math.Cos(tiltDeg * Math.PI / 180.0)));
        (double liftW, double propW) = pod.State.Demand();

        // KSA's electrical system answers a step late; share what it delivered between the rotors.
        double delivered = Delivered(part);
        double share = pod.CommandedW > 0.0 ? Math.Clamp(delivered / pod.CommandedW, 0.0, 1.0) : 0.0;
        pod.CommandedW = liftW + propW;
        Command(part, pod.CommandedW);

        pod.Phi = phi;
        pod.Spin = spin;
        if (!pod.LoggedPieces)
        {
            pod.LoggedPieces = true;
            Log.Info($"lift pod: {part.SubParts.Length} pieces");
        }

        // The motors turn the lift rotor one way (spin) and the propeller the other; the pod is
        // pushed back the opposite way by each.
        LiftPodState s = pod.State;
        double torque = -spin * LiftPodSpec.TorqueNm(liftW * share, LiftPodSpec.LiftMaxRpm, s.LiftSpin)
                        + spin * LiftPodSpec.TorqueNm(propW * share, LiftPodSpec.PropMaxRpm, s.PropSpin);
        double cda = LiftPodSpec.StowedCdA + LiftPodSpec.DeployedExtraCdA * (1.0 - s.Fold);
        return new AirshipForcesHook.LiftPod(part.PositionVehicleAsmb, axis, liftW * share, propW * share,
            torque * axis, cda, liftReverse ? -1.0 : 1.0);
    }

    private static PowerConsumer? Consumer(Part part)
    {
        Span<PowerConsumer> consumers = part.Modules.Get<PowerConsumer>();
        return consumers.Length > 0 ? consumers[0] : null;
    }

    private static void Command(Part part, double watts)
    {
        if (Consumer(part) is not { } c) return;
        c.Consumed = new Watts((float)watts);
        c.LightIsActive = watts > 0.0;
    }

    private static double Delivered(Part part)
    {
        if (Consumer(part) is not { } c) return 0.0;
        ReadOnlySpan<PowerConsumerState> states = part.Tree.PowerConsumers.States;
        return (uint)c.StatesIdx < (uint)states.Length && states[c.StatesIdx].Active
            ? states[c.StatesIdx].Consumed.Value()
            : 0.0;
    }

    /// <summary>
    /// Advances the rotor angles once per drawn frame by the simulated time since the last one,
    /// so they turn smoothly at any frame rate and stop when the game is paused.
    /// </summary>
    private static Sync Advance(Pod pod, int frame)
    {
        Sync sync = Syncs.GetValue(pod.Owner!, _ => new Sync());
        if (sync.Frame == frame) return sync;
        long now = System.Diagnostics.Stopwatch.GetTimestamp();
        double real = sync.Frame == int.MinValue ? 0.0 : (now - sync.Ticks) / (double)System.Diagnostics.Stopwatch.Frequency;
        sync.Frame = frame;
        sync.Ticks = now;
        double dt = Math.Min(real, 0.1) * Universe.SimulationSpeed;
        const double rpmToRad = 2.0 * Math.PI / 60.0;
        // Every pod of a craft gets the same throttle and tilt, so any one's speeds stand for all.
        sync.LiftAngle = (sync.LiftAngle + pod.State.LiftSpin * LiftPodSpec.LiftMaxRpm * rpmToRad * dt) % (2.0 * Math.PI);
        sync.PropAngle = (sync.PropAngle + pod.State.PropSpin * LiftPodSpec.PropMaxRpm * rpmToRad * dt) % (2.0 * Math.PI);
        return sync;
    }

    private static (Kind Kind, int Index) Classify(Part piece, Part pod)
    {
        if (Pieces.TryGetValue(piece, out StrongBox<(Kind, int)>? known)) return known.Value;
        int lift = 0, prop = 0;
        ReadOnlySpan<Part> all = pod.SubParts;
        for (int i = 0; i < all.Length; i++)
        {
            string id = all[i].Id;
            (Kind, int) k =
                id.Contains("Nacelle") ? (Kind.Nacelle, 0) :
                id.Contains("LiftSpinner") ? (Kind.LiftSpinner, 0) :
                id.Contains("PropSpinner") ? (Kind.PropSpinner, 0) :
                id.Contains("LiftBlade") ? (Kind.LiftBlade, lift++) :
                id.Contains("PropBlade") ? (Kind.PropBlade, prop++) :
                (Kind.Static, 0);
            Pieces.AddOrUpdate(all[i], new StrongBox<(Kind, int)>(k));
        }
        return Pieces.TryGetValue(piece, out known) ? known.Value : (Kind.Static, 0);
    }

    /// <summary>Sets one piece's transform from the tilt, rotor angles, fold and pitch.</summary>
    private static void Place(Part piece, Kind kind, int index, Pod pod, Sync sync)
    {
        LiftPodState s = pod.State;
        doubleQuat tilt = doubleQuat.Concatenate(doubleQuat.CreateFromAxisAngle(double3.UnitY, pod.Phi), Cant);
        // Mirrored pods turn opposite ways; the second (spin -1) runs half a turn on.
        double liftAngle = pod.Spin * sync.LiftAngle + (pod.Spin < 0.0 ? Math.PI : 0.0);
        double propAngle = -pod.Spin * sync.PropAngle;
        switch (kind)
        {
            case Kind.Nacelle:
                Set(piece, double3.Zero, tilt);
                break;
            case Kind.LiftSpinner:
                Set(piece, double3.Zero, Turn(liftAngle, tilt));
                break;
            case Kind.PropSpinner:
                Set(piece, double3.Zero, Turn(propAngle, tilt));
                break;
            case Kind.LiftBlade:
            {
                doubleQuat at = Turn(liftAngle + index * 2.0 * Math.PI / 3.0, tilt);
                doubleQuat fold = doubleQuat.CreateFromAxisAngle(BladeAxis, s.Fold * Math.PI / 2.0);
                Set(piece, LiftHinge.Transform(at), doubleQuat.Concatenate(fold, at));
                break;
            }
            case Kind.PropBlade:
            {
                doubleQuat at = Turn(propAngle + index * Math.PI / 3.0, tilt);
                doubleQuat pitch = doubleQuat.CreateFromAxisAngle(BladeAxis, s.PropPitchDeg * Math.PI / 180.0);
                Set(piece, PropHinge.Transform(at), doubleQuat.Concatenate(pitch, at));
                break;
            }
        }
    }

    private static bool _complained;

    /// <summary>
    /// Called by <see cref="PartDrawHook"/> for every part model of a part tree, before KSA brings
    /// the tree's draw batches up to date: places the model's sub-part if it is a pod's moving piece.
    /// </summary>
    internal static void BeforeDraw(PartModelModule module, int frameIndex)
    {
        try
        {
            Part piece = module.Parent;
            if (piece.PartParent is not { } part || !Is(part)) return;
            // A pod the physics has not stepped yet keeps its rest pose from the part file.
            if (!Pods.TryGetValue(part, out Pod? pod) || !pod.Started || pod.Owner is null) return;
            (Kind kind, int index) = Classify(piece, part);
            if (kind == Kind.Static) return;
            Place(piece, kind, index, pod, Advance(pod, frameIndex));
        }
        catch (Exception e)
        {
            if (_complained) return;
            _complained = true;
            Log.Error($"lift pod draw hook failed, further errors suppressed: {e}");
        }
    }

    /// <summary>A turn about the rotor shaft (part Z), then the nacelle's lean and tilt.</summary>
    private static doubleQuat Turn(double angle, doubleQuat tilt) =>
        doubleQuat.Concatenate(doubleQuat.CreateFromAxisAngle(double3.UnitZ, angle), tilt);

    private static void Set(Part piece, double3 position, doubleQuat rotation) => RotorPower.Set(piece, position, rotation);
}
