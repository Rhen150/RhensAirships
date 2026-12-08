using System.Runtime.CompilerServices;
using Brutal.GlfwApi;
using Brutal.ImGuiApi;
using HarmonyLib;
using KSA;
using RenderCore.Input;

namespace Airships;

/// <summary>
/// Keys and gauges an airship borrows from KSA's own:
///
/// - Shift raises the throttle and Ctrl lowers it while held, at the rate KSA's arrow keys move it
///   (70% a second). KSA ignores its flight keys while any modifier is held, which would block
///   steering under Shift, and leave a key released under Shift stuck down; while an airship is
///   being flown its steering keys therefore also match with Shift or Ctrl held.
/// - G lowers or raises every LTAK landing gear unit aboard (KSA's part menu does one at a time).
/// - V switches vertical lift mode (the lift rotors) on or off: the fan tilt to 90 or 0.
/// - KSA holds the throttle at or above its engines' lowest minimum, which is 100% with no
///   engines aboard; an airship's minimum is 0.
/// - KSA's Engine Control gauge (throttle, IGNITE, SHUTDN) only shows for a craft with rocket
///   engines. It shows for an airship too, and its engine switch (the buttons, or Z and X) is the
///   panel's "Motors running": whichever changed last wins.
/// </summary>
internal static class AirshipKeys
{
    private const float ThrottleRatePerS = 0.7f;

    /// <summary>The airship being flown, when the player's vehicle is one; set each physics step.</summary>
    private static volatile Vehicle? _flown;

    private static bool _gearKeyHeld, _liftKeyHeld;

    private static readonly AccessTools.FieldRef<Vehicle, ManualControlInputs> Inputs =
        AccessTools.FieldRefAccess<Vehicle, ManualControlInputs>("_manualControlInputs");

    /// <summary>KSA's engine switch as last seen, per craft, to tell which side changed.</summary>
    private static readonly ConditionalWeakTable<AirshipControl.Settings, StrongBox<bool>>
        LastEngineOn = new();

    /// <summary>Called by the prepare hook before KSA reads its throttle for this step.</summary>
    public static void Step(Vehicle vehicle, AirshipControl.Settings settings)
    {
        // KSA clamps the throttle to the lowest minimum among the rocket engines, starting from
        // 100%: with none aboard the throttle would be pinned at full. ThrottleMinHook reports 0 for
        // such craft (the property is read-only since KSA 2026.11).

        ref ManualControlInputs controls = ref Inputs(vehicle);
        if (LastEngineOn.TryGetValue(settings, out StrongBox<bool>? last))
        {
            if (controls.EngineOn != last.Value) settings.FansOn = controls.EngineOn;
            else if (settings.FansOn != controls.EngineOn) controls.EngineOn = settings.FansOn;
            last.Value = controls.EngineOn;
        }
        else
        {
            // First sight: the panel's switch stands; KSA's follows it.
            controls.EngineOn = settings.FansOn;
            LastEngineOn.AddOrUpdate(settings, new StrongBox<bool>(controls.EngineOn));
        }

        if (!ReferenceEquals(Program.ControlledVehicle, vehicle)) return;
        _flown = vehicle;
        if (!Program.IsControlledVehicleActive || ImGui.GetIO().WantCaptureKeyboard) return;
        bool g = ImGui.IsKeyDown(ImGuiKey.G);
        if (g && !_gearKeyHeld)
        {
            bool down = !LandingGear.Wanted(vehicle);
            if (LandingGear.Set(vehicle, down) > 0) Log.Info($"landing gear {(down ? "down" : "up")} (G)");
        }
        _gearKeyHeld = g;

        // V: vertical lift mode on or off (the lift rotors), as the panel's checkbox.
        bool vKey = ImGui.IsKeyDown(ImGuiKey.V);
        if (vKey && !_liftKeyHeld)
        {
            bool vertical = !Sim.LiftPodSpec.LiftRotorWanted(settings.FanTiltDeg);
            settings.FanTiltDeg = vertical ? AirshipControl.FanTiltMaxDeg : 0.0;
            Log.Info($"vertical lift mode {(vertical ? "on" : "off")} (V)");
        }
        _liftKeyHeld = vKey;

        bool up = ImGui.IsKeyDown(ImGuiKey.LeftShift) || ImGui.IsKeyDown(ImGuiKey.RightShift);
        bool lower = ImGui.IsKeyDown(ImGuiKey.LeftCtrl) || ImGui.IsKeyDown(ImGuiKey.RightCtrl);
        if (up == lower) return;
        float step = (float)Program.GetPlayerDeltaTime() * ThrottleRatePerS;
        controls.EngineThrottle = Math.Clamp(controls.EngineThrottle + (up ? step : -step), 0f, 1f);
    }

    private static bool Flown(Vehicle? v) => v is not null && ReferenceEquals(v, _flown);

    private static bool Steering(InputAction a) => a is InputAction.Forward or InputAction.Backward
        or InputAction.Left or InputAction.Right or InputAction.RollLeft or InputAction.RollRight
        or InputAction.TranslateUp or InputAction.TranslateDown or InputAction.TranslateForward
        or InputAction.TranslateBackward or InputAction.TranslateLeft or InputAction.TranslateRight;

    // KSA 2026.11: Input.Matches takes the whole key event (GlfwKeyEvent) instead of key and modifiers.
    [HarmonyPatch(typeof(Input), nameof(Input.Matches), new[] { typeof(GlfwKeyEvent), typeof(InputAction) },
        new[] { ArgumentType.Ref, ArgumentType.Normal })]   // the event is an `in` parameter
    private static class MatchesHook
    {
        [HarmonyPostfix]
        private static void Postfix(in GlfwKeyEvent keyEvent, InputAction action, ref bool __result)
        {
            if (__result || !Steering(action) || keyEvent.IsMouse) return;
            GlfwModifier mods = keyEvent.Mods & ~(GlfwModifier.CapsLock | GlfwModifier.NumLock);
            if (mods == 0 || (mods & ~(GlfwModifier.Shift | GlfwModifier.Control)) != 0) return;
            if (!Flown(Program.ControlledVehicle)) return;
            var bare = new GlfwKeyEvent(keyEvent.Window, keyEvent.Action, keyEvent.Key, 0);
            __result = Input.Matches(in bare, action);
        }
    }

    /// <summary>
    /// KSA clamps the throttle to the lowest minimum among the rocket engines, starting from 100%:
    /// with none aboard the throttle is pinned at full. Up to 2026.9 the mod set
    /// PartTree.EngineThrottleMin to 0 for such craft; since 2026.11 that property is derived and
    /// read-only, so its getter reports 0 for a craft with no rocket engines.
    /// </summary>
    [HarmonyPatch(typeof(PartTree), nameof(PartTree.EngineThrottleMin), MethodType.Getter)]
    private static class ThrottleMinHook
    {
        [HarmonyPostfix]
        private static void Postfix(PartTree __instance, ref float __result)
        {
            if (__instance.Modules.Get<EngineController>().Length == 0) __result = 0f;
        }
    }

    /// <summary>Shows the gauges KSA keeps for engined craft (only those) while an airship is flown.</summary>
    [HarmonyPatch(typeof(GaugeCanvas), nameof(GaugeCanvas.IsContextVisible))]
    private static class GaugeHook
    {
        [HarmonyPostfix]
        private static void Postfix(GaugeCanvas __instance, ref bool __result)
        {
            if (__result || !Flown(Program.ControlledVehicle)) return;
            List<GaugeVisibilityFlag> when = __instance.VisibleInContext;
            if (when.Count > 0 && when.TrueForAll(f => f == GaugeVisibilityFlag.Engines)) __result = true;
        }
    }

    /// <summary>KSA greys out IGNITE and SHUTDN with no rocket engine aboard; an airship's motors count.</summary>
    [HarmonyPatch(typeof(Vehicle), "IsDisabled", typeof(VehicleEngine))]
    private static class EngineButtonHook
    {
        [HarmonyPostfix]
        private static void Postfix(Vehicle __instance, ref bool __result)
        {
            if (__result && Flown(__instance) && __instance.IsControllable) __result = false;
        }
    }
}
