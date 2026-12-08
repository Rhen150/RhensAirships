using Airships.Sim;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using KSA;

namespace Airships;

/// <summary>
/// The in-flight window for the controlled airship.
///
/// The owner's brief (2026-10-06): only the controls needed to fly on top, short labels, and what a
/// control does on hovering it; figures and fine settings in a collapsed "Advanced" section.
///
/// - Top: power (generators and motors), vertical lift mode (V), throttle, the pushers' mode (a
///   drop-down; Manual adds the angle slider), gear (G), lights (U), and the gas and ballast
///   valves; a one-line lift verdict.
/// - Advanced: the figures (mass, gas, pressure height, power, fuel), trim tanks, the fan tilt
///   slider, rotor fold, the assists, pitch trim, the suspension.
/// </summary>
internal static class Panel
{
    private static string? _fault;

    private static readonly float4 Orange = new(1f, 0.6f, 0.2f, 1f);
    private static readonly System.Diagnostics.Stopwatch Blink = System.Diagnostics.Stopwatch.StartNew();
    private static readonly float4 Red = new(1f, 0.3f, 0.3f, 1f);
    private static readonly float4 Green = new(0.45f, 0.85f, 0.45f, 1f);

    public static void Fault(Exception e)
    {
        if (_fault is null) Log.Error($"UI failed, further errors suppressed: {e}");
        _fault = e.Message;
    }

    /// <summary>Explains the last item when the mouse is over it.</summary>
    private static void Tip(string text)
    {
        if (ImGui.IsItemHovered()) ImGui.SetTooltip(text);
    }

    private static string ModeName(PusherMode m) => m switch
    {
        PusherMode.Ground => "Ground handling", PusherMode.MaxLift => "Maximum lift", _ => m.ToString(),
    };

    private static string ModeTip(PusherMode m) => m switch
    {
        PusherMode.Auto => "Picks for you: maximum lift in vertical lift mode, ground handling when slow near the ground, cruise otherwise.",
        PusherMode.Cruise => "Push forward on the throttle; they swing a little to help pitch and roll, and tilt up together when the autopilot needs lift.",
        PusherMode.Ground => "For a mast or the ground: rear pair vertical for pitch, front pair level for yaw.",
        PusherMode.MaxLift => "All thrust straight up, on the lift throttle, with the lift rotors.",
        PusherMode.Manual => "You set one angle for every pusher (slider, or K up / I down); the throttle sets their thrust; nothing else moves them.",
        _ => "",
    };

    public static void Draw()
    {
        if (Program.Editor is not null) return;
        Vehicle? v = Program.ControlledVehicle;
        if (v is null || !AirshipPrepareHook.Last.TryGetValue(v, out AirshipPrepareHook.Reading r)) return;
        AirshipControl.Settings set = AirshipControl.For(v);

        var main = ImGui.GetMainViewport();
        ImGui.SetNextWindowPos(new float2(main.Pos.X + main.Size.X - 440f, main.Pos.Y + 0.42f * main.Size.Y), ImGuiCond.FirstUseEver);
        ImGui.SetNextWindowSize(new float2(420f, 0f), ImGuiCond.FirstUseEver);
        if (!ImGui.Begin("LTAK")) { ImGui.End(); return; }

        Verdict(r);

        // Power.
        if (r.Generators > 0)
        {
            // Throttle up with the generators off: the label blinks red and white, a second each.
            bool warn = !set.GeneratorsOn && set.FansOn && v.GetManualThrottle() > 0.01f;
            bool red = warn && Blink.ElapsedMilliseconds / 1000 % 2 == 0;
            if (warn) ImGui.PushStyleColor(ImGuiCol.Text, red ? new float4(1f, 0.2f, 0.2f, 1f) : new float4(1f, 1f, 1f, 1f));
            ImGui.Checkbox("Generators", ref set.GeneratorsOn);
            if (warn) ImGui.PopStyleColor();
            Tip(warn ? "Throttle is up but the generators are off: the motors have no power."
                     : "Run the generators; they follow what the motors draw. Burns fuel.");
            ImGui.SameLine();
        }
        if (r.Fans > 0 || r.Pods > 0 || r.Pushers > 0)
        {
            ImGui.Checkbox("Motors (Z/X)", ref set.FansOn);
            Tip("Run the lift rotors and pushers (also KSA's IGNITE/SHUTDN).");
        }
        if (r.Generators > 0 && set.GeneratorsOn && r.GeneratorNote.Length > 0)
            ImGui.TextColored(Orange, $"Generators stopped: {r.GeneratorNote}");

        // Lift rotors.
        if (r.Pods > 0)
        {
            bool vertical = LiftPodSpec.LiftRotorWanted(set.FanTiltDeg);
            if (ImGui.Checkbox("Vertical lift (V)", ref vertical))
                set.FanTiltDeg = vertical ? AirshipControl.FanTiltMaxDeg : 0.0;
            Tip("Lift rotors on, thrusting up: the throttle sets their power, W climbs, S descends. Off folds them for cruise.");
        }

        float throttle = v.GetManualThrottle();
        ImGui.ProgressBar(throttle, overlay: $"Throttle {throttle * 100:F0}%");
        Tip("Shift raises, Ctrl lowers (or the arrow keys).");

        // Pushers.
        if (r.Pushers > 0)
        {
            ImGui.SetNextItemWidth(170f);
            if (ImGui.BeginCombo("Pushers", ModeName(set.PusherModePick)))
            {
                foreach (PusherMode m in Enum.GetValues<PusherMode>())
                {
                    if (ImGui.Selectable(ModeName(m), set.PusherModePick == m)) set.PusherModePick = m;
                    Tip(ModeTip(m));
                }
                ImGui.EndCombo();
            }
            Tip(ModeTip(set.PusherModePick));
            if (set.PusherModePick == PusherMode.Auto)
            {
                ImGui.SameLine();
                ImGui.TextDisabled(ModeName(set.PusherModeActive).ToLowerInvariant());
            }
            if (set.PusherModePick == PusherMode.Manual)
            {
                float swing = (float)set.PusherManualSwingDeg;
                ImGui.SetNextItemWidth(220f);
                if (ImGui.SliderFloat("Angle (K/I)", ref swing, (float)-PusherSpec.MaxSwingDeg, (float)PusherSpec.MaxSwingDeg, "%.0f deg"))
                    set.PusherManualSwingDeg = swing;
                Tip("Every pusher's angle from level: up tips the thrust up. K swings up, I down.");
            }
        }

        // Gear and lights.
        List<LandingGear.LegState> legs = LandingGear.Legs(v);
        if (legs.Count > 0)
        {
            bool down = LandingGear.Wanted(v);
            if (ImGui.Checkbox("Gear (G)", ref down)) LandingGear.Set(v, down);
            Tip("Lower or raise every landing gear unit.");
            ImGui.SameLine();
            ImGui.Checkbox("Brakes", ref set.GearBrakes);
            Tip("Wheel brakes on the ground.");
            ImGui.SameLine();
        }
        bool lights = v.LightsOn;
        if (ImGui.Checkbox("Lights (U)", ref lights)) v.ToggleLights();
        Tip("KSA's lights switch: the gear floodlights (with the gear down). Navigation lights and beacons always burn.");

        // Gas and ballast: the valves that change lift.
        if (r.CryoHydrogenKg > 0.5)
        {
            if (ImGui.Checkbox("Top up H2", ref set.TopUpOpen) && set.TopUpOpen) set.VentOpen = false;
            Tip("Fill the gas cells from the liquid hydrogen tank: more lift, it rises. Uses fuel hydrogen.");
            ImGui.SameLine();
        }
        if (r.LiftH2Kg > 0.5)
        {
            if (ImGui.Checkbox("Vent H2", ref set.VentOpen) && set.VentOpen) set.TopUpOpen = false;
            Tip("Let lift hydrogen out: less lift, it sinks. It does not come back in flight.");
            ImGui.SameLine();
        }
        else set.VentOpen = false;
        if (r.Tanks > 0)
        {
            ImGui.Checkbox("Dump water", ref set.DumpOpen);
            Tip($"Drop water ballast: lighter, it rises. {r.WaterKg:N0} of {r.WaterCapacityKg:N0} kg aboard.");
        }
        else ImGui.NewLine();

        if (r.Situation.HasAnyContact() || legs.Any(l => l.LoadN > 0.0))
        {
            if (ImGui.Button("Ground crew: refill")) AirshipPrepareHook.Refill(v);
            Tip("On the ground: refill helium, water and fuel.");
        }

        if (ImGui.CollapsingHeader("Advanced")) Advanced(v, r, set, legs);

        if (_fault is not null) ImGui.TextDisabled($"error: {_fault}");
        ImGui.End();

        BuoyancyGauge.Window(v, r);
        RangeMap.Draw(v, r);
    }

    /// <summary>One line: light, neutral or heavy by how much, and venting if it is.</summary>
    private static void Verdict(AirshipPrepareHook.Reading r)
    {
        if (r.AirDensity <= 0.0) { ImGui.TextDisabled("No air."); return; }
        double ratio = r.NetLiftKg / Math.Max(1.0, r.TotalMassKg);
        if (ratio > 0.02) ImGui.TextColored(Green, $"Light by {r.NetLiftKg / 1000.0:N1} t");
        else if (ratio < -0.02) ImGui.TextColored(Orange, $"Heavy by {-r.NetLiftKg / 1000.0:N1} t");
        else ImGui.Text("Neutral");
        Tip("Gas lift against weight, without the rotors, pushers or wings. Heavy needs speed or the lift rotors to hold height.");
        if (r.VentHeliumKgPerS > 1e-3)
        {
            ImGui.SameLine();
            ImGui.TextColored(Red, $"venting helium {r.VentHeliumKgPerS:F2} kg/s");
        }
        else if (r.VentHydrogenKgPerS > 1e-3)
        {
            ImGui.SameLine();
            ImGui.TextColored(Orange, $"venting hydrogen {r.VentHydrogenKgPerS:F2} kg/s");
        }
    }

    private static void Advanced(Vehicle v, AirshipPrepareHook.Reading r, AirshipControl.Settings set, List<LandingGear.LegState> legs)
    {
        ImGui.Text($"Mass {r.TotalMassKg / 1000.0:N1} t, air {r.AirDensity:F3} kg/m3");
        double fill = r.HullVolumeM3 > 0 ? r.GasVolumeM3 / r.HullVolumeM3 : 0;
        ImGui.Text($"Helium {r.GasKg - r.LiftH2Kg:N0} kg, hydrogen {r.LiftH2Kg:N0} kg, cells {fill * 100:F0}% full");
        ImGui.Text(PressureHeight(v, r));
        Tip("Below this height the gas's lift holds steady; above it the cells are full and climbing vents gas.");
        if (r.TopUpKgPerS > 1e-4) ImGui.TextDisabled($"Topping up {r.TopUpKgPerS:F2} kg/s");
        if (r.Generators > 0)
            ImGui.Text($"Power {r.GeneratorW / 1000:N0} of {r.GeneratorRatedW / 1000:N0} kW, fuel: diesel {r.DieselKg:N0} kg, hydrogen {r.HydrogenKg:N0} kg");
        if (r.Pods > 0)
            ImGui.Text($"Lift rotors {r.PodPowerW / 1000:N0} kW at {r.PodLiftSpin * 100:F0}% speed, " +
                       (r.PodFold >= 1.0 ? "folded" : r.PodFold <= 0.0 ? "open" : $"{r.PodFold * 100:F0}% folded"));
        if (r.Fans > 0)
            ImGui.Text($"Fans {r.FanPowerW / 1000:N0} of {r.FanRatedW / 1000:N0} kW");
        if (set.FansOn && r.Command.Throttle > 0 && r.FanPowerW + r.PodPowerW <= 0 && r.Pushers == 0)
            ImGui.TextDisabled("No power reaching the motors.");

        if (r.Fans > 0 || r.Pods > 0)
        {
            float tilt = (float)set.FanTiltDeg;
            if (ImGui.SliderFloat("Tilt", ref tilt, (float)AirshipControl.FanTiltMinDeg, (float)AirshipControl.FanTiltMaxDeg, "%.0f deg"))
                set.FanTiltDeg = tilt;
            Tip($"Fan and pod tilt: 90 lifts straight up, 0 pushes ahead. Lift rotors run at {LiftPodSpec.VerticalModeDeg:F0} or more. K/I move it (not in Manual pusher mode).");
        }
        if (r.Pods > 0)
        {
            ImGui.Text("Rotor fold:");
            ImGui.SameLine();
            if (ImGui.RadioButton("Osprey", set.FoldOsprey)) set.FoldOsprey = true;
            Tip("Blades fold sideways and lie aft.");
            ImGui.SameLine();
            if (ImGui.RadioButton("Streamline", !set.FoldOsprey)) set.FoldOsprey = false;
            Tip("Blades fold along the shaft.");
        }

        if (r.TrimCapacityKg > 0.0)
        {
            ImGui.Text($"Trim tanks: fore {r.TrimForeKg:N0}, aft {r.TrimAftKg:N0} kg");
            ImGui.Checkbox("Auto trim", ref set.AutoTrim);
            Tip("Pump water fore and aft to hang level.");
            ImGui.SameLine();
            bool fore = set.TrimPump > 0, aft = set.TrimPump < 0;
            if (ImGui.Checkbox("Pump fore", ref fore)) set.TrimPump = fore ? 1 : 0;
            Tip("Move trim water forward: nose down.");
            ImGui.SameLine();
            if (ImGui.Checkbox("Pump aft", ref aft)) set.TrimPump = aft ? -1 : 0;
            Tip("Move trim water aft: nose up.");
        }

        ImGui.Checkbox("Venting guard", ref set.VentGuard);
        Tip("Near the height where helium would vent: lift rotors back off and reverse, nose down.");
        ImGui.SameLine();
        ImGui.Checkbox("Hold pitch", ref set.HoldLevel);
        Tip("Elevators hold the pitch unless W/S are held. KSA's stability assist (T) holds heading and level.");
        float trim = (float)set.PitchTrimDeg;
        if (ImGui.SliderFloat("Pitch trim", ref trim, (float)-AirshipControl.PitchTrimMaxDeg, (float)AirshipControl.PitchTrimMaxDeg, "%.1f deg"))
            set.PitchTrimDeg = trim;
        Tip("Nose-up trim: more hull and wing lift at speed.");

        if (legs.Count > 0)
        {
            float stiffness = (float)set.GearStiffnessKNPerM;
            if (ImGui.SliderFloat("Spring", ref stiffness, (float)GearMath.StiffnessMinKNPerM,
                    (float)GearMath.StiffnessMaxKNPerM, "%.0f kN/m", ImGuiSliderFlags.Logarithmic))
                set.GearStiffnessKNPerM = stiffness;
            Tip("Each leg's spring rate.");
            float damping = (float)set.GearDamping;
            if (ImGui.SliderFloat("Damping", ref damping, 0f, (float)GearMath.DampingMax, "%.2f"))
                set.GearDamping = damping;
            Tip("1 = no bounce.");
            float ride = (float)(set.GearRideHeight * 100.0);
            if (ImGui.SliderFloat("Ride height", ref ride, (float)(GearMath.RideHeightMin * 100.0), 100f, "%.0f%%"))
                set.GearRideHeight = ride / 100.0;
            Tip("Shorter legs kneel the craft.");
            for (int i = 0; i < legs.Count; i++)
            {
                LandingGear.LegState l = legs[i];
                double total = l.CompressionM + l.TravelLeftM;
                ImGui.ProgressBar(l.Down && total > 0.0 ? (float)(l.CompressionM / total) : 0f,
                    overlay: !l.Down ? $"Leg {i + 1}: up" : l.LoadN > 0.0 ? $"Leg {i + 1}: {l.LoadN / 9.81 / 1000:F1} t" : $"Leg {i + 1}: off the ground");
            }
        }
    }

    /// <summary>Where the cells fill, from the body's exponential atmosphere.</summary>
    private static string PressureHeight(Vehicle v, AirshipPrepareHook.Reading r)
    {
        if (r.PressureHeightDensity <= 0.0) return "Pressure height: none";
        double h = AirDensity.AltitudeOf(v.Parent, r.PressureHeightDensity);
        if (double.IsNaN(h)) return "Pressure height: none";
        return h < 0.0 ? "Pressure height: below sea level" : $"Pressure height {h:N0} m";
    }
}
