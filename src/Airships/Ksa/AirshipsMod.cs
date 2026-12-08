using HarmonyLib;
using StarMap.API;

namespace Airships;

[StarMapMod]
public sealed class AirshipsMod
{
    private Harmony? _harmony;

    [StarMapAllModsLoaded]
    public void OnAllModsLoaded()
    {
        Log.Info($"Airships {typeof(AirshipsMod).Assembly.GetName().Version} loading");
        try
        {
            _harmony = new Harmony("airships");
            // One patch class at a time: PatchAll stops at the first target it cannot find, which on
            // the KSA 2026.11 update silently left every later hook out (the rise test still "passed").
            int failed = 0;
            foreach (Type t in AccessTools.GetTypesFromAssembly(typeof(AirshipsMod).Assembly))
            {
                if (!t.GetCustomAttributes(typeof(HarmonyPatch), true).Any()) continue;
                try
                {
                    _harmony.CreateClassProcessor(t).Patch();
                }
                catch (Exception e)
                {
                    failed++;
                    Log.Error($"patch {t.FullName} failed: {(e.InnerException ?? e).Message}");
                }
            }
            foreach (var m in _harmony.GetPatchedMethods())
                Log.Info($"patched {m.DeclaringType?.Name}.{m.Name}");
            if (failed > 0) Log.Error($"{failed} patch classes failed; the mod is only partly working");
        }
        catch (Exception e)
        {
            Log.Error($"patching failed: {e}");
        }
        Scenario.Load();
    }

    [StarMapAfterGui]
    public void OnAfterGui(double dt)
    {
        try
        {
            Perf.Frame();
            long perf = Perf.Start();
            Panel.Draw();
            Perf.Stop(Perf.Hook.Panel, perf);
            EditorPanel.Draw();
            PartStore.Flush();
        }
        catch (Exception e)
        {
            Panel.Fault(e);
        }
    }

    // The scenario clock runs here rather than in the GUI pass, which is skipped while the game's
    // window is minimised or its UI hidden.
    [StarMapAfterOnFrame]
    public void OnAfterFrame(double t, double dt)
    {
        try
        {
            Scenario.Tick();
            Bridge.Tick();
            ShadowFix.Apply();
        }
        catch (Exception e)
        {
            Log.Error($"scenario tick failed: {e}");
        }
        ProcWing.AfterFrame();
    }

    [StarMapUnload]
    public void OnUnload()
    {
        PartStore.Flush(force: true);
        _harmony?.UnpatchAll("airships");
    }
}
