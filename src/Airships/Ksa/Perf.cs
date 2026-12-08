using System.Diagnostics;

namespace Airships;

/// <summary>
/// Where the frame time goes, logged every few seconds as a PERF line: frames per second and the
/// worst frame (from the GUI pass, once a frame), and the mod's own cost per frame in each of its
/// hooks. The forces hook runs on physics workers, so its time is summed with Interlocked.
/// </summary>
internal static class Perf
{
    public enum Hook { Prepare, Forces, Panel }

    private const double ReportEveryS = 5.0;

    private static readonly long[] Ticks = new long[3];
    private static readonly long[] Calls = new long[3];
    private static readonly Stopwatch Clock = Stopwatch.StartNew();
    private static long _lastFrame, _windowStart, _worstFrame;
    private static int _frames;

    public static long Start() => Stopwatch.GetTimestamp();

    public static void Stop(Hook hook, long start)
    {
        Interlocked.Add(ref Ticks[(int)hook], Stopwatch.GetTimestamp() - start);
        Interlocked.Increment(ref Calls[(int)hook]);
    }

    /// <summary>Called once a frame from the GUI pass.</summary>
    public static void Frame()
    {
        long now = Clock.ElapsedTicks;
        if (_lastFrame != 0) _worstFrame = Math.Max(_worstFrame, now - _lastFrame);
        _lastFrame = now;
        _frames++;
        double window = (now - _windowStart) / (double)Stopwatch.Frequency;
        if (window < ReportEveryS) return;
        double Ms(long ticks) => ticks * 1000.0 / Stopwatch.Frequency;
        string Part(Hook h)
        {
            long t = Interlocked.Exchange(ref Ticks[(int)h], 0), c = Interlocked.Exchange(ref Calls[(int)h], 0);
            return $"{h} {Ms(t) / Math.Max(1, _frames):F2} ms/frame ({c / (double)Math.Max(1, _frames):F1} calls)";
        }
        Log.Info($"PERF {_frames / window:F0} fps, worst frame {Ms(_worstFrame):F0} ms; mod: {Part(Hook.Prepare)}, " +
                 $"{Part(Hook.Forces)}, {Part(Hook.Panel)}");
        _windowStart = now;
        _frames = 0;
        _worstFrame = 0;
    }
}
