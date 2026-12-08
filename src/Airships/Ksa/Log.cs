using System.Text;

namespace Airships;

/// <summary>
/// The mod's own log file, beside KSA's. Mods cannot reach KSA's internal logger, so this is the
/// debugging channel, and the scenario harness reads its result lines from here.
/// </summary>
internal static class Log
{
    private static readonly object Gate = new();
    private static readonly string? Path = Resolve();

    public static string? FilePath => Path;

    private static string? Resolve()
    {
        try
        {
            string dir = System.IO.Path.Combine(
                Environment.GetFolderPath(Environment.SpecialFolder.MyDocuments),
                "My Games", "Kitten Space Agency", "logs");
            Directory.CreateDirectory(dir);
            string p = System.IO.Path.Combine(dir, "LTAK.log");
            File.WriteAllText(p, "", Encoding.UTF8);
            return p;
        }
        catch
        {
            return null;
        }
    }

    public static void Info(string message) => Write("INFO", message);

    public static void Warn(string message) => Write("WARN", message);

    public static void Error(string message) => Write("ERROR", message);

    private static void Write(string level, string message)
    {
        if (Path is null) return;
        lock (Gate)
        {
            try
            {
                File.AppendAllText(Path, $"{DateTime.Now:HH:mm:ss.fff} [{level}] {message}\n", Encoding.UTF8);
            }
            catch
            {
                // A log that cannot be written must never take the game down with it.
            }
        }
    }
}
