using System.Text.Json;

namespace Airships;

/// <summary>
/// Per-part quantities across sessions: an envelope's helium, a tank's water. KSA's save format is
/// a closed set of typed lists a mod cannot extend, so this keeps its own JSON beside the game's
/// user data, keyed by vehicle Id, quantity and the part's ordinal among parts of its kind. The
/// key is not per save game: two saves flying a craft of the same name share the values.
/// </summary>
internal static class PartStore
{
    private static readonly string? Path = Resolve();
    private static Dictionary<string, double>? _values;
    private static bool _dirty;
    private static long _lastSaveMs;

    private static string? Resolve()
    {
        try
        {
            string dir = System.IO.Path.Combine(
                Environment.GetFolderPath(Environment.SpecialFolder.MyDocuments),
                "My Games", "Kitten Space Agency", "Airships");
            Directory.CreateDirectory(dir);
            return System.IO.Path.Combine(dir, "parts.json");
        }
        catch
        {
            return null;
        }
    }

    private static Dictionary<string, double> Values
    {
        get
        {
            if (_values is not null) return _values;
            try
            {
                _values = Path is not null && File.Exists(Path)
                    ? JsonSerializer.Deserialize<Dictionary<string, double>>(File.ReadAllText(Path)) ?? new()
                    : new();
            }
            catch (Exception e)
            {
                Log.Warn($"part store unreadable, starting empty: {e.Message}");
                _values = new();
            }
            return _values;
        }
    }

    public static string Key(string vehicleId, string quantity, int ordinal) => $"{vehicleId}#{quantity}#{ordinal}";

    public static bool TryGet(string key, out double value) => Values.TryGetValue(key, out value);

    public static void Set(string key, double value)
    {
        if (Values.TryGetValue(key, out double old) && Math.Abs(old - value) < 1e-6) return;
        Values[key] = value;
        _dirty = true;
    }

    /// <summary>Forgets a craft's values, so its parts start fresh: what a ground crew refill does.</summary>
    public static void Clear(string vehicleId)
    {
        string prefix = vehicleId + "#";
        foreach (string k in Values.Keys.Where(k => k.StartsWith(prefix, StringComparison.Ordinal)).ToList())
            Values.Remove(k);
        _dirty = true;
    }

    /// <summary>Writes at most every two seconds, so a draining tank is not a disk write per frame.</summary>
    public static void Flush(bool force = false)
    {
        if (!_dirty || Path is null) return;
        long now = Environment.TickCount64;
        if (!force && now - _lastSaveMs < 2000) return;
        _lastSaveMs = now;
        _dirty = false;
        try
        {
            File.WriteAllText(Path, JsonSerializer.Serialize(Values, new JsonSerializerOptions { WriteIndented = true }));
        }
        catch (Exception e)
        {
            Log.Warn($"could not save part store: {e.Message}");
        }
    }
}
