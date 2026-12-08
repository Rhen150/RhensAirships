using System.Text.Json;
using Airships.Sim;
using Xunit;

namespace Airships.Tests;

public class WingPlanformTests
{
    private static string RepoFile(params string[] parts)
    {
        string dir = AppContext.BaseDirectory;
        while (!File.Exists(Path.Combine(dir, "README.md")) || !Directory.Exists(Path.Combine(dir, "blender")))
            dir = Path.GetDirectoryName(dir) ?? throw new InvalidOperationException("repository root not found");
        return Path.Combine(new[] { dir }.Concat(parts).ToArray());
    }

    [Fact]
    public void TableMatchesTheMeshGeneratorsJson()
    {
        using JsonDocument doc = JsonDocument.Parse(File.ReadAllText(RepoFile("blender", "wings.json")));
        var json = doc.RootElement.GetProperty("planforms").EnumerateArray().ToList();
        Assert.Equal(WingPlanform.All.Length, json.Count);
        foreach (JsonElement j in json)
        {
            WingPlanform w = Assert.Single(WingPlanform.All, p => p.Id == j.GetProperty("id").GetString());
            Assert.Equal(j.GetProperty("span").GetDouble(), w.Span);
            Assert.Equal(j.GetProperty("rootChord").GetDouble(), w.RootChord);
            Assert.Equal(j.GetProperty("tipChord").GetDouble(), w.TipChord);
            Assert.Equal(j.GetProperty("sweepDeg").GetDouble(), w.SweepDeg);
            Assert.Equal(j.GetProperty("thickness").GetDouble(), w.Thickness);
            Assert.Equal(j.GetProperty("massKg").GetDouble(), w.MassKg);
        }
    }

    [Fact]
    public void RectangularWingHasTheTextbookNumbers()
    {
        WingPlanform r = WingPlanform.All[0];
        Assert.Equal(16.0, r.Area(), 9);
        Assert.Equal(8.0, r.AspectRatio(), 9);       // a pair of 8 m panels, 2 m chord
        Assert.Equal(2.0, r.MeanChord, 9);
        Assert.Equal(0.5, r.CentreOfLift.X, 9);     // quarter chord behind a leading edge at +1
        Assert.Equal(4.0, r.CentreOfLift.Y, 9);
        Assert.InRange(r.LiftSlope(), 4.4, 5.0);
    }

    [Fact]
    public void SweepAndLowAspectRatioCutTheLiftSlope()
    {
        WingPlanform taper = WingPlanform.All[1], swept = WingPlanform.All[2], delta = WingPlanform.All[3];
        Assert.True(swept.LiftSlope() < taper.LiftSlope());
        Assert.True(delta.LiftSlope() < swept.LiftSlope());
    }

    [Fact]
    public void ScalingSpanRaisesAspectRatioAndChordLowersIt()
    {
        WingPlanform r = WingPlanform.All[0];
        Assert.Equal(16.0, r.AspectRatio(1.0, 2.0), 9);
        Assert.Equal(4.0, r.AspectRatio(2.0, 1.0), 9);
        Assert.Equal(64.0, r.Area(2.0, 2.0), 9);
    }
}
