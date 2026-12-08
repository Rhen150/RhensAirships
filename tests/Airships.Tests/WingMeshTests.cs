using Airships.Sim;
using Xunit;

namespace Airships.Tests;

public class WingMeshTests
{
    [Theory]
    [InlineData(8.0, 2.5, 1.2, 10.0, 0.12)]
    [InlineData(60.0, 30.0, 0.2, -30.0, 0.06)]
    [InlineData(1.0, 0.2, 0.2, 70.0, 0.24)]
    [InlineData(12.345, 3.456, 1.789, 33.3, 0.135)]
    public void CodecRoundTripsToTheMillimetre(double span, double root, double tip, double sweep, double t)
    {
        var shape = new WingShape(span, root, tip, sweep, t);
        var (x, y, z) = WingShapeCodec.Encode(shape);
        Assert.InRange(x, 1.0, 1.01);
        Assert.InRange(y, 1.0, 1.01);
        Assert.InRange(z, 1.0, 1.01);
        WingShape back = WingShapeCodec.Decode(x, y, z);
        Assert.Equal(span, back.Span, 3);
        Assert.Equal(root, back.RootChord, 3);
        Assert.Equal(tip, back.TipChord, 3);
        Assert.Equal(sweep, back.SweepDeg, 1);
        Assert.Equal(t, back.Thickness, 3);
    }

    [Fact]
    public void CodecSurvivesXmlRoundTripFormatting()
    {
        var (x, y, z) = WingShapeCodec.Encode(new WingShape(9.87, 2.34, 1.11, 25.5, 0.1));
        double Rt(double v) => double.Parse(System.Xml.XmlConvert.ToString(v), System.Globalization.CultureInfo.InvariantCulture);
        WingShape back = WingShapeCodec.Decode(Rt(x), Rt(y), Rt(z));
        Assert.Equal(9.87, back.Span, 3);
        Assert.Equal(25.5, back.SweepDeg, 1);
    }

    [Fact]
    public void UntouchedScaleMeansTheDefaultShape()
    {
        Assert.Equal(WingShape.Default, WingShapeCodec.Decode(1, 1, 1));
    }

    [Fact]
    public void MeshHasTheAdvertisedSizeAndValidIndices()
    {
        WingMesh m = WingMesh.Build(WingShape.Default, (1, 1, 1));
        Assert.Equal(WingMesh.VertexCount * 3, m.Positions.Length);
        Assert.All(m.Indices, i => Assert.InRange(i, 0, WingMesh.VertexCount - 1));
        Assert.True(WingMesh.VertexCount <= 289, "must fit a slot mesh");
        Assert.True(WingMesh.IndexCount <= 1536, "must fit a slot mesh");
    }

    [Fact]
    public void MeshSitsInsideItsBoundsAndUndoesTheScale()
    {
        var shape = new WingShape(10, 3, 1, 30, 0.12);
        var (mn, mx) = shape.Bounds;
        WingMesh m = WingMesh.Build(shape, (1.005, 1.002, 1.001));
        for (int v = 0; v < WingMesh.VertexCount; v++)
        {
            double x = m.Positions[3 * v] * 1.005, y = m.Positions[3 * v + 1] * 1.002, z = m.Positions[3 * v + 2] * 1.001;
            Assert.InRange(x, mn.X - 1e-4, mx.X + 1e-4);
            Assert.InRange(y, mn.Y - 1e-4, mx.Y + 1e-4);
            Assert.InRange(z, mn.Z - 1e-4, mx.Z + 1e-4);
        }
    }

    [Fact]
    public void SideNormalsPointOutOfTheSection()
    {
        WingMesh m = WingMesh.Build(new WingShape(8, 2, 2, 0, 0.12), (1, 1, 1));
        // Root ring: upper surface first (z > 0), lower after.
        for (int j = 1; j < WingMesh.RingSize; j++)
        {
            double z = m.Positions[3 * j + 2], nz = m.Normals[3 * j + 2];
            if (Math.Abs(z) > 1e-3) Assert.True(Math.Sign(z) == Math.Sign(nz), $"vertex {j}: z {z} normal {nz}");
        }
    }
}
