using Airships.Sim;
using Xunit;

namespace Airships.Tests;

public class LiftGasTests
{
    private const double V = 24_000, Rho = 1.2;

    [Fact]
    public void AFillIsAFifthHydrogenByVolume()
    {
        (double he, double h2) = EnvelopeMath.FillKg(V, Rho);
        Assert.Equal(0.8 * V, he / (EnvelopeMath.HeliumToAir * Rho), 6);
        Assert.Equal(0.2 * V, h2 / (EnvelopeMath.HydrogenToAir * Rho), 6);
        Assert.Equal(V, EnvelopeMath.GasVolumeM3(V, he, h2, Rho), 6);
    }

    [Fact]
    public void OverfullCellsVentHydrogenFirst()
    {
        (double he, double h2) = EnvelopeMath.FillKg(V, Rho);
        // Climb to air 10% thinner: the gas swells by a ninth past full, and that much goes, all hydrogen.
        (double outHe, double outH2) = EnvelopeMath.OverflowKg(V, he, h2, 0.9 * Rho);
        Assert.Equal(0.0, outHe);
        Assert.Equal(0.1 * V * EnvelopeMath.HydrogenToAir * Rho, outH2, 6);
        // So thin that more must go than there is hydrogen: then helium.
        (outHe, outH2) = EnvelopeMath.OverflowKg(V, he, h2, 0.5 * Rho);
        Assert.Equal(h2, outH2, 9);
        Assert.True(outHe > 0.0);
        Assert.Equal(V * 0.5 * Rho, EnvelopeMath.DisplacedAirKg(he - outHe, 0.0), 6);
    }

    [Fact]
    public void TheCeilingKeepsTheHeliumAndWhatHydrogenFits()
    {
        (double he, double h2) = EnvelopeMath.FillKg(V, Rho);
        double craft = 0.95 * EnvelopeMath.DisplacedAirKg(he, h2);
        double rho = EnvelopeMath.CeilingDensity(V, he, h2, craft);
        Assert.True(rho < Rho);
        // There: full cells push aside V rho, holding the craft less the hydrogen vented.
        double keptH2 = EnvelopeMath.HydrogenToAir * (V * rho - he / EnvelopeMath.HeliumToAir);
        Assert.InRange(keptH2, 0.0, h2);
        Assert.Equal(craft - h2 + keptH2, V * rho, 6);
        Assert.True(double.IsNaN(EnvelopeMath.CeilingDensity(V, he, h2, 1.01 * EnvelopeMath.DisplacedAirKg(he, h2))));
    }

    [Fact]
    public void NeutralMixHoldsTheCraft()
    {
        const double other = 20_000;
        (double he, double h2) = EnvelopeMath.NeutralMixKg(V, other, Rho, 1.02);
        Assert.Equal(1.02 * (other + he + h2), EnvelopeMath.DisplacedAirKg(he, h2), 6);
        Assert.Equal(0.25, (h2 / EnvelopeMath.HydrogenToAir) / (he / EnvelopeMath.HeliumToAir), 6);
    }
}
