using Airships.Sim;
using Xunit;

namespace Airships.Tests;

public class FanMathTests
{
    [Fact]
    public void IdealStaticThrustMatchesMomentumTheory()
    {
        // T = (2*rho*A)^(1/3) * (eta*P)^(2/3): the KSP E-460's 20.7 kN at 460 kW, 4.66 m, eta 1.
        double area = FanMath.DiskAreaM2(4.66);
        double expected = Math.Cbrt(2 * 1.225 * area) * Math.Pow(FanMath.Efficiency * 460_000, 2.0 / 3.0);
        Assert.Equal(expected, FanMath.ThrustN(460_000, 1.225, area, 0.0), 1);
        Assert.InRange(Math.Cbrt(2 * 1.225 * area) * Math.Pow(460_000, 2.0 / 3.0), 20_600, 20_800);
    }

    [Fact]
    public void ThrustFallsWithAirspeedAndPowerIsConserved()
    {
        double area = FanMath.DiskAreaM2(1.25);
        double t0 = FanMath.ThrustN(120_000, 1.225, area, 0);
        double t20 = FanMath.ThrustN(120_000, 1.225, area, 20);
        double t60 = FanMath.ThrustN(120_000, 1.225, area, 60);
        Assert.True(t0 > t20 && t20 > t60);
        // At high speed nearly all jet power becomes T*v.
        Assert.InRange(t60 * 60 / (FanMath.Efficiency * 120_000), 0.8, 1.0);
    }

    [Fact]
    public void NoPowerOrNoAirNoThrust()
    {
        Assert.Equal(0, FanMath.ThrustN(0, 1.225, 1, 0));
        Assert.Equal(0, FanMath.ThrustN(1000, 0, 1, 0));
    }
}

public class EnvelopeMathTests
{
    [Fact]
    public void BaseEnvelopeMatchesMeasuredMeshVolume()
    {
        // build_placeholders.py measured 254.27 m3 for the 20 x 5 m hull.
        Assert.InRange(EnvelopeMath.VolumeFromScale(1, 1, 1), 254.0, 254.5);
    }

    [Fact]
    public void LiftHoldsSteadyBelowPressureHeightAndFallsAbove()
    {
        double v = 1000;
        double gas = EnvelopeMath.FullGasKg(v, 1.0);   // cells full where the air is 1.0 kg/m3
        double low = EnvelopeMath.NetLiftKg(v, gas, 1.2);
        double atPh = EnvelopeMath.NetLiftKg(v, gas, 1.0);
        double high = EnvelopeMath.NetLiftKg(v, EnvelopeMath.FullGasKg(v, 0.8), 0.8);
        Assert.Equal(low, atPh, 6);
        Assert.True(high < atPh);
        Assert.Equal(1.0, EnvelopeMath.PressureHeightDensity(v, gas), 9);
    }

    [Fact]
    public void OverfullCellsVentToFullAndSpaceDoesNot()
    {
        double v = 500, gas = EnvelopeMath.FullGasKg(v, 1.2);
        Assert.Equal(gas - EnvelopeMath.FullGasKg(v, 1.0), EnvelopeMath.OverflowKg(v, gas, 1.0), 9);
        Assert.Equal(0.0, EnvelopeMath.OverflowKg(v, gas, 1.3));
        Assert.Equal(0.0, EnvelopeMath.OverflowKg(v, gas, 0.0));
    }

    [Fact]
    public void NeutralGasBalancesTheCraft()
    {
        double v = 1627, other = 540, rho = 1.2;
        double g = EnvelopeMath.NeutralGasKg(v, other, rho);
        Assert.False(double.IsNaN(g));
        Assert.Equal(0.0, EnvelopeMath.NetLiftKg(v, g, rho) - other, 6);
    }

    [Fact]
    public void NeutralGasIsNaNWhenFullCellsCannotLift()
    {
        Assert.True(double.IsNaN(EnvelopeMath.NeutralGasKg(100, 10_000, 1.2)));
    }
}

public class AirshipAeroTests
{
    [Fact]
    public void HullIsFarSlipperierNoseFirstThanBroadside()
    {
        double ax = AirshipAero.AxialCdA(1627);
        double cross = AirshipAero.CrossCdA(50, 8);
        Assert.InRange(ax, 3, 4);
        Assert.True(cross > 50 * ax);
        Assert.Equal(ax, AirshipAero.CdAAlong(1, ax, cross), 9);
        Assert.Equal(cross, AirshipAero.CdAAlong(0, ax, cross), 9);
    }

    [Fact]
    public void FinMomentSaturatesAtStall()
    {
        double a = AirshipAero.StabilityMomentPerQ(10, 20, AirshipAero.FinStallRad);
        Assert.Equal(a, AirshipAero.StabilityMomentPerQ(10, 20, 1.0), 9);
        Assert.Equal(-a, AirshipAero.StabilityMomentPerQ(10, 20, -1.0), 9);
    }

    [Fact]
    public void WingLiftIsLinearThenStallsAndIsOdd()
    {
        double ar = 8, slope = 4.7;
        Assert.Equal(slope * 0.05, AirshipAero.WingCl(slope, 0.05), 9);
        Assert.Equal(-AirshipAero.WingCl(slope, 0.1), AirshipAero.WingCl(slope, -0.1), 9);
        Assert.True(AirshipAero.WingCl(slope, 0.6) < AirshipAero.WingClMax);
        Assert.True(AirshipAero.WingCd(ar, 1.0) > AirshipAero.WingCd(ar, 0.0));
    }

    [Fact]
    public void CeilingIsWhereFullCellsHoldTheCraft()
    {
        const double v = 20_000, gas = 2_400;
        // Lift below the pressure height: 2400 / 0.13819 = 17,367 kg.
        Assert.True(double.IsNaN(EnvelopeMath.CeilingDensity(v, gas, 17_500)), "heavier than its gas: no ceiling");
        double rho = EnvelopeMath.CeilingDensity(v, gas, 16_000);
        // At the ceiling the full, venting cells hold the rest of the craft.
        Assert.Equal(16_000 - gas, v * rho * (1 - EnvelopeMath.HeliumToAir), 6);
        Assert.True(rho < EnvelopeMath.PressureHeightDensity(v, gas), "above the pressure height");
    }

    [Fact]
    public void ACraftRestsWithItsMassUnderItsGas()
    {
        Assert.Equal(0.0, EnvelopeMath.RestPitchRad(0.0, 5.0), 9);
        Assert.True(EnvelopeMath.RestPitchRad(1.0, 5.0) < 0, "nose-heavy rests nose down");
        Assert.Equal(-Math.Atan(0.2), EnvelopeMath.RestPitchRad(1.0, 5.0), 9);
    }
}
