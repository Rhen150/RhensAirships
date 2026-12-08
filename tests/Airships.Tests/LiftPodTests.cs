using Airships.Sim;
using Xunit;

namespace Airships.Tests;

public class LiftPodTests
{
    private const double Rho = 1.225;

    [Fact]
    public void LiftRotorHoversOnMomentumTheory()
    {
        // Static: T = (2 rho A)^(1/3) (FM P)^(2/3). 11.3 m disk, 450 kW at FM 0.75: 30.4 kN, 3.1 t.
        double t = RotorMath.ThrustN(LiftPodSpec.LiftPowerW, LiftPodSpec.LiftEfficiency, Rho, LiftPodSpec.LiftDiskM2, 0, 0);
        double expected = Math.Cbrt(2 * Rho * LiftPodSpec.LiftDiskM2) * Math.Pow(0.75 * 450_000, 2.0 / 3.0);
        Assert.Equal(expected, t, 0);
        Assert.InRange(t / 9.80665, 3050, 3150);
    }

    [Fact]
    public void AxialCaseMatchesTheFanModel()
    {
        double rotor = RotorMath.ThrustN(300_000, FanMath.Efficiency, Rho, LiftPodSpec.PropDiskM2, 20, 0);
        double fan = FanMath.ThrustN(300_000, Rho, LiftPodSpec.PropDiskM2, 20);
        Assert.Equal(fan, rotor, 3);
    }

    [Fact]
    public void EdgewiseFlowGivesTranslationalLift()
    {
        double hover = RotorMath.ThrustN(LiftPodSpec.LiftPowerW, 0.75, Rho, LiftPodSpec.LiftDiskM2, 0, 0);
        double moving = RotorMath.ThrustN(LiftPodSpec.LiftPowerW, 0.75, Rho, LiftPodSpec.LiftDiskM2, 0, 10);
        Assert.True(moving > 1.10 * hover, $"{moving} vs {hover}");
    }

    [Fact]
    public void StowingSpinsDownThenFolds()
    {
        var s = new LiftPodState();
        for (int i = 0; i < 200; i++) s.Step(true, 0.5, 0.5, 0.1, 0);
        Assert.Equal(0.0, s.Fold);
        Assert.Equal(Math.Cbrt(0.5), s.LiftSpin, 9);

        s.Step(false, 0.5, 0.5, 0.1, 0);
        Assert.Equal(0.0, s.Demand().LiftW);

        double foldStartedAt = -1;
        for (int i = 0; i < 300; i++)
        {
            s.Step(false, 0.5, 0.5, 0.1, 0);
            if (foldStartedAt < 0 && s.Fold > 0) foldStartedAt = i * 0.1;
            if (s.Fold > 0) Assert.True(s.LiftSpin <= LiftPodSpec.FoldBelowSpin);
        }
        Assert.Equal(1.0, s.Fold);
        Assert.InRange(foldStartedAt, 6.0, 6.5);
    }

    [Fact]
    public void DeployingUnfoldsBeforeSpinning()
    {
        LiftPodState s = LiftPodState.Stowed;
        for (int i = 0; i < 60; i++)
        {
            s.Step(true, 1.0, 1.0, 0.1, 0);
            if (s.Fold > 0) Assert.Equal(0.0, s.LiftSpin);
        }
        Assert.Equal(0.0, s.Fold);
        Assert.True(s.Demand().LiftW < 0.02 * LiftPodSpec.LiftPowerW, "only just starting to spin");
        for (int i = 0; i < 90; i++) s.Step(true, 1.0, 1.0, 0.1, 0);
        Assert.Equal(LiftPodSpec.LiftPowerW, s.Demand().LiftW, 3);
    }

    [Fact]
    public void PropellerFeathersWhenIdleAndCoarsensWithSpeed()
    {
        var s = new LiftPodState();
        for (int i = 0; i < 100; i++) s.Step(false, 0.0, 0.0, 0.1, 0);
        Assert.Equal(LiftPodSpec.PropFeatherDeg, s.PropPitchDeg, 6);
        for (int i = 0; i < 100; i++) s.Step(false, 1.0, 1.0, 0.1, 15);
        Assert.Equal(LiftPodSpec.PropCoarseDeg / 2, s.PropPitchDeg, 6);
    }

    [Fact]
    public void FullSpeedTorqueIsPowerOverOmega()
    {
        // 450 kW at 260 rpm: 16.5 kN m.
        Assert.Equal(16_528, LiftPodSpec.TorqueNm(LiftPodSpec.LiftPowerW, LiftPodSpec.LiftMaxRpm, 1.0), 0);
    }

    [Fact]
    public void RotorSpeedFollowsTheThrustWanted()
    {
        // Thrust ~ rpm^2 and power ~ rpm^3: at an eighth of the power the rotor turns at half speed.
        var s = new LiftPodState();
        for (int i = 0; i < 200; i++) s.Step(true, 0.125, 0.125, 0.1, 0);
        Assert.Equal(0.5, s.LiftSpin, 9);
        Assert.Equal(0.125 * LiftPodSpec.LiftPowerW, s.Demand().LiftW, 3);
        for (int i = 0; i < 200; i++) s.Step(true, 1.0, 1.0, 0.1, 0);
        Assert.Equal(1.0, s.LiftSpin, 9);
        for (int i = 0; i < 200; i++) s.Step(true, 0.0, 0.0, 0.1, 0);
        Assert.Equal(LiftPodSpec.IdleSpin, s.LiftSpin, 9);
    }

    [Fact]
    public void ClimbKeysMoveTheLiftThrottleHalfWay()
    {
        Assert.Equal(0.4, LiftPodSpec.LiftThrottle(0.4, 0.0), 9);
        Assert.Equal(0.7, LiftPodSpec.LiftThrottle(0.4, 1.0), 9);
        Assert.Equal(0.2, LiftPodSpec.LiftThrottle(0.4, -1.0), 9);
        Assert.Equal(1.0, LiftPodSpec.LiftThrottle(1.0, 1.0), 9);

        // Climbing spins the lift rotor faster; the propeller stays on the plain throttle.
        var up = LiftPodState.AtRest(90);
        var level = LiftPodState.AtRest(90);
        for (int i = 0; i < 200; i++)
        {
            up.Step(true, 0.4, LiftPodSpec.LiftThrottle(0.4, 1.0), 0.1, 0);
            level.Step(true, 0.4, 0.4, 0.1, 0);
        }
        Assert.True(up.LiftSpin > level.LiftSpin);
        Assert.Equal(level.PropSpin, up.PropSpin, 9);
    }
}
