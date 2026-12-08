using Airships.Sim;
using Xunit;

namespace Airships.Tests;

public class GearTests
{
    [Fact]
    public void ALegIsPushedInAsFarAsTheGroundReachesUpIt()
    {
        Assert.Equal(0.0, GearMath.Compression(0.05, 1.0, 0.6));
        Assert.Equal(0.1, GearMath.Compression(-0.1, 1.0, 0.6), 9);
        // A leaning leg slides further for the same rise.
        Assert.Equal(0.2, GearMath.Compression(-0.1, 0.5, 0.6), 9);
        // No further than its travel: beyond that the colliders take it.
        Assert.Equal(0.6, GearMath.Compression(-2.0, 1.0, 0.6), 9);
        Assert.Equal(0.0, GearMath.Compression(-0.1, 1.0, 0.0));
    }

    [Fact]
    public void ALegPushesButNeverPulls()
    {
        Assert.Equal(0.0, GearMath.LoadN(0.0, 1.0, 150_000, 10_000));
        Assert.Equal(15_000, GearMath.LoadN(0.1, 0.0, 150_000, 10_000), 6);
        Assert.Equal(25_000, GearMath.LoadN(0.1, 1.0, 150_000, 10_000), 6);
        // Springing back faster than the spring pushes: the wheel leaves the ground.
        Assert.Equal(0.0, GearMath.LoadN(0.1, -3.0, 150_000, 10_000));
    }

    [Fact]
    public void CriticalDampingStopsTheBounce()
    {
        // Critical damping is 2 sqrt(k m).
        Assert.Equal(2.0 * Math.Sqrt(150_000.0 * 20_000.0), GearMath.DampingNsPerM(150_000, 1.0, 20_000), 6);
        Assert.Equal(0.0, GearMath.DampingNsPerM(150_000, 0.0, 20_000));
    }

    [Fact]
    public void TyresGripUpToTheirFrictionAndNoFurther()
    {
        double window = GearMath.SlipWindowMPerS(10_000, GearMath.Grip, 1.0 / 60.0, 40_000);
        Assert.Equal(0.15, window, 9);
        Assert.Equal(-GearMath.Grip * 10_000, GearMath.TyreN(10_000, 5.0, GearMath.Grip, window), 6);
        Assert.Equal(GearMath.Grip * 10_000 * 0.5, GearMath.TyreN(10_000, -0.075, GearMath.Grip, window), 6);
    }

    [Fact]
    public void OneStepOfGripCannotReverseTheSlip()
    {
        // Heavy on its wheels: the most the grip can take off the slip in one step is less than the slip.
        const double load = 400_000, mass = 20_000, dt = 1.0 / 60.0;
        double window = GearMath.SlipWindowMPerS(load, GearMath.Grip, dt, mass);
        double slip = window;
        double change = -GearMath.TyreN(load, slip, GearMath.Grip, window) * dt / (0.1 * mass);
        Assert.True(change < slip * 1.0001, $"step change {change} against slip {slip}");
    }
}
