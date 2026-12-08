using Airships.Sim;
using Xunit;

namespace Airships.Tests;

public class PowerTests
{
    [Fact]
    public void DieselBurnsItsDatasheetRate()
    {
        // RED A03 at 338 kW: 209 g/kWh is 70.6 kg/h.
        double kgPerHour = GeneratorSpec.Diesel.FuelKg(338_000 * 3600.0);
        Assert.InRange(kgPerHour, 70.5, 70.7);
        Assert.Equal(1.24, GeneratorSpec.Diesel.WaterKg(1e9) / GeneratorSpec.Diesel.FuelKg(1e9), 9);
    }

    [Fact]
    public void FuelCellBurnsItsDatasheetRate()
    {
        // PS-200 at 200 kW, 55% on 120 MJ/kg: 10.9 kg/h of hydrogen, 9 kg of water per kg.
        double kgPerHour = GeneratorSpec.FuelCell.FuelKg(200_000 * 3600.0);
        Assert.InRange(kgPerHour, 10.85, 10.95);
        Assert.Equal(9.0, GeneratorSpec.FuelCell.WaterKg(1e9) / GeneratorSpec.FuelCell.FuelKg(1e9), 9);
    }

    [Fact]
    public void LoadFollowingHoldsMinimumAndRating()
    {
        GeneratorSpec d = GeneratorSpec.Diesel;
        Assert.Equal(0.25 * d.RatedW, d.LoadFollow(0));
        Assert.Equal(200_000, d.LoadFollow(200_000));
        Assert.Equal(d.RatedW, d.LoadFollow(1e9));
    }
}
