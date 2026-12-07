namespace TedToolkit.Geometry.Tests;

internal sealed class VolumeInverseParameterGuessTests
{
    /// <summary>Checks the nearest-control seed and the first-control tie break in W-fastest order.</summary>
    [Test]
    [Arguments("origin", 0d, 0d, 0d)]
    [Arguments("interior", -3d, 3d, 2.25)]
    [Arguments("far", -8d, 5d, 6d)]
    [Arguments("tie", 0d, 0d, .5)]
    public async Task Should_average_the_knots_at_the_nearest_control(string name, double x, double y, double z)
    {
        var volume = BSplineVolumeFixture.Create();
        var native = (await CurvatureSampleReference.Read())[$"spline-volume-guess-{name}"];
        var point = volume.GetInverseParameterGuess(new(x, y, z));
        await Assert.That(point.X).IsEqualTo(native[0]).Within(1e-14);
        await Assert.That(point.Y).IsEqualTo(native[1]).Within(1e-14);
        await Assert.That(point.Z).IsEqualTo(native[2]).Within(1e-14);
        await Assert.That(volume.ParameterDomain.Contains(point)).IsTrue();
    }
}
