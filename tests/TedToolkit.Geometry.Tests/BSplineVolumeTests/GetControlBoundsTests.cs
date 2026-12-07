namespace TedToolkit.Geometry.Tests;

internal sealed class VolumeControlBoundsTests
{
    /// <summary>Checks the complete control hull and its projected coordinates with a contained parameter sub-box.</summary>
    [Test]
    [Arguments("tilted", false)]
    [Arguments("flat-u", true)]
    public async Task Should_enclose_the_complete_lattice(string name, bool flatU)
    {
        var volume = BSplineVolumeFixture.Create(flatU);
        var bounds = volume.GetControlBounds(new(0, 8.25, 2, 1, 9, 3));
        var native = (await CurvatureSampleReference.Read())[$"spline-volume-{name}-bounds"];
        var domain = volume.ParameterDomain;
        var (u, v, w) = bounds.Oriented.Basis;
        var box = bounds.AxisAligned;
        var projected = bounds.Oriented.Intervals;
        double[] actual = [domain.Min.X, domain.Min.Y, domain.Min.Z, domain.Max.X, domain.Max.Y, domain.Max.Z,
            box.Min.X, box.Min.Y, box.Min.Z, box.Max.X, box.Max.Y, box.Max.Z,
            u.X, u.Y, u.Z, v.X, v.Y, v.Z, w.X, w.Y, w.Z,
            projected.Min.X, projected.Max.X, projected.Min.Y, projected.Max.Y, projected.Min.Z, projected.Max.Z];
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(native[i]).Within(1e-12);
        await Assert.That(volume.ControlPoints.ToArray().All(point => box.Contains(point))).IsTrue();
    }

    /// <summary>Checks refusal when the parameter box extends outside even though the lattice itself is unchanged.</summary>
    [Test]
    public async Task Should_reject_an_exterior_parameter_box()
    {
        var volume = BSplineVolumeFixture.Create();
        var native = (await CurvatureSampleReference.Read())["spline-volume-status"];
        await Assert.That(native[1]).IsEqualTo(1d);
        Action evaluate = () => volume.GetControlBounds(new(-2, 8, .5, 1, 9, 3));
        await Assert.That(evaluate).Throws<ArgumentOutOfRangeException>();
    }
}
