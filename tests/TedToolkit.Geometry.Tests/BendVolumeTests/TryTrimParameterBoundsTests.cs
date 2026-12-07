namespace TedToolkit.Geometry.Tests;

internal sealed class BendParameterBoundsTests
{
    /// <summary>Compares clipping of the radial half space and periodic normalization with the pinned native implementation.</summary>
    [Test]
    [Arguments("inside", 0d, -1d, 2d, 4d)]
    [Arguments("shifted", 1d, 15.5, 2d, 17d)]
    [Arguments("lower-shifted", 1d, -17d, 2d, -15.5)]
    [Arguments("seam", 1d, 7.82, 2d, 8d)]
    [Arguments("whole", 1d, -20d, 2d, 15d)]
    [Arguments("null-radius", -2d, -1d, 0d, 4d)]
    public async Task Should_trim_and_shift_to_the_primary_bend_domain(string scenario, double x0, double y0, double x1, double y1)
    {
        var bend = new BendVolume(Frame3d.Identity, 2.5, 1e-4);
        var native = (await CurvatureSampleReference.Read())[$"bend-trim-{scenario}"];
        var ok = bend.TryTrimParameterBounds(new(x0, y0, -2, x1, y1, 3), out var bounds);
        await Assert.That(ok).IsEqualTo(native[0] != 0);
        if (ok)
        {
            await VolumeCompositionFixture.Compare(bounds.Min, native, 1);
            await VolumeCompositionFixture.Compare(bounds.Max, native, 4);
        }
        else
            await Assert.That(bounds.IsInitial).IsTrue();
    }
}
