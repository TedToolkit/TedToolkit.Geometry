namespace TedToolkit.Geometry.Tests;

internal static class VolumeCompositionFixture
{
    internal static VolumeMap3d Create()
    {
        _ = Frame3d.TryCreate(new(3, -2, 1.5), new(1, 0, 0), new(0, .8, -.6), out var first);
        _ = Frame3d.TryCreate(new(.2, -.3, .4), new(0, 1, 0), new(-.8, 0, .6), out var last);
        var twist = new TwistVolume(first, 6);
        var bend = new BendVolume(Frame3d.Identity, 2.7, 1e-4);
        return twist.Then(bend.Then(new UnbendVolume(last, 3.2, 1e-4)));
    }

    internal static async Task Compare(Point3d point, double[] expected, int offset = 0)
    {
        await Assert.That(point.X).IsEqualTo(expected[offset]).Within(2e-11);
        await Assert.That(point.Y).IsEqualTo(expected[offset + 1]).Within(2e-11);
        await Assert.That(point.Z).IsEqualTo(expected[offset + 2]).Within(2e-11);
    }
}
