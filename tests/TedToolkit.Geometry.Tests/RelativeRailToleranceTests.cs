namespace TedToolkit.Geometry.Tests;

internal sealed class RelativeRailToleranceTests
{
    [Test]
    public async Task Should_resolve_the_native_relative_tolerance_from_the_authored_profiles_or_the_sweep_width()
    {
        var first = new LineSegment3d(new(0, 0, 0), new(0, 0, 12));
        var second = new LineSegment3d(new(5, 0, 0), new(5, 0, 12));
        var profile = new LineSegment3d(first.Start, second.Start);
        var options = RailSkinOptions.Relative(.001) with { MaximumWires = 2 };
        var lofted = CaptureTolerance(() => BrepPrimitives.CreateSpatialRailLoft(
            [new([profile]), new([new LineSegment3d(first.End, second.End)])], [first, second], options));
        var swept = CaptureTolerance(() => BrepPrimitives.CreateTwoRailSweep([profile], first, second, options));
        var floor = CaptureTolerance(() => BrepPrimitives.CreateTwoRailSweep([profile], first, second,
            RailSkinOptions.Relative(1e-10) with { MaximumWires = 2 }));

        await Assert.That(lofted).IsEqualTo(.013).Within(1e-15);
        await Assert.That(swept).IsEqualTo(.005).Within(1e-15);
        await Assert.That(floor).IsEqualTo(1e-6);
        await Assert.That(() => RailSkinOptions.Relative(double.NaN)).Throws<ArgumentOutOfRangeException>();
    }

    private static double CaptureTolerance(Func<RailSkinResult> build)
    {
        try
        {
            build();
        }
        catch (RailSkinToleranceException reached)
        {
            return reached.Tolerance;
        }
        throw new InvalidOperationException("A two-wire budget cannot build a certified loft.");
    }
}
