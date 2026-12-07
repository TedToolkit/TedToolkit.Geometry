namespace TedToolkit.Geometry.Tests;

internal sealed class PointSetSummaryTests
{
    [Test]
    [Arguments("symmetric")]
    [Arguments("triangle")]
    [Arguments("translated")]
    [Arguments("single")]
    [Arguments("repeated")]
    [Arguments("subnormal-distance")]
    [Arguments("nan")]
    [Arguments("nonfinite")]
    [Arguments("centroid-overflow")]
    [Arguments("order-overflow")]
    [Arguments("distance-overflow")]
    [Arguments("empty")]
    public async Task Should_match_native_planar_point_set_statistics(string name)
    {
        var native = await SolidCoreReference.ReadObservations("point_set_summary", "TEDTOOLKIT_POINT_SET_SUMMARY_REFERENCE");
        var expected = native[name];
        var accepted = PointSetFitting.TrySummarize(CreateCase(name), out var summary);
        await Assert.That(accepted).IsEqualTo(expected[0] == 1);
        if (accepted)
        {
            await Assert.That(summary.Centroid).IsEqualTo(new Point2d(expected[1], expected[2]));
            await Assert.That(summary.MeanDistance).IsEqualTo(expected[3]);
        }
        else
            await Assert.That(summary).IsEqualTo(default(PointSetSummary2d));
    }

    private static Point2d[] CreateCase(string name) => name switch
    {
        "symmetric" => [new(-2, 0), new(2, 0), new(0, -1), new(0, 1)],
        "triangle" => [default, new(6, 0), new(0, 3)],
        "translated" => [new(1e12 - 3, -1e12), new(1e12 + 3, -1e12)],
        "single" => [new(-7, 11)],
        "repeated" => [new(-2, 3), new(-2, 3), new(-2, 3), new(-2, 3)],
        "subnormal-distance" => [new(1e-200, 0), new(-1e-200, 0)],
        "nan" => [new(double.NaN, 0)],
        "nonfinite" => [new(0, double.PositiveInfinity)],
        "centroid-overflow" => [new(double.MaxValue, 0), new(double.MaxValue, 0)],
        "order-overflow" => [new(double.MaxValue, 0), new(double.MaxValue, 0), new(-double.MaxValue, 0)],
        "distance-overflow" => [new(1e155, 0), new(-1e155, 0)],
        "empty" => [],
        _ => throw new ArgumentOutOfRangeException(nameof(name)),
    };
}
