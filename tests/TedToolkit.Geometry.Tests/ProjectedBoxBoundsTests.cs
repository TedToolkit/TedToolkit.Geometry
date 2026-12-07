namespace TedToolkit.Geometry.Tests;

internal sealed class ProjectedBoxBoundsTests
{
    private static readonly Bounds3d Origin = new(new Point3d());
    private static readonly Vector3d View = new(0, 0, 1);
    private const double Angle = Math.PI / 90;

    [Test]
    [Arguments("min-close", true)]
    [Arguments("min-far", true)]
    [Arguments("max-close", false)]
    [Arguments("max-far", false)]
    public async Task Should_retain_and_exclude_ranges_in_the_scaled_native_metric(string name, bool minimize)
    {
        var native = await Native();
        var row = native[name];
        var target = new Bounds3d(new Point3d(row[1] / 4, 0, 3));
        await Assert.That(Origin.TryGetProjectedDistanceBounds(target, View.Scale(2), out var range)).IsTrue();
        await Assert.That(range.Contains(row[1])).IsTrue();
        await Assert.That(range.Length).IsLessThan(1e-12);
        const double tolerance = 1e-5;
        var retained = minimize ? range.Min <= 1 + tolerance : range.Max >= 1 - tolerance;
        await Assert.That(retained).IsEqualTo(row[0] == 1d);
    }

    [Test]
    [Arguments("forward")]
    [Arguments("backward")]
    [Arguments("one-degree")]
    [Arguments("oblique")]
    [Arguments("wide")]
    [Arguments("excluded")]
    [Arguments("coincident")]
    public async Task Should_match_native_directional_admission_and_bound_every_sample(string name)
    {
        var native = await Native();
        var row = native[name];
        var target = new Bounds3d(row[1], row[2], row[3], row[4], row[5], row[6]);
        await Assert.That(Origin.TryGetDirectedProjectedDistanceBounds(target, View, new(0, 1, 0),
            Angle, out var range, out var mayAlign)).IsTrue();
        await Assert.That(mayAlign).IsEqualTo(row[0] == 1d);
        for (var i = 0; i <= 8; i++)
        for (var j = 0; j <= 8; j++)
        {
            var x = double.Lerp(target.Min.X, target.Max.X, i / 8d);
            var y = double.Lerp(target.Min.Y, target.Max.Y, j / 8d);
            await Assert.That(range.Contains(double.Hypot(x, y))).IsTrue();
        }
    }

    [Test]
    public async Task Should_report_unbounded_or_unrepresentable_ranges_without_excluding_them()
    {
        var undefined = Bounds3d.Empty;
        await Assert.That(Origin.TryGetProjectedDistanceBounds(undefined, View, out _)).IsFalse();
        await Assert.That(Origin.TryGetDirectedProjectedDistanceBounds(undefined, View, new(0, 1, 0),
            Angle, out _, out var mayAlign)).IsFalse();
        await Assert.That(mayAlign).IsTrue();
        await Assert.That(Origin.TryGetProjectedDistanceBounds(new(new Point3d(double.MaxValue, 1, 0)),
            View, out _)).IsFalse();
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("projected_box", "TEDTOOLKIT_PROJECTED_BOX_REFERENCE");
}
