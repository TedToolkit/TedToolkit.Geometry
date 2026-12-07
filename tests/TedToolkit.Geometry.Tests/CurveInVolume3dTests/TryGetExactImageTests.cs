namespace TedToolkit.Geometry.Tests;

internal sealed class CurveInVolumeExactImageTests
{
    /// <summary>Replays the native embedded points on a circular image and checks source traversal in the new radians chart.</summary>
    [Test]
    [Arguments("bend-arc", .5, 3.25)]
    [Arguments("bend-reverse", 3.25, .5)]
    [Arguments("bend-zero", -.75, 1.5)]
    public async Task Should_create_the_directed_bend_arc(string scenario, double first, double last)
    {
        var bend = new BendVolume(Frame3d.Identity, 2.5, 1e-4);
        var curve = new CurveInVolume3d(new LineSegment3d(new(2.2, first, 1.25), new(2.2, last, 1.25)), bend);
        var native = (await CurvatureSampleReference.Read())[$"analytic-volume-{scenario}"];
        await Assert.That(native[0]).IsEqualTo(1d);
        await Assert.That(curve.TryGetExactImage(out var image)).IsTrue();
        var arc = (CircularArc3d)image!;
        await Assert.That(arc.Circle.Radius).IsEqualTo(2.2).Within(2e-13);
        await Assert.That(arc.EndAngleRadians).IsEqualTo(Math.Abs(last - first) / 2.5).Within(2e-13);
        for (var i = 0; i < 5; i++)
        {
            var point = arc.Circle.Evaluate(arc.EndAngleRadians * i / 4);
            await VolumeCompositionFixture.Compare(point, native, 4 + 6 * i);
            var at = 31 + 3 * i;
            var onNativeArc = new Point3d(native[at], native[at + 1], native[at + 2]);
            await Assert.That(arc.ClosestPointTo(onNativeArc).Distance).IsLessThan(2e-11);
        }
    }

    /// <summary>Checks an ordered rational generator and an affine-to-bend-to-unbend chain in their independent parameterizations.</summary>
    [Test]
    public async Task Should_extract_the_geometric_image_of_an_ordered_rational_curve()
    {
        var bend = new BendVolume(Frame3d.Identity, 2.5, 1e-4);
        var unbend = new UnbendVolume(Frame3d.Identity, 2.5, 1e-4);
        var spline = new BSplineCurve(2, [new(2.2, .5, 1.25), new(2.2, .8, 1.25), new(2.2, 3.25, 1.25)],
            [0, 0, 0, 1, 1, 1], [1, 2.5, .8]);
        var embedded = new CurveInVolume3d(spline, new AffineVolume(Transform3d.Identity).Then(bend).Then(unbend));
        await Assert.That(embedded.TryGetExactImage(out var result)).IsTrue();
        var line = (LineSegment3d)result!;
        foreach (var parameter in new[] { 0d, .1, .35, .7, 1d })
            await Assert.That(line.ClosestPointTo(spline.Evaluate(parameter)).Distance).IsLessThan(2e-13);
        await Assert.That(line.Start.OffsetFrom(spline.Evaluate(0)).Length).IsLessThan(2e-13);
        await Assert.That(line.End.OffsetFrom(spline.Evaluate(1)).Length).IsLessThan(2e-13);
    }

    /// <summary>Checks the exact line image of a coaxial arc and refusal when the unbend cuts its traversal in two.</summary>
    [Test]
    [Arguments("unbend-line", .35, 1.2, true)]
    [Arguments("unbend-cut", 2.7, 3.4, false)]
    public async Task Should_unbend_a_single_angular_branch(string scenario, double start, double end, bool connected)
    {
        var frame = Frame3d.Identity.Translate(new(0, 0, 1.25));
        var arc = new CircularArc3d(new(frame, 2.2), start, end);
        var unbend = new UnbendVolume(Frame3d.Identity, 2.5, 1e-4);
        var embedded = new CurveInVolume3d(arc, unbend);
        var native = (await CurvatureSampleReference.Read())[$"analytic-volume-{scenario}"];
        await Assert.That(native[0]).IsEqualTo(1d);
        await Assert.That(embedded.TryGetExactImage(out var image)).IsEqualTo(connected);
        if (!connected)
        {
            await Assert.That(image).IsNull();
            var nativeMidpoint = native[38];
            await Assert.That(Math.Abs(nativeMidpoint)).IsLessThan(1d);
            await Assert.That(Math.Abs(embedded.Evaluate(3.05).Y)).IsGreaterThan(6d);
            return;
        }
        var line = (LineSegment3d)image!;
        await VolumeCompositionFixture.Compare(line.Start, native, 31);
        await VolumeCompositionFixture.Compare(line.End, native, 43);
        for (var i = 0; i < 5; i++)
        {
            var at = 4 + 6 * i;
            var point = new Point3d(native[at], native[at + 1], native[at + 2]);
            await Assert.That(line.ClosestPointTo(point).Distance).IsLessThan(2e-11);
        }
    }
}
