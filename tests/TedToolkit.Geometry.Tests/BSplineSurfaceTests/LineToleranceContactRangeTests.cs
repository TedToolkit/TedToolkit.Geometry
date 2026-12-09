namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class LineToleranceContactRangeTests
{
    private const double Tolerance = 1.0001e-3;

    [Test]
    [Arguments(1d)]
    [Arguments(-1d)]
    public async Task Should_certify_the_shallow_secant_in_its_original_line_clock(double direction)
    {
        // solidcore/src/surface/surface/p10.rs::a_shallow_secant_s_crossings_are_typed_crossings
        var surface = Cylinder();
        const double y = 1 - 2e-3 / 22;
        var line = new Line3d(new(-direction, y, .5), new(2 * direction, 0, 0));
        var answer = surface.IntersectCurve(line, Tolerance, new(0, 1));
        var halfSpan = Math.Sqrt(1 - y * y) / 2;

        await Assert.That(answer.Points.Length).IsEqualTo(2);
        await Assert.That(answer.Overlaps.Length).IsEqualTo(0);
        await Assert.That(answer.ToleranceContactRanges.Length).IsEqualTo(1);
        var contact = answer.ToleranceContactRanges[0];
        await Assert.That(contact.SourceLine).IsEqualTo(line);
        await Assert.That(contact.CurveParameters.Min).IsEqualTo(.5 - halfSpan).Within(1e-12);
        await Assert.That(contact.CurveParameters.Max).IsEqualTo(.5 + halfSpan).Within(1e-12);
        await Assert.That(contact.CurveParameters.Min).IsEqualTo(answer.Points[0].CurveParameter);
        await Assert.That(contact.CurveParameters.Max).IsEqualTo(answer.Points[1].CurveParameter);
        await Assert.That(contact.Trace.EvaluateUv(contact.CurveParameters.Min)).IsEqualTo(answer.Points[0].SurfaceParameters);
        await Assert.That(contact.Trace.EvaluateUv(contact.CurveParameters.Max)).IsEqualTo(answer.Points[1].SurfaceParameters);

        var midpointGap = line.Evaluate(.5).OffsetFrom(contact.Trace.Evaluate(.5)).Length;
        await Assert.That(midpointGap).IsEqualTo(1 - y).Within(1e-12);
        await Assert.That(contact.GapUpperBound >= midpointGap && contact.GapUpperBound <= Tolerance).IsTrue();
        var maximumObservedGap = Enumerable.Range(0, 33).Max(i =>
        {
            var t = contact.CurveParameters.Evaluate(i / 32d);
            return line.Evaluate(t).OffsetFrom(contact.Trace.Evaluate(t)).Length;
        });
        await Assert.That(maximumObservedGap <= contact.GapUpperBound).IsTrue();
    }

    [Test]
    [Arguments(.98)]
    [Arguments(1d)]
    public async Task Should_keep_the_deeper_secant_and_tangent_as_point_contacts(double y)
    {
        var line = new Line3d(new(-1, y, .5), new(2, 0, 0));
        var answer = Cylinder().IntersectCurve(line, Tolerance, new(0, 1));
        await Assert.That(answer.Overlaps.Length).IsEqualTo(0);
        await Assert.That(answer.ToleranceContactRanges.Length).IsEqualTo(0);
        if (y == 1)
            await Assert.That(answer.Points.ToArray().Any(hit => Math.Abs(hit.CurveParameter - .5) <= 1e-6)).IsTrue();
        else
            await Assert.That(answer.Points.Length).IsEqualTo(2);
    }

    [Test]
    public async Task Should_refuse_a_range_ending_at_a_crease_touch()
    {
        var surface = new BSplineSurface(1, 1,
            [new(0, 0, .0003), new(0, 1, .0003), new(.5, 0, -.0003), new(.5, 1, -.0003),
                new(.75, 0, 0), new(.75, 1, 0), new(1, 0, -.0003), new(1, 1, -.0003)],
            [0, 0, .5, .75, 1, 1], [0, 0, 1, 1]);
        var line = new Line3d(new(0, .5, 0), new(1, 0, 0));
        var answer = surface.IntersectCurve(line, Tolerance, new(0, 1));

        await Assert.That(answer.Points.Length).IsEqualTo(2);
        await Assert.That(answer.Points[0].CurveParameter).IsEqualTo(.25).Within(1e-9);
        await Assert.That(answer.Points[1].CurveParameter).IsEqualTo(.75).Within(1e-9);
        await Assert.That(answer.Overlaps.Length).IsEqualTo(0);
        await Assert.That(answer.ToleranceContactRanges.Length).IsEqualTo(0);
    }

    private static BSplineSurface Cylinder() =>
        SurfaceOfRevolution3d.CreateBoundedCylinder(Frame3d.Identity, 1, 1).ToBSplineSurface();
}
