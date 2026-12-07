namespace TedToolkit.Geometry.Tests.CompositeCurve3dTests;

internal sealed class AffineSegmentEditingTests
{
    /// <summary>Checks immutable segment replacement and a transformed chain against the native parameters, jets and senses.</summary>
    [Test]
    public async Task Should_preserve_domains_when_transforming_and_rebuild_them_when_replacing_a_segment()
    {
        var first = Line(default, new(2, 0, 0), 2, 4);
        var second = Line(new(2, 2, 1), new(2, .1, 0), 5, 6);
        var original = new CompositeCurve3d([new(first, GapToNext: .1), new(second, Reversed: true, GapToNext: 3)], true);
        var mapping = new Transform3d(new(7, -4, 2), new(0, 2, 0), new(-3, 0, 0), new Vector3d(0, 0, .5));
        var moved = original.Transform(mapping);
        var reference = await ProjectedLoopOrientationTests.Reference();
        await Compare(moved, reference["transformed"]);
        await Assert.That(moved.Segments[0].GapToNext).IsEqualTo(.1);
        await Assert.That(moved.Segments[1].GapToNext).IsEqualTo(3);
        await Assert.That(moved.MeasureGapAfter(0)!.Value).IsEqualTo(.3).Within(2e-14);
        await Assert.That(ReferenceEquals(original.Transform(Transform3d.Identity), original)).IsTrue();

        var replacement = new CompositeCurveSegment(Line(new(2, 3, 0), new(2, 0, 0), 8, 11), GapToNext: 5);
        var edited = moved.WithSegment(1, replacement);
        await Compare(edited, reference["replacement"]);
        await Assert.That(edited.Segments[0].GapToNext).IsNull();
        await Assert.That(edited.Segments[1].GapToNext).IsEqualTo(5);
        await Assert.That(moved.Domain).IsEqualTo(new ParameterInterval(2, 5));
        await Assert.That(moved.Segments[0].GapToNext).IsEqualTo(.1);
        await Assert.That(original.Evaluate(2)).IsEqualTo(default(Point3d));
    }

    /// <summary>Checks nested reversal, spline break parameters and source derivatives after an affine edit.</summary>
    [Test]
    public async Task Should_keep_nested_chain_knots_and_derivatives_under_a_shear()
    {
        var spline = new BSplineCurve(1, [default, new(1, 0, 0), new(1, 2, 0)], [3, 3, 4, 6, 6]);
        var inner = new CompositeCurve3d([new(spline)]);
        var chain = new CompositeCurve3d([new(inner, Reversed: true), new(new LineSegment3d(default, new(2, 0, 0)))]);
        var transform = new Transform3d(new(4, -2, 5), new(2, 0, 1), new(1, 3, 0), new Vector3d(0, 0, 1));
        var moved = chain.Transform(transform);
        await Assert.That(moved.GetKnots().SequenceEqual(chain.GetKnots())).IsTrue();
        await Assert.That(moved.Segments[0].Curve is CompositeCurve3d).IsTrue();
        var parameters = new[] { 3d, 3.5, 5, 5.5, 6, 7 };
        foreach (var parameter in parameters)
        foreach (var side in new[] { SplineKnotSide.Left, SplineKnotSide.Right })
        {
            var source = chain.EvaluateJet(parameter, side);
            var actual = moved.EvaluateJet(parameter, side);
            await Assert.That(actual.Position.OffsetFrom(transform.Transform(source.Position)).Length).IsLessThan(5e-14);
            await Assert.That(actual.FirstDerivative.Subtract(transform.Transform(source.FirstDerivative)).Length).IsLessThan(5e-14);
        }
    }

    private static BSplineCurve Line(Point3d start, Point3d end, double min, double max) =>
        new(1, [start, end], [min, min, max, max]);

    private static async Task Compare(CompositeCurve3d curve, double[] row)
    {
        await Assert.That(curve.Domain).IsEqualTo(new ParameterInterval(row[0], row[1]));
        await Assert.That(curve.IsClosed).IsEqualTo(row[2] != 0);
        var cursor = 3;
        for (var i = 0; i < curve.Segments.Length; i++)
        {
            var domain = curve.GetSegmentDomain(i);
            var segment = curve.Segments[i];
            await Assert.That(domain).IsEqualTo(new ParameterInterval(row[cursor], row[cursor + 1]));
            await Assert.That(segment.Curve.DomainStart).IsEqualTo(row[cursor + 2]);
            await Assert.That(segment.Curve.DomainEnd).IsEqualTo(row[cursor + 3]);
            await Assert.That(segment.Reversed).IsEqualTo(row[cursor + 4] == 0);
            cursor += 5;
            foreach (var fraction in new[] { 0d, .4, 1d })
            {
                var side = fraction == 1 ? SplineKnotSide.Left : SplineKnotSide.Right;
                var jet = curve.EvaluateJet(domain.Evaluate(fraction), side);
                var point = AdvancedSplineGeometryParityTests.ReadPoint(row, cursor);
                var derivative = new Vector3d(row[cursor + 3], row[cursor + 4], row[cursor + 5]);
                await Assert.That(jet.Position.OffsetFrom(point).Length).IsLessThan(2e-13);
                await Assert.That(jet.FirstDerivative.Subtract(derivative).Length).IsLessThan(2e-13);
                cursor += 6;
            }
        }
        await Assert.That(cursor).IsEqualTo(row.Length);
    }
}
