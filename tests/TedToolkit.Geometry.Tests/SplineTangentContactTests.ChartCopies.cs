namespace TedToolkit.Geometry.Tests;

internal sealed partial class SplineTangentContactTests
{
    [Test]
    [Arguments("corner-alias-second", 0d, false, false)]
    [Arguments("corner-alias-first", 0d, true, false)]
    [Arguments("separate-corner", .01, false, false)]
    [Arguments("edge-interior-alias", 0d, false, true)]
    public async Task Should_trace_each_boundary_copy_from_one_spatial_node(string name, double cornerGap, bool swapped, bool interior)
    {
        var native = (await ReadObservations())[name];
        var plane = Patch("plane", 0, 0, false);
        var latitude = interior ? .25 : 0;
        var folded = FoldedContact(cornerGap, latitude, interior);
        var foldedDomain = interior ? new Bounds2d(0, .21, 1, .29) : new(0, 0, 1, .04);
        var center = new Point2d(.5, .5);
        var boundary = new Point2d(0, latitude);
        var (a, da, b, db, seed) = swapped
            ? (folded, foldedDomain, plane, Full, new SurfaceIntersectionSample(default, boundary, center))
            : (plane, Full, folded, foldedDomain, new(default, center, boundary));

        var result = SurfaceIntersections.FindSplineContactSections(a, da, b, db, [seed]);

        await Assert.That(result.Curves.Length).IsEqualTo((int)native[0]);
        await Assert.That(result.Junctions.Length).IsEqualTo((int)native[1]);
        var node = result.Junctions[0];
        await Assert.That(node.Point.OffsetFrom(default).Length).IsLessThanOrEqualTo(1e-12);
        await Assert.That(swapped ? node.FirstParameters : node.SecondParameters).IsEqualTo(boundary);
        var available = result.Curves.ToArray().ToList();
        for (var i = 2; i < native.Length; i += 8)
        {
            var vertex = new Point3d(native[i], native[i + 1], native[i + 2]);
            var outside = new Point3d(native[i + 3], native[i + 4], native[i + 5]);
            var piece = available.MinBy(c => EndGap(c.Curve, outside))!;
            available.Remove(piece);
            await Assert.That(EndGap(piece.Curve, outside)).IsLessThanOrEqualTo(3 * Tolerance);
            await Assert.That(piece.Kind).IsEqualTo(SplineSectionKind.Crossing);
            var parameter = piece.Curve.Evaluate(piece.Curve.DomainStart).OffsetFrom(vertex).Length <=
                piece.Curve.Evaluate(piece.Curve.DomainEnd).OffsetFrom(vertex).Length ? piece.Curve.DomainStart : piece.Curve.DomainEnd;
            await Assert.That(piece.Curve.Evaluate(parameter).OffsetFrom(vertex).Length).IsLessThanOrEqualTo(1e-9);
            var uv = (swapped ? piece.FirstParameters : piece.SecondParameters).Evaluate(parameter);
            await Assert.That(uv.X).IsEqualTo(native[i + 6]).Within(1e-11);
            await Assert.That(uv.Y).IsEqualTo(native[i + 7]).Within(1e-11);
            await AssertFittedLifts(a, b, da, db, piece, closed: false);
        }

        static double EndGap(BSplineCurve curve, Point3d point) => Math.Min(curve.Evaluate(curve.DomainStart).OffsetFrom(point).Length,
            curve.Evaluate(curve.DomainEnd).OffsetFrom(point).Length);
    }

    [Test]
    public async Task Should_keep_distinct_uv_endpoints_when_a_branch_returns_to_the_same_model_point()
    {
        var plane = Patch("plane", 0, 0, false);
        var folded = FoldedContact(0, 0, false);
        Point3d[] known = [default];

        var trace = SurfaceIntersections.TraceSplineContact(plane, Full, folded, Full, new(.5, .5), default,
            new(1, .5, 0), SplineContactTraceMode.Crossing, knownJunctions: known);

        await Assert.That(trace.End is SplineContactTraceEnd.Boundary or SplineContactTraceEnd.Junction).IsTrue();
        var samples = trace.Samples.ToArray();
        await Assert.That(samples.Length).IsGreaterThan(5);
        await Assert.That(samples[0].Sample.SecondParameters).IsEqualTo(default);
        await Assert.That(samples[^1].Sample.SecondParameters.X).IsEqualTo(1d).Within(1e-8);
        await Assert.That(samples[^1].Sample.Point.OffsetFrom(samples[0].Sample.Point).Length).IsLessThanOrEqualTo(1e-7);
        for (var i = 1; i < samples.Length; i++)
            await Assert.That(samples[i].Sample.SecondParameters.X).IsGreaterThan(samples[i - 1].Sample.SecondParameters.X);
    }

    private static BSplineSurface FoldedContact(double cornerGap, double latitude, bool closedEdge)
    {
        double[] x = [0, .25, 0, -.25, 0];
        double[] h = [0, .25, 1d / 3, .25, 0];
        double[] h2 = [0, 0, 1d / 6, 0, 0];
        double[] square = [latitude * latitude, -latitude * (1 - latitude), (1 - latitude) * (1 - latitude)];
        var points = new Point3d[15];
        for (var i = 0; i < 5; i++)
        for (var j = 0; j < 3; j++)
        {
            var u = i / 4d;
            var v = j / 2d - latitude;
            var z = square[j] * (closedEdge ? 1 : 1 + .02 * u) - 2.5 * h[i] * v + h2[i];
            points[3 * i + j] = new(x[i] + cornerGap * u, v, z);
        }
        return new(4, 2, points, [0, 0, 0, 0, 0, 1, 1, 1, 1, 1], [0, 0, 0, 1, 1, 1], Enumerable.Repeat(1d, 15).ToArray());
    }
}
