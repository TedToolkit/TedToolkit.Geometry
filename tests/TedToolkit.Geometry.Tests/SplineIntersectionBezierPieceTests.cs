namespace TedToolkit.Geometry.Tests;

internal sealed class SplineIntersectionBezierPieceTests
{
    [Test]
    [Arguments("cell-cross")]
    [Arguments("cell-rational")]
    [Arguments("cell-slab")]
    [Arguments("cell-folded")]
    public async Task Should_match_pinned_cell_classification_and_refinement(string name)
    {
        var observed = await SolidCoreReference.ReadObservations("spline_trace_runs", "TEDTOOLKIT_SPLINE_TRACE_RUNS_SOLIDCORE_REFERENCE");
        var expected = observed[name];
        var (first, second) = Input(name);
        await Assert.That(first.ClassifyIntersectionWith(second, .1)).IsEqualTo((SplineIntersectionCellRelation)expected[0]);
        await Assert.That(first.ClassifyIntersectionWith(second, .2)).IsEqualTo((SplineIntersectionCellRelation)expected[1]);
        await Assert.That(second.ClassifyIntersectionWith(first, .1)).IsEqualTo((SplineIntersectionCellRelation)expected[0]);
        await Assert.That(first.GetControlPolygonLength(SurfaceParameterAxis.U)).IsEqualTo(expected[2]).Within(1e-12);
        await Assert.That(first.GetControlPolygonLength(SurfaceParameterAxis.V)).IsEqualTo(expected[3]).Within(1e-12);
        var hasCone = first.TryGetControlNormalCone(out var cone);
        await Assert.That(hasCone).IsEqualTo(expected[4] == 1);
        if (hasCone)
        {
            await Assert.That(cone.Axis.Subtract(new(expected[5], expected[6], expected[7])).Length).IsLessThanOrEqualTo(1e-12);
            await Assert.That(cone.HalfAngle).IsEqualTo(expected[8]).Within(4e-8);
            var domain = first.Surface.ActiveSurfaceBounds;
            for (var i = 1; i < 8; i++)
            for (var j = 1; j < 8; j++)
            {
                var (_, u, v) = first.Surface.EvaluateWithDerivatives(domain.U.Evaluate(i / 8d), domain.V.Evaluate(j / 8d));
                await Assert.That(u.Cross(v).AngleTo(cone.Axis)).IsLessThanOrEqualTo(cone.HalfAngle + 1e-12);
            }
        }

        await CheckSplit(SurfaceParameterAxis.U, 9);
        await CheckSplit(SurfaceParameterAxis.V, 20);

        async Task CheckSplit(SurfaceParameterAxis axis, int offset)
        {
            var (low, high) = first.Split(axis);
            var alongU = axis == SurfaceParameterAxis.U;
            var left = low.Surface.ActiveSurfaceBounds;
            var right = high.Surface.ActiveSurfaceBounds;
            await Assert.That(alongU ? left.Max.X : left.Max.Y).IsEqualTo(expected[offset]);
            await Assert.That(alongU ? right.Min.X : right.Min.Y).IsEqualTo(expected[offset]);
            await CheckCell(low, offset + 1);
            await CheckCell(high, offset + 6);
        }

        async Task CheckCell(SplineIntersectionBezierPiece child, int offset)
        {
            await Assert.That(child.ContinuesAfterU).IsEqualTo(expected[offset] == 1);
            await Assert.That(child.ContinuesAfterV).IsEqualTo(expected[offset + 1] == 1);
            var uv = child.Surface.ActiveSurfaceBounds.Midpoint;
            var point = child.Surface.Evaluate(uv.X, uv.Y);
            await Assert.That(point.OffsetFrom(new(expected[offset + 2], expected[offset + 3], expected[offset + 4])).Length)
                .IsLessThanOrEqualTo(1e-12);
            await Assert.That(point.OffsetFrom(first.Surface.Evaluate(uv.X, uv.Y)).Length).IsLessThanOrEqualTo(1e-12);
        }
    }

    private static (SplineIntersectionBezierPiece First, SplineIntersectionBezierPiece Second) Input(string name)
    {
        var d = Math.Sqrt(.5);
        var flat = Bilinear([new(-2, -2, .2), new(-2, 2, .2), new(2, -2, .2), new(2, 2, .2)]);
        var vertical = Bilinear([new(-2 * d, -2 * d, -2), new(-2 * d, -2 * d, 2), new(2 * d, 2 * d, -2), new(2 * d, 2 * d, 2)]);
        return name switch
        {
            "cell-cross" => (flat, vertical),
            "cell-rational" => (new(new BSplineSurface(2, 1,
                [new(1, 0, 0), new(1, 0, 1), new(1, 1, 0), new(1, 1, 1), new(0, 1, 0), new(0, 1, 1)],
                [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], [1, 1, d, d, 1, 1]), true, false), flat),
            "cell-slab" => (Bilinear([new(-2, -2, -2), new(-2, 2, -2), new(2, -2, 2), new(2, 2, 2)]),
                Bilinear([new(-2, -2, -1.8), new(-2, 2, -1.8), new(2, -2, 2.2), new(2, 2, 2.2)])),
            "cell-folded" => (Bilinear([new(0, 0, 0), new(0, 1, 0), new(1, 1, 0), new(1, 0, 0)]), vertical),
            _ => throw new ArgumentException("Unknown Bézier cell case.", nameof(name)),
        };

        static SplineIntersectionBezierPiece Bilinear(Point3d[] points) =>
            new(new BSplineSurface(1, 1, points, [-2, -2, 2, 2], [-2, -2, 2, 2]), false, false);
    }
}
