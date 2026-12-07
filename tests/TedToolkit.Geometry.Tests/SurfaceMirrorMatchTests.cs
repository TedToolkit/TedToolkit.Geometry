using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceMirrorMatchTests
{
    private const double Cos20 = 9.396926207859085;
    private const double Sin20 = 3.420201433256687;
    private static readonly Plane3d Plane = new(default, new(0, 2, 0));
    private static readonly SurfaceSeamBounds Held = new(1e-9, 1e-9, 1e-9);

    [Test]
    [Arguments("position", SurfaceSeamMatchOrder.Position, 3, .5)]
    [Arguments("tangent", SurfaceSeamMatchOrder.Tangent, 2, .5)]
    [Arguments("curvature", SurfaceSeamMatchOrder.Curvature, 3, .5)]
    [Arguments("reversed-maximum-v", SurfaceSeamMatchOrder.Curvature, 2, 0)]
    public async Task Should_match_rows_and_station_measurements_with_the_pinned_kernel(string name,
        SurfaceSeamMatchOrder order, int rows, double blend)
    {
        var reversed = name == "reversed-maximum-v";
        var input = reversed ? Deck().ReverseU().SwapUV() : Deck();
        var side = reversed ? SurfaceBoundarySides.MaximumV : SurfaceBoundarySides.MinimumU;
        var reference = await CurvatureSampleReference.Read();
        var result = input.MatchBoundaryToMirrorPlane(side, Plane, order, new(rows, blend));
        var surface = result.Surface;
        await SurfaceControlNetEditTests.CheckValues(Encode(surface), reference[$"mirror-match-{name}-net"], 3e-12);
        await SurfaceControlNetEditTests.CheckValues(
            [.. Encode(result.Before), .. Encode(result.After), .. result.RowDisplacements],
            reference[$"mirror-match-{name}-measure"], 5e-12);
        var domain = input.ActiveSurfaceBounds;
        for (var i = 0; i <= 12; i++)
        {
            var t = i / 12d;
            var seam = reversed ? new Point2d(domain.U.Evaluate(t), domain.Max.Y) : new(domain.Min.X, domain.V.Evaluate(t));
            var far = reversed ? new Point2d(seam.X, domain.Min.Y) : new(domain.Max.X, seam.Y);
            var (point, du, dv) = surface.EvaluateWithDerivatives(seam.X, seam.Y);
            await Assert.That(Math.Abs(point.Y)).IsLessThan(1e-13);
            await Assert.That(surface.Evaluate(far.X, far.Y).OffsetFrom(input.Evaluate(far.X, far.Y)).Length).IsLessThan(3e-12);
            if (order != SurfaceSeamMatchOrder.Position)
            {
                var across = reversed ? dv : du;
                await Assert.That(double.Hypot(across.X, across.Z)).IsLessThan(3e-12);
            }
        }
    }

    [Test]
    public async Task Should_build_the_matched_sheet_with_the_same_edge_ids_and_uv_lifts()
    {
        var input = BrepPrimitives.CreateRectangularSplineSheet(Deck(), null).WithTolerance(1e-7);
        var record = BrepConverter.ToRecordWithRadialUses(input);
        var (matched, after) = BrepOperations.MatchSplineSheetToMirrorPlane(record, new(3), Plane, SurfaceSeamMatchOrder.Tangent,
            new(2, .5), Held);
        var shape = BrepConverter.ToKernel(matched);
        var surface = shape.GetSplineSheetControlSurface();
        var data = (await CurvatureSampleReference.Read())["mirror-match-sheet"];
        await SurfaceControlNetEditTests.CheckValues([shape.Edges.Length, .. Encode(after), .. Positions(surface)], data, 4e-12);
        for (var i = 0; i < input.Edges.Length; i++)
        {
            await Assert.That(shape.Edges[i].StartVertex).IsEqualTo(input.Edges[i].StartVertex);
            await Assert.That(shape.Edges[i].EndVertex).IsEqualTo(input.Edges[i].EndVertex);
            var trim = shape.Loops[0].GetTrim(i);
            await Assert.That(trim.Edge).IsEqualTo(new BrepEdgeId(i));
            var edge = shape.GetEdge(trim.Edge!.Value);
            var bounded = edge.Curve.TryBoundLiftGap(trim.ParameterCurve, surface, out var distance, edge.Interval, sufficientBound: 1e-7);
            await Assert.That(bounded).IsTrue();
            await Assert.That(distance).IsLessThanOrEqualTo(1e-7);
        }
    }

    [Test]
    public async Task Should_refuse_a_fold_and_invalid_mirror_match_inputs()
    {
        var surface = Deck();
        var side = SurfaceBoundarySides.MinimumU;
        var order = SurfaceSeamMatchOrder.Tangent;
        var native = (await CurvatureSampleReference.Read())["mirror-match-refusals"];
        await SurfaceControlNetEditTests.CheckValues(native, [1, 1, 1, 1, 1], 0);
        await Assert.That(() => surface.MatchBoundaryToMirrorPlane(side, default, order, new(2))).Throws<ArgumentException>();
        await Assert.That(() => surface.MatchBoundaryToMirrorPlane(side, Plane, order, new(1))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => surface.MatchBoundaryToMirrorPlane(side, Plane, order, new(2, 1.1))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => Deck(fold: true).MatchBoundaryToMirrorPlane(side, Plane, order, new(2))).Throws<ArgumentException>();
        var rational = new BSplineSurface(1, 1, surface.ControlPoints, surface.KnotsU, surface.KnotsV, [1, 1, 1, 1]);
        await Assert.That(() => rational.MatchBoundaryToMirrorPlane(side, Plane, order, new(2))).Throws<ArgumentException>();
        var sheet = BrepPrimitives.CreateRectangularSplineSheet(surface, null);
        await Assert.That(() => sheet.MatchSplineSheetToMirrorPlane(new(3), Plane, order, new(2), Held with { Gap = double.NaN }))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => sheet.MatchSplineSheetToMirrorPlane(new(4), Plane, order, new(2), Held)).Throws<ArgumentOutOfRangeException>();
    }

    private static BSplineSurface Deck(bool fold = false) =>
        new(1, 1, [new(0, .25, 0), new(20, .25, 0), new(0, Cos20, Sin20), new(20, fold ? -Cos20 : Cos20, Sin20)],
            [2, 2, 8, 8], [-4, -4, 1, 1]);

    private static double[] Encode(BSplineSurface surface) =>
        [surface.DegreeU, surface.DegreeV, surface.KnotsU.Length, surface.KnotsV.Length,
            .. surface.KnotsU, .. surface.KnotsV, .. Positions(surface)];

    private static double[] Encode(SurfaceSeamBounds seam) => [seam.Gap, seam.NormalAngle, seam.CurvatureJump];

    private static IEnumerable<double> Positions(BSplineSurface surface) =>
        surface.ControlPoints.ToArray().SelectMany(point => new[] { point.X, point.Y, point.Z });
}
