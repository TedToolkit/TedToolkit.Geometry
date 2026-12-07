using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceBoundaryMatchTests
{
    private static readonly SurfaceBoundarySides MinimumU = SurfaceBoundarySides.MinimumU;
    private static readonly SurfaceSeamBounds Held = new(1e-9, 1e-9, 1e-9);
    private static readonly double[] TargetKnots = [2, 2, 7, 7];
    private static readonly Point2d[] FlatAcross = [default, new(-10, 0)];
    private static readonly Point2d[] ArcAcross = [default, new(-5, 0), new(-10, -2)];

    [Test]
    [Arguments("position-one", SurfaceSeamMatchOrder.Position, 1)]
    [Arguments("position-three", SurfaceSeamMatchOrder.Position, 3)]
    [Arguments("tangent", SurfaceSeamMatchOrder.Tangent, 2)]
    [Arguments("curvature", SurfaceSeamMatchOrder.Curvature, 3)]
    [Arguments("reversed-refinement", SurfaceSeamMatchOrder.Curvature, 3)]
    [Arguments("crease", SurfaceSeamMatchOrder.Position, 2)]
    public async Task Should_match_the_native_net_and_continuity_measurements(string scenario, SurfaceSeamMatchOrder order, int count)
    {
        var source = Flat(order == SurfaceSeamMatchOrder.Position ? 1 : 0);
        var (target, side) = Target(scenario);
        var result = source.MatchBoundaryTo(MinimumU, target, side, order, new(count, .5));
        var reference = await CurvatureSampleReference.Read();
        await SurfaceControlNetEditTests.CheckValues(Encode(result.Surface), reference[$"boundary-match-{scenario}-net"], 8e-12);
        await SurfaceControlNetEditTests.CheckValues(
            [.. Encode(result.Before), .. Encode(result.After), .. result.RowDisplacements],
            reference[$"boundary-match-{scenario}-measure"], 8e-12);
        await Assert.That(result.After.Gap).IsLessThan(1e-11);

        var (u0, u1) = source.DomainU;
        var (_, v1) = source.DomainV;
        if (scenario != "reversed-refinement")
            for (var j = 0; j <= 8; j++)
            {
                var fraction = j / 8d;
                var v = source.ActiveSurfaceBounds.V.Evaluate(fraction);
                var targetV = target.ActiveSurfaceBounds.V.Evaluate(fraction);
                await Assert.That(result.Surface.Evaluate(u0, v).OffsetFrom(target.Evaluate(target.DomainU.Start, targetV)).Length).IsLessThan(1e-11);
            }
        for (var j = 0; j <= 8; j++)
        {
            var at = source.ActiveSurfaceBounds.V.Evaluate(j / 8d);
            await Assert.That(result.Surface.Evaluate(u1, at).OffsetFrom(source.Evaluate(u1, at)).Length).IsLessThan(1e-11);
        }
        if (scenario == "tangent")
            await Assert.That(result.Before.NormalAngle).IsEqualTo(Math.PI / 90).Within(1e-13);
        if (scenario == "curvature")
        {
            await Assert.That(result.Before.CurvatureJump).IsEqualTo(.04).Within(1e-13);
            await Assert.That(result.After.CurvatureJump).IsLessThan(1e-12);
        }
        if (scenario == "reversed-refinement")
        {
            await Assert.That(result.Surface.DegreeV).IsEqualTo(2);
            await Assert.That(result.Surface.KnotsV.Contains(-.25)).IsTrue();
            await Assert.That(result.Surface.Evaluate(u0, v1)).IsEqualTo(new Point3d(0, 10, 0));
        }
    }

    [Test]
    public async Task Should_match_portable_edges_and_preserve_target_and_source_topology()
    {
        var original = Sheet(Flat(0));
        var target = Sheet(Panel(ArcAcross, [0, 10], [0, 0], TargetKnots, 1));
        var portable = BrepConverter.ToRecordWithRadialUses(original);
        var master = BrepConverter.ToRecordWithRadialUses(target);
        var (record, seam) = BrepOperations.MatchSplineSheetEdge(portable, new(3), master, new(3),
            SurfaceSeamMatchOrder.Curvature, new(3, .5), Held);
        var result = BrepConverter.ToKernel(record);
        var surface = result.GetSplineSheetControlSurface();
        var reference = (await CurvatureSampleReference.Read())["boundary-match-sheet"];
        await SurfaceControlNetEditTests.CheckValues([result.Edges.Length, .. Encode(seam), .. Positions(surface)], reference, 8e-12);
        await Assert.That(target.GetSplineSheetControlSurface().ControlPoints[5]).IsEqualTo(new Point3d(-10, 10, -2));
        await Assert.That(original.GetSplineSheetControlSurface().ControlPoints[0]).IsEqualTo(default(Point3d));
        for (var i = 0; i < result.Edges.Length; i++)
        {
            var trim = result.Loops[0].GetTrim(i);
            var edge = result.Edges[i];
            await Assert.That(trim.Edge).IsEqualTo(original.Loops[0].GetTrim(i).Edge);
            await Assert.That(edge.StartVertex).IsEqualTo(original.Edges[i].StartVertex);
            await Assert.That(edge.EndVertex).IsEqualTo(original.Edges[i].EndVertex);
            var enclosed = edge.Curve.TryBoundLiftGap(trim.ParameterCurve, surface, out var bound, edge.Interval, sufficientBound: 1e-7);
            await Assert.That(enclosed).IsTrue();
            await Assert.That(bound).IsLessThanOrEqualTo(1e-7);
        }
    }

    [Test]
    public async Task Should_reject_incompatible_spline_forms_and_undefined_tangent_planes()
    {
        var settings = new SurfaceSeamMatchRows(3, .5);
        var order = SurfaceSeamMatchOrder.Curvature;
        var source = Flat(0);
        var arc = Panel(ArcAcross, [0, 10], [0, 0], TargetKnots, 1);
        var rational = new BSplineSurface(1, 1, source.ControlPoints, source.KnotsU, source.KnotsV, [1, 1, 1, 1]);
        var point = Panel(FlatAcross, [0, 0], [0, 0], TargetKnots, 1);
        var reference = (await CurvatureSampleReference.Read())["boundary-match-refusals"];
        await SurfaceControlNetEditTests.CheckValues(reference, [1, 1, 1, 1, 1, 1], 0);
        await Assert.That(() => rational.MatchBoundaryTo(MinimumU, arc, MinimumU, order, settings)).Throws<ArgumentException>();
        await Assert.That(() => source.MatchBoundaryTo(MinimumU, point, MinimumU, order, settings)).Throws<ArgumentException>();
        await Assert.That(() => source.MatchBoundaryTo(MinimumU, arc, MinimumU, order, new(2))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => source.MatchBoundaryTo(MinimumU, arc, MinimumU, order, new(3, -.5))).Throws<ArgumentOutOfRangeException>();
        var sheet = Sheet(source);
        var other = Sheet(arc);
        await Assert.That(() => sheet.MatchSplineSheetEdge(new(4), other, new(3), order, settings, Held)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => sheet.MatchSplineSheetEdge(new(3), other, new(3), order, settings, Held with { Gap = -1 }))
            .Throws<ArgumentOutOfRangeException>();
    }

    private static (BSplineSurface Surface, SurfaceBoundarySides Side) Target(string scenario) => scenario switch
    {
        "position-one" or "position-three" => (Panel(FlatAcross, [0, 10], [0, 0], TargetKnots, 1), MinimumU),
        "tangent" => (Panel([default, new(-9.993908270190958, .3489949670250097)], [0, 10], [0, 0], TargetKnots, 1), MinimumU),
        "curvature" => (Panel(ArcAcross, [0, 10], [0, 0], TargetKnots, 1), MinimumU),
        "reversed-refinement" => (Panel([new(-10, -2), new(-5, 0), default], [10, 7, 3, 0], [0, .25, .125, 0],
            [2, 2, 2, 3.25, 7, 7, 7], 2).SwapUV(), SurfaceBoundarySides.MaximumV),
        "crease" => (Panel(FlatAcross, [0, 5, 10], [0, .125, .75], [2, 2, 4.5, 7, 7], 1), MinimumU),
        _ => throw new ArgumentOutOfRangeException(nameof(scenario)),
    };

    private static BSplineSurface Flat(double z) =>
        new(1, 1, [new(0, 0, z), new(0, 10, z), new(10, 0, z), new(10, 10, z)], [2, 2, 8, 8], [-4, -4, 1, 1]);

    private static BSplineSurface Panel(Point2d[] across, double[] y, double[] rise, double[] knots, int degree)
    {
        var controls = across.SelectMany(p => y.Select((v, i) => new Point3d(p.X, v, p.Y + rise[i]))).ToArray();
        var u = new double[2 * across.Length];
        u.AsSpan(..across.Length).Fill(-2);
        u.AsSpan(across.Length).Fill(3);
        return new(across.Length - 1, degree, controls, u, knots);
    }

    private static Brep Sheet(BSplineSurface surface) => BrepPrimitives.CreateRectangularSplineSheet(surface, null).WithTolerance(1e-7);

    private static double[] Encode(BSplineSurface surface) =>
        [surface.DegreeU, surface.DegreeV, surface.KnotsU.Length, surface.KnotsV.Length,
            .. surface.KnotsU, .. surface.KnotsV, .. Positions(surface)];

    private static IEnumerable<double> Positions(BSplineSurface surface) =>
        surface.ControlPoints.ToArray().SelectMany(point => new[] { point.X, point.Y, point.Z });

    private static double[] Encode(SurfaceSeamBounds seam) => [seam.Gap, seam.NormalAngle, seam.CurvatureJump];
}
