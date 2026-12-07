namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class PlanSplineSeamInGapTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_move_the_spline_chart_into_the_gap_between_selected_trims(bool swap)
    {
        var body = CreatePatch(swap, .15, .65);
        var face = new BrepFaceId(0);
        var original = body.GetFace(face).NurbsForm;
        var axis = swap ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;
        var closed = swap ? original.ActiveSurfaceBounds.V : original.ActiveSurfaceBounds.U;
        var selected = swap ? new BrepEdgeId[] { new(0), new(2) } : [new(1), new(3)];

        await Assert.That(body.TryPlanSplineSeamInGap(face, selected, axis, out var planned)).IsTrue();
        var gap = planned!.Gap;
        await Assert.That(gap.Min).IsEqualTo(closed.Evaluate(.15)).Within(1e-12);
        await Assert.That(gap.Max).IsEqualTo(closed.Evaluate(.65)).Within(1e-12);
        var turned = swap ? planned.Surface.SwapUV() : planned.Surface;
        var reference = swap ? original.SwapUV() : original;
        await Assert.That(turned.DomainU.Start).IsEqualTo(closed.Evaluate(.4)).Within(1e-12);
        await Assert.That(turned.DomainU.End - turned.DomainU.Start).IsEqualTo(closed.Length).Within(1e-12);
        var oldPoint = reference.Evaluate(closed.Evaluate(.1), 0.5);
        var wrapped = turned.Evaluate(closed.Max + closed.Length * .1, 0.5);
        await Assert.That(oldPoint.OffsetFrom(wrapped).Length).IsLessThan(1e-12);
        await Assert.That(ReferenceEquals(original, body.GetFace(face).NurbsForm)).IsTrue();
    }

    [Test]
    public async Task Should_keep_the_existing_seam_when_the_selected_edges_leave_no_preferred_interior_gap()
    {
        var face = new BrepFaceId(0);
        var body = CreatePatch(false, .55, .7);
        var axis = SurfaceParameterAxis.U;
        await Assert.That(body.TryPlanSplineSeamInGap(face, [new(1), new(3)], axis, out _)).IsFalse();
        await Assert.That(body.TryPlanSplineSeamInGap(face, [new(1)], axis, out _)).IsFalse();
        await Assert.That(body.TryPlanSplineSeamInGap(face, [], axis, out _)).IsFalse();

        body = CreatePatch(false, .15, .65);
        await Assert.That(body.TryPlanSplineSeamInGap(face, [new(0), new(1), new(2), new(3)], axis, out _)).IsFalse();
        await Assert.That(() => body.TryPlanSplineSeamInGap(face, [new(4)], axis, out _)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.TryPlanSplineSeamInGap(face, [new(1)], axis, out _, new(canceled: true)))
            .Throws<OperationCanceledException>();
    }

    private static Brep CreatePatch(bool swap, double first, double last)
    {
        var spline = SurfaceOfRevolution3d.CreateBoundedCylinder(Frame3d.Identity, 2, 4).ToBSplineSurface();
        var closed = spline.ActiveSurfaceBounds.U;
        var along = new ParameterInterval(closed.Evaluate(first), closed.Evaluate(last));
        var height = new ParameterInterval(.25, .75);
        var u = swap ? height : along;
        var v = swap ? along : height;
        if (swap)
            spline = spline.SwapUV();

        Point3d[] corners = [new(u.Min, v.Min, 0), new(u.Max, v.Min, 0), new(u.Max, v.Max, 0), new(u.Min, v.Max, 0)];
        var vertices = corners.Select(at => new BrepVertex(spline.Evaluate(at.X, at.Y))).ToArray();
        BrepEdge[] edges =
        [
            new(spline.CreateIsoCurveAtV(v.Min).Extract(u), u, new(0), new(1)),
            new(spline.CreateIsoCurveAtU(u.Max).Extract(v), v, new(1), new(2)),
            new(spline.CreateIsoCurveAtV(v.Max).Extract(u), u, new(3), new(2)),
            new(spline.CreateIsoCurveAtU(u.Min).Extract(v), v, new(0), new(3)),
        ];
        var uses = edges.Select((edge, i) => new BrepEdgeUse(new(i), i >= 2,
            new LineSegment3d(corners[edge.StartVertex!.Value.Index], corners[edge.EndVertex!.Value.Index]).ToBSplineCurve(edge.Interval))).ToArray();
        return new(vertices, edges, [new(uses)], [new(spline, [new(0)])],
            [new(new(0), [new(new(0), false), new(new(0), true)])], [new(true, [new(0)])]);
    }
}
