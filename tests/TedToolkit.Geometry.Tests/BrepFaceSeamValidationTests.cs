namespace TedToolkit.Geometry.Tests;

internal sealed class BrepFaceSeamValidationTests
{
    [Test]
    [Arguments("plane")]
    [Arguments("full-cylinder")]
    [Arguments("full-torus")]
    [Arguments("near")]
    [Arguments("separated")]
    [Arguments("point-loop-torus")]
    [Arguments("concave")]
    [Arguments("concave-vertices")]
    [Arguments("torus-complement")]
    [Arguments("torus-local-patch")]
    public async Task Should_match_native_crossed_missing_and_near_miss_decisions(string scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"brep-face-seam-validation-{scenario}"];
        var (body, face) = scenario switch
        {
            "plane" => (BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4), new BrepFaceId(0)),
            "full-cylinder" => CylinderSide(),
            "full-torus" => (BrepPrimitives.CreateTorus(Frame3d.Identity, 5, 1), new(0)),
            "near" => (CylinderTrim(.00001), new(0)),
            "separated" => (CylinderTrim(.1), new(0)),
            "point-loop-torus" => (BrepPeriodicFaceSeamTests.PointLoopTorus(default, atSeam: false), new(0)),
            "torus-complement" or "torus-local-patch" => (TorusTrim(scenario == "torus-complement"), new(0)),
            _ => (BrepCrossedFaceSeamTests.ConcaveCylinder(swap: false, atVertices: scenario == "concave-vertices",
                liftedVertices: true), new(0)),
        };
        var actual = body.CheckFaceSeams(face);
        await Assert.That((int)actual.Crossed).IsEqualTo((int)native[0]);
        await Assert.That((int)actual.Missing).IsEqualTo((int)native[1]);
        await Assert.That((int)actual.NearMiss).IsEqualTo((int)native[2]);
        await Assert.That(actual.Unmeasured).IsEqualTo(SurfaceSeamDirections.None);
    }

    [Test]
    public async Task Should_report_the_swapped_axis_and_clear_it_after_partitioning()
    {
        var body = BrepCrossedFaceSeamTests.ConcaveCylinder(swap: true, atVertices: false, liftedVertices: true);
        var report = body.CheckFaceSeams(new(0));
        await Assert.That(report.Crossed).IsEqualTo(SurfaceSeamDirections.V);
        await Assert.That(report.Missing).IsEqualTo(SurfaceSeamDirections.V);
        await Assert.That(body.TryPartitionFaceAtPeriodicSeam(new(0), SurfaceParameterAxis.V, out var repaired, out _)).IsTrue();
        for (var i = 0; i < repaired.Faces.Length; i++)
            await Assert.That(repaired.CheckFaceSeams(new(i))).IsEqualTo(default(BrepFaceSeamCheck));
    }

    [Test]
    public async Task Should_limit_to_the_outer_loop_and_observe_cancellation()
    {
        var torus = BrepPeriodicFaceSeamTests.PointLoopTorus(default, atSeam: false);
        await Assert.That(torus.CheckFaceSeams(new(0), outerLoopOnly: true).Missing).IsEqualTo(SurfaceSeamDirections.Both);
        using var cancellation = new CancellationTokenSource();
        cancellation.Cancel();
        await Assert.That(() => torus.CheckFaceSeams(new(0), cancellationToken: cancellation.Token)).Throws<OperationCanceledException>();
    }

    private static (Brep, BrepFaceId) CylinderSide()
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 4);
        for (var i = 0; i < cylinder.Faces.Length; i++)
            if (cylinder.GetFace(new(i)).NurbsForm.IsPeriodic(SurfaceParameterAxis.U))
                return (cylinder, new(i));
        throw new InvalidOperationException("The cylinder has no periodic side.");
    }

    private static Brep CylinderTrim(double degrees)
    {
        var support = SurfaceOfRevolution3d.CreateBoundedCylinder(Frame3d.Identity, 2, 4).ToBSplineSurface();
        var domain = support.ActiveSurfaceBounds;
        var left = BrepCrossedFaceSeamTests.QuarterArcParameter(domain.U, degrees);
        var right = BrepCrossedFaceSeamTests.QuarterArcParameter(domain.U, 45);
        var bottom = domain.V.Evaluate(.25);
        var top = domain.V.Evaluate(.75);
        return TrimRectangle(support, new(left, bottom, right, top), clockwise: false);
    }

    private static Brep TorusTrim(bool clockwise)
    {
        var support = BrepPrimitives.CreateTorus(Frame3d.Identity, 5, 1).GetFace(new(0)).NurbsForm;
        var domain = support.ActiveSurfaceBounds;
        return TrimRectangle(support, new(domain.U.Evaluate(.125), domain.V.Evaluate(.125),
            domain.U.Evaluate(.25), domain.V.Evaluate(.25)), clockwise);
    }

    private static Brep TrimRectangle(BSplineSurface support, Bounds2d range, bool clockwise)
    {
        Point2d[] corners = [range.Min, new(range.Max.X, range.Min.Y), range.Max, new(range.Min.X, range.Max.Y)];
        if (clockwise)
            Array.Reverse(corners);
        var vertices = Array.ConvertAll(corners, p => new BrepVertex(support.Evaluate(p.X, p.Y)));
        var edges = new BrepEdge[4];
        var trims = new BrepEdgeUse[4];
        for (var i = 0; i < edges.Length; i++)
        {
            var j = (i + 1) % edges.Length;
            var a = corners[i];
            var b = corners[j];
            var horizontal = a.Y == b.Y;
            var from = horizontal ? a.X : a.Y;
            var to = horizontal ? b.X : b.Y;
            var interval = new ParameterInterval(from, to);
            var curve = horizontal ? support.CreateIsoCurveAtV(a.Y) : support.CreateIsoCurveAtU(a.X);
            var reversed = from > to;
            edges[i] = new(curve.Extract(interval), interval, new(reversed ? j : i), new(reversed ? i : j));
            var start = new Point3d(a.X, a.Y, 0);
            var end = new Point3d(b.X, b.Y, 0);
            trims[i] = new(new(i), reversed, reversed ? new LineSegment3d(end, start) : new LineSegment3d(start, end));
        }
        return new(vertices, edges, [new(trims)], [new(support, [new(0)])],
            [new(new(0), [new(new(0), false), new(new(0), true)])], [new(true, [new(0)])]);
    }
}
