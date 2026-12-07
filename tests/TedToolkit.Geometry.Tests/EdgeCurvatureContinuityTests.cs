namespace TedToolkit.Geometry.Tests;

internal sealed class EdgeCurvatureContinuityTests
{
    private const double Smooth = .5 * Math.PI / 180;

    [Test]
    public async Task Should_certify_the_curvature_on_both_kinds_of_periodic_seam()
    {
        var cylinder = BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 7, 1, 3, 0, 360);
        var torus = BrepPrimitives.CreateTorus(Frame3d.Identity, 10, 3);
        var native = await Native();
        var seam = Pick(cylinder, new(3, 0, 3.5));
        await Compare(cylinder, seam, Smooth, native["g2-cylinder"]);
        for (var i = 0; i < torus.Edges.Length; i++)
            await Compare(torus, new(i), Smooth, native["g2-torus"]);
    }

    [Test]
    public async Task Should_report_a_tangent_rounds_curvature_jump_to_its_flat_faces()
    {
        var box = BrepPrimitives.CreateRoundedBox(Frame3d.Identity, 10, 6, 4, 1);
        var native = await Native();
        var top = Pick(box, new(5, 1, 4));
        var front = Pick(box, new(5, 0, 3));
        await Compare(box, top, Smooth, native["g2-round-top"]);
        await Compare(box, front, Smooth, native["g2-round-front"]);
        await Compare(box, top, 2, native["g2-round-loose"]);
    }

    [Test]
    public async Task Should_rule_out_a_crease_and_validate_relative_jump_tolerance()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 6, 4);
        var edge = Pick(box, new(5, 0, 4));
        await Compare(box, edge, Smooth, (await Native())["g2-box"]);
        foreach (var invalid in new[] { -1d, double.NaN, double.PositiveInfinity })
        {
            Action read = () => box.GetEdgeCurvatureContinuity(edge, Smooth, invalid);
            await Assert.That(read).Throws<ArgumentOutOfRangeException>();
        }
        Action canceled = () => box.GetEdgeCurvatureContinuity(edge, Smooth, Smooth, new CancellationToken(canceled: true));
        await Assert.That(canceled).Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_bound_a_rational_patchs_curvature_in_the_direction_across_its_trim()
    {
        var angular = new CircularArc3d(new Circle3d(Frame3d.Identity, 3), 0, Math.PI / 2).ToBSplineCurve();
        var cylinder = BSplineSurface.CreateParameterizedExtrusion(angular, new(0, 0, 1), new(0, 7));
        var bends = new List<SurfaceBendBounds>();
        var found = SurfaceCertification.TryReadSurfaceBends(cylinder, angular.DomainStart, 3.5, 0, 1,
            reversed: false, bends);
        await Assert.That(found).IsTrue();
        await Assert.That(bends.Count).IsEqualTo(1);
        await Assert.That(bends[0].TryGetCurvature(out var curvature)).IsTrue();
        await Assert.That(curvature.Low).IsLessThanOrEqualTo(-1d / 3);
        await Assert.That(curvature.High).IsGreaterThanOrEqualTo(-1d / 3);
        await Assert.That(curvature.High - curvature.Low).IsLessThan(1e-9);

        bends.Clear();
        found = SurfaceCertification.TryReadSurfaceBends(cylinder, (angular.DomainStart + angular.DomainEnd) * .5,
            3.5, 1, 0, reversed: false, bends);
        await Assert.That(found).IsTrue();
        await Assert.That(bends[0].TryGetCurvature(out var axial)).IsTrue();
        await Assert.That(axial.Low).IsLessThanOrEqualTo(0);
        await Assert.That(axial.High).IsGreaterThanOrEqualTo(0);
        await Assert.That(axial.High - axial.Low).IsLessThan(1e-9);
    }

    [Test]
    public async Task Should_find_a_jump_away_from_the_midpoint_and_use_the_edge_length_floor()
    {
        var sheet = SheetWithVaryingBend();
        var strict = sheet.GetEdgeCurvatureContinuity(new(1), Smooth, .35)!.Value;
        await Assert.That(strict.Continuity).IsEqualTo(BrepEdgeCurvatureContinuity.CurvatureJump);
        var parameter = strict.EdgeParameter!.Value;
        var jump = strict.SignedJump!.Value;
        var expected = .8 * (parameter - .5);
        await Assert.That(jump.Contains(expected)).IsTrue();
        await Assert.That(Math.Abs(expected)).IsGreaterThan(.35);
        var loose = sheet.GetEdgeCurvatureContinuity(new(1), Smooth, .45)!.Value;
        await Assert.That(loose.Continuity).IsEqualTo(BrepEdgeCurvatureContinuity.Continuous);
    }

    private static Brep SheetWithVaryingBend()
    {
        // Across the shared edge at u = 0 the right surface has curvature -0.8(v - .5).
        // Its normal along that edge agrees with the left plane even at the extreme curvatures.
        var right = new BSplineSurface(2, 1,
            [new(-1, -.6, -1), new(-1, .6, 2), new(.5, 1.2, -1), new(.5, -1.2, 2), new(2, -2.4, -1), new(2, 2.4, 2)],
            [-1, -1, -1, 2, 2, 2], [-1, -1, 2, 2]);
        var left = new PlanarSurface3d(new(-1, 0, 0), new(1, 0, 0), new(0, 0, 1));
        Point3d[] points = [new(-1, 0, 0), new(0, 0, 0), new(0, 0, 1), new(-1, 0, 1), new(1, -.2, 0), new(1, .2, 1)];
        var edges = new BrepEdge[]
        {
            Line(0, 1), Line(1, 2), Line(2, 3), Line(3, 0),
            new(right.CreateIsoCurveAtV(0), new(0, 1), new(1), new(4)),
            new(right.CreateIsoCurveAtU(1), new(0, 1), new(4), new(5)),
            new(right.CreateIsoCurveAtV(1), new(0, 1), new(2), new(5)),
        };
        BrepLoop leftLoop = new([
            Trim(0, 0, 0, 1, 0), Trim(1, 1, 0, 1, 1), Trim(2, 1, 1, 0, 1), Trim(3, 0, 1, 0, 0),
        ]);
        BrepLoop rightLoop = new([
            Trim(4, 0, 0, 1, 0), Trim(5, 1, 0, 1, 1), Trim(6, 0, 1, 1, 1, true), Trim(1, 0, 0, 0, 1, true),
        ]);
        return new(points.Select(point => new BrepVertex(point)).ToArray(), edges, [leftLoop, rightLoop],
            [new(left, new(0, 0, 1, 1), [new(0)]), new(right, [new(1)])],
            [new(new(0), [new(new(0), false), new(new(1), false), new(new(0), true), new(new(1), true)])],
            [new(true, [new(0)])]);

        BrepEdge Line(int a, int b) => new(new LineSegment3d(points[a], points[b]), new(0, 1), new(a), new(b));
        static BrepEdgeUse Trim(int edge, double u0, double v0, double u1, double v1, bool reverse = false) =>
            new(new(edge), reverse, new LineSegment3d(new(u0, v0, 0), new(u1, v1, 0)));
    }

    private static async Task Compare(Brep body, BrepEdgeId edge, double limit, double[] expected)
    {
        var decision = body.GetEdgeCurvatureContinuity(edge, Smooth, limit);
        await Assert.That(decision.HasValue ? (int)decision.Value.Continuity + 1 : 0).IsEqualTo((int)expected[0]);
        if (expected[0] != 3)
            return;
        var witness = decision!.Value;
        await Assert.That(body.GetEdge(edge).Interval.Contains(witness.EdgeParameter!.Value)).IsTrue();
        var jump = witness.SignedJump!.Value;
        await Assert.That(Math.Abs(jump.Midpoint)).IsEqualTo(expected[1]).Within(1e-4);
        var exact = Math.CopySign(1, jump.Midpoint);
        await Assert.That(jump.Contains(exact)).IsTrue();
        await Assert.That(jump.Length).IsLessThan(1e-6);
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) =>
        Enumerable.Range(0, body.Edges.Length).Select(index => new BrepEdgeId(index))
            .MinBy(id => body.ClosestPointOnEdge(id, point)?.Distance ?? double.PositiveInfinity);

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("edge_turns", "TEDTOOLKIT_EDGE_TURNS_REFERENCE");
}
