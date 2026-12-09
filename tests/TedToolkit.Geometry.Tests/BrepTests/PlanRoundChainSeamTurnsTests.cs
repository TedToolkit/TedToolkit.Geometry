namespace TedToolkit.Geometry.Tests;

internal sealed class PlanRoundChainSeamTurnsTests
{
    private const double Tolerance = 1e-6;

    /// <summary>Checks continuation across the original seam and the selected gap against the pinned Rust edit.</summary>
    [Test]
    [Arguments("chain-cylinder-run-on", true, 0d)]
    [Arguments("chain-cylinder-explicit", true, .5)]
    [Arguments("chain-cylinder-unequal", true, .6)]
    [Arguments("chain-cylinder-away", false, 0d)]
    public async Task Should_plan_a_turn_only_for_a_seam_inside_an_equal_radius_chain(string key, bool first, double other)
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 4);
        var top = Enumerable.Range(0, cylinder.Faces.Length).Select(index => new BrepFaceId(index))
            .Single(id => cylinder.GetFace(id).NurbsForm.ControlPoints.ToArray().All(point => point.Z == 4));
        var y = Math.Sqrt(3);
        var cut = new LineSegment3d(new(1, -y, 4), new(1, y, 4));
        var body = (cylinder.SplitFaceByCurves(top, [cut]) ??
            throw new InvalidOperationException("The cylinder cap needs two regions.")).Body;
        var firstGuide = FindArc(body, first ? .3 : 2);
        BrepEdgeRound[] selection = other > 0 ? [new(firstGuide, .5), new(FindArc(body, -.3), other)] : [new(firstGuide, .5)];
        var native = (await SolidCoreReference.ReadObservations("whole_tangent_rollover",
            "TEDTOOLKIT_WHOLE_TANGENT_ROLLOVER_REFERENCE"))[key];

        var plans = body.PlanRoundChainSeamTurns(selection);

        await Assert.That(plans.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        var originalSeamPoint = new Point3d(2, 0, 3);
        await Assert.That(Enumerable.Range(0, body.Edges.Length)
            .Any(i => body.ClosestPointOnEdge(new(i), originalSeamPoint, Tolerance) is { Distance: <= Tolerance })).IsTrue();
        if (plans.Length == 0)
            return;
        var plan = plans[0];
        await Assert.That(plan.Guides.Count).IsEqualTo(2);
        await Assert.That(plan.Guides.Contains(firstGuide)).IsTrue();
        await Assert.That(plan.Guides.Contains(FindArc(body, -.3))).IsTrue();
        await Assert.That(plan.Surface.Frame.XAxis.X).IsEqualTo(native[1]).Within(Tolerance);
        await Assert.That(plan.Surface.Frame.XAxis.Y).IsEqualTo(native[2]).Within(Tolerance);
        await Assert.That(plan.Seam.Gap!.Value.Midpoint % Math.Tau).IsEqualTo(plan.Seam.Angle!.Value).Within(Tolerance);
        var endpoints = plan.Guides.Select(body.GetEdge).SelectMany(edge => new[] { edge.StartVertex!.Value, edge.EndVertex!.Value })
            .GroupBy(id => id).Where(group => group.Count() == 1).Select(group => body.GetVertex(group.Key).Point)
            .OrderBy(point => point.Y).ToArray();
        await Assert.That(endpoints.Length).IsEqualTo(2);
        await Assert.That(endpoints[0].X).IsEqualTo(native[3]).Within(Tolerance);
        await Assert.That(endpoints[0].Y).IsEqualTo(native[4]).Within(Tolerance);
        await Assert.That(endpoints[1].X).IsEqualTo(native[5]).Within(Tolerance);
        await Assert.That(endpoints[1].Y).IsEqualTo(native[6]).Within(Tolerance);
    }

    /// <summary>Verifies that two equal explicit picks can move a seam that cuts off a short rim piece.</summary>
    [Test]
    [Arguments(92d, true)]
    [Arguments(135d, false)]
    public async Task Should_plan_a_turn_for_a_short_selected_piece_of_a_complete_round(double seamDegrees, bool shortPiece)
    {
        const double radius = .35;
        var (body, wall) = MoveSectorSeam(seamDegrees);
        var a = FindSectorRim(body, wall, (90 + seamDegrees) / 2, 3);
        var b = FindSectorRim(body, wall, (seamDegrees + 180) / 2, 3);
        var first = body.GetEdge(a);
        var longGuide = body.GetEdge(b);

        await Assert.That(first.Curve.TryProveLengthAtMost(first.Interval, radius, out var firstIsShort)).IsTrue();
        await Assert.That(firstIsShort).IsEqualTo(shortPiece);
        await Assert.That(longGuide.Curve.TryProveLengthAtMost(longGuide.Interval, radius, out var secondIsShort)).IsTrue();
        await Assert.That(secondIsShort).IsFalse();
        await Assert.That(body.PlanRoundChainSeamTurns([new(a, radius)])).IsEmpty();
        await Assert.That(body.PlanRoundChainSeamTurns([new(a, radius), new(b, .5)])).IsEmpty();

        var plans = body.PlanRoundChainSeamTurns([new(a, radius), new(b, radius)]);
        await Assert.That(plans.Length).IsEqualTo(shortPiece ? 1 : 0);
        if (shortPiece)
            await CheckSectorTurn(plans[0], wall, [a, b]);
    }

    /// <summary>Verifies that unrelated radii do not disqualify a short pair and a closed rim does not constrain its gap.</summary>
    [Test]
    public async Task Should_keep_a_short_pair_eligible_with_other_round_sizes_on_the_cylinder()
    {
        var (body, wall) = MoveSectorSeam(92);
        var a = FindSectorRim(body, wall, 91, 3);
        var b = FindSectorRim(body, wall, 120, 3);
        var lower = FindSectorRim(body, wall, 120, 1);
        var closed = FindSectorRim(body, wall, 270, 4);
        var edge = body.GetEdge(closed);
        await Assert.That(edge.StartVertex.HasValue && edge.StartVertex == edge.EndVertex).IsTrue();

        var plans = body.PlanRoundChainSeamTurns([new(a, .35), new(b, .35), new(lower, .5), new(closed, .6)]);

        await Assert.That(plans.Length).IsEqualTo(1);
        await CheckSectorTurn(plans[0], wall, [a, b, lower]);
    }

    private static async Task CheckSectorTurn(BrepRoundChainSeamTurn plan, BrepFaceId wall, BrepEdgeId[] expectedGuides)
    {
        await Assert.That(plan.Face).IsEqualTo(wall);
        await Assert.That(plan.HasWholeJointSection).IsTrue();
        await Assert.That(plan.Guides.Count).IsEqualTo(expectedGuides.Length);
        await Assert.That(expectedGuides.All(plan.Guides.Contains)).IsTrue();
        await Assert.That(plan.Seam.Gap!.Value.Length).IsEqualTo(1.5 * Math.PI).Within(Tolerance);
        var worldDirection = plan.Surface.Frame.XAxis;
        var radial = Math.Sqrt(.5);
        await Assert.That(worldDirection.Subtract(new(radial, -radial, 0)).Length).IsLessThan(Tolerance);
    }

    private static (Brep Body, BrepFaceId Wall) MoveSectorSeam(double degrees)
    {
        var (source, wall) = TryMoveCylindricalBandSeamTests.CreateCylinderWithSectorFeature(outward: true);
        var (sine, cosine) = Math.SinCos(degrees * Math.PI / 180);
        return source.TryMoveCylindricalBandSeam(wall, new(cosine, sine, 0), out var moved)
            ? (moved, wall)
            : throw new InvalidOperationException("The sector seam could not be moved.");
    }

    private static BrepEdgeId FindSectorRim(Brep body, BrepFaceId wall, double degrees, double height)
    {
        var (sine, cosine) = Math.SinCos(degrees * Math.PI / 180);
        var point = new Point3d(3 * cosine, 3 * sine, height);
        return body.GetFaceEdgeIds(wall).Single(id =>
            body.ClosestPointOnEdge(id, point, Tolerance) is { Distance: <= Tolerance });
    }

    private static BrepEdgeId FindArc(Brep body, double angle)
    {
        var point = new Point3d(2 * Math.Cos(angle), 2 * Math.Sin(angle), 4);
        return Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i))
            .Single(id => body.ClosestPointOnEdge(id, point, Tolerance) is { Distance: <= Tolerance });
    }
}
