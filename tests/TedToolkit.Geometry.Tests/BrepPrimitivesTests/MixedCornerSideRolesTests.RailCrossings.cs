using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed partial class MixedCornerSideRolesTests
{
    [Test]
    [Arguments(2d, false)]
    [Arguments(5d, true)]
    public async Task Should_find_the_three_native_mixed_corner_intersections(double radius, bool reverse)
    {
        var (body, roles) = await ReadSharpMixedCorner();
        var data = await SolidCoreReference.ReadObservations("mixed_corner_rail_crossings",
            "TEDTOOLKIT_MIXED_CORNER_RAIL_CROSSINGS_REFERENCE");
        var row = data[radius == 2 ? "radius-2" : "radius-5"];
        await Assert.That(row[0]).IsEqualTo(4);

        // For the orthogonal notch, each rail is its source line shifted by the radius.
        var onSide = Rail(new(42, 20, 10 + radius), new(61, 20, 10 + radius), new(3, 7), reverse);
        var across = Rail(new(42, 20 + radius, 10), new(61, 20 + radius, 10), new(5, 8), reverse);
        var along = Rail(new(60 - radius, 19, 10), new(60 - radius, 38, 10), new(11, 16), !reverse);
        var onSideFound = ExactRoundBuilder.TryFindMixedCornerSideRailCrossing(body, roles, onSide,
            radius, out var sideCrossing);
        await Assert.That(onSideFound).IsTrue();
        var commonFound = ExactRoundBuilder.TryFindMixedCornerCommonRailCrossing(body, roles, across, along,
            radius, radius, out var commonCrossing);
        await Assert.That(commonFound).IsTrue();

        var edge = body.GetEdge(roles.SideEdge);
        await Assert.That(edge.Interval.Contains(sideCrossing.SecondParameter)).IsTrue();
        var reversed = body.GetEdge(roles.SideEdge).EndVertex == roles.Vertex;
        var distanceFromCorner = (reverse ? onSide.DomainEnd - sideCrossing.FirstParameter :
            sideCrossing.FirstParameter - onSide.DomainStart) / (onSide.DomainEnd - onSide.DomainStart);
        await Assert.That(distanceFromCorner).IsEqualTo(18d / 19).Within(1e-10);
        await Assert.That(reversed ? edge.Interval.Max - sideCrossing.SecondParameter :
            sideCrossing.SecondParameter - edge.Interval.Min).IsGreaterThan(0);
        await CheckCrossing(sideCrossing, onSide, edge.Curve, new(row[10], row[11], row[12]));
        await CheckCrossing(commonCrossing, across, along, new(row[7], row[8], row[9]));

        // The extending round is a quarter cylinder along Y. Its rail meets the continued
        // side at the remaining native corner vertex below the original side edge.
        var extendingRound = QuarterCylinder(
            new(60, 19, 10 - radius), new(60, 19, 10), new(60 - radius, 19, 10), new(0, 19, 0));
        await Assert.That(ExactRoundBuilder.TryPrepareMixedCornerSupport(body, roles, radius, out var support)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryFindMixedCornerExtendedRailIntersection(body, roles, support!,
            extendingRound, out var extended)).IsTrue();
        var expectedEnd = new Point3d(row[1], row[2], row[3]);
        await Assert.That(extended!.Contact.Point.OffsetFrom(expectedEnd).Length).IsLessThan(3e-6);
        var originalWitness = body.ClosestPointOnFace(extended.Face, expectedEnd, 1e-5);
        await Assert.That(originalWitness).IsNotNull();
        await Assert.That(originalWitness!.Value.Distance).IsLessThan(1e-7);
        var uv = extended.Contact.FirstParameters;
        await Assert.That(extendingRound.Evaluate(uv.X, uv.Y).OffsetFrom(expectedEnd).Length).IsLessThan(3e-6);
        var sideUv = extended.Contact.SecondParameters;
        await Assert.That(support!.Geometry.Surface.Evaluate(sideUv.X, sideUv.Y).OffsetFrom(expectedEnd).Length).IsLessThan(3e-6);
    }

    [Test]
    public async Task Should_choose_an_isolated_side_crossing_near_the_corner_section()
    {
        var (body, roles) = await ReadSharpMixedCorner();
        var rail = new BSplineCurve(1, [new(58, 20, 12), new(62, 20, 12), new(62, 20, 16), new(58, 20, 16)],
            [0, 0, 1, 2, 3, 3]);
        var found = ExactRoundBuilder.TryFindMixedCornerSideRailCrossing(body, roles, rail, 2, out var first);
        await Assert.That(found).IsTrue();
        await Assert.That(first.SecondPoint.Z).IsEqualTo(12).Within(1e-8);

        var edge = body.GetEdge(roles.SideEdge);
        var seed = edge.Interval.Evaluate(edge.StartVertex == roles.Vertex ? .6 : .4);
        found = ExactRoundBuilder.TryFindMixedCornerSideRailCrossing(body, roles, rail.Reverse(), 2, out var second, seed);
        await Assert.That(found).IsTrue();
        await CheckCrossing(second, rail.Reverse(), edge.Curve, new(60, 20, 16));

        var overlap = Rail(new(60, 20, 12), new(60, 20, 16), new(0, 1));
        var outside = Rail(new(58, 20, 8), new(62, 20, 8), new(0, 1));
        await Assert.That(ExactRoundBuilder.TryFindMixedCornerSideRailCrossing(body, roles, overlap, 2, out _)).IsFalse();
        await Assert.That(ExactRoundBuilder.TryFindMixedCornerSideRailCrossing(body, roles, outside, 2, out _)).IsFalse();
    }

    [Test]
    public async Task Should_rank_common_face_crossings_by_the_uv_seed_and_respect_their_support()
    {
        var (body, roles) = await ReadSharpMixedCorner();
        var commonFace = body.GetRadialEdgeUses(roles.CrossingRound).ToArray().Select(use => use.Face)
            .Intersect(body.GetRadialEdgeUses(roles.ExtendingRound).ToArray().Select(use => use.Face)).Single();
        var surface = body.GetFace(commonFace).Surface;
        var branch = new BSplineCurve(1, [new(54, 22, 10), new(59, 22, 10), new(59, 27, 10), new(54, 27, 10)],
            [0, 0, 2, 5, 8, 8]);
        var rail = Rail(new(58, 20, 10), new(58, 38, 10), new(20, 40));
        var found = ExactRoundBuilder.TryFindMixedCornerCommonRailCrossing(body, roles, branch, rail, 2, 2, out var near);
        await Assert.That(found).IsTrue();
        await CheckCrossing(near, branch, rail, new(58, 22, 10));

        await Assert.That(surface.TryDropPoint(new(58, 27, 10), out var drop)).IsTrue();
        var seed = drop.Parameters;
        found = ExactRoundBuilder.TryFindMixedCornerCommonRailCrossing(body, roles, branch, rail, 2, 2, out var far, seed);
        await Assert.That(found).IsTrue();
        await CheckCrossing(far, branch, rail, new(58, 27, 10));

        var offSupport1 = Rail(new(54, 22, 11), new(59, 22, 11), new(0, 1));
        var offSupport2 = Rail(new(58, 20, 11), new(58, 38, 11), new(0, 1));
        await Assert.That(ExactRoundBuilder.TryFindMixedCornerCommonRailCrossing(body, roles, offSupport1, offSupport2, 2, 2,
            out _)).IsFalse();
        await Assert.That(ExactRoundBuilder.TryFindMixedCornerCommonRailCrossing(body, roles, branch, rail, 2, 11,
            out var shortLine)).IsTrue();
        await CheckCrossing(shortLine, branch, rail, new(58, 22, 10));
        await Assert.That(ExactRoundBuilder.TryFindMixedCornerCommonRailCrossing(body, roles, branch, rail, 2, 11,
            out _, seed)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryFindMixedCornerCommonRailCrossing(body, roles, rail, rail.Reverse(), 2, 2,
            out _)).IsFalse();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_choose_the_native_crossing_by_second_order_when_twice_the_radius_overruns_the_arc(bool reverse)
    {
        var (record, rows) = await SolidCoreReference.ReadRecord("mixed_corner_rail_predictor",
            "TEDTOOLKIT_MIXED_CORNER_RAIL_PREDICTOR_REFERENCE", "short-arc-body");
        var body = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(record), validateTopology: true);
        var corner = new Point3d(20, 30, 10);
        var vertex = Enumerable.Range(0, body.Vertices.Length).Select(i => new BrepVertexId(i))
            .Single(id => body.GetVertex(id).Point.OffsetFrom(corner).Length < 1e-7);
        var half = Math.Sqrt(.5) * 10;
        var arcEdge = EdgeThrough(body, vertex, new(20 + half, 20 + half, 10));
        var lineEdge = EdgeThrough(body, vertex, new(10, 27, 10));
        var sideEdge = EdgeThrough(body, vertex, new(20, 30, 5));
        var roles = reverse ? new MixedCornerSideRoles(vertex, sideEdge, lineEdge, arcEdge) :
            new(vertex, sideEdge, arcEdge, lineEdge);

        // Offer both isolated intersections on the bounded, continued contact rails.
        if (!Frame3d.TryCreate(new(20, 20, 10), new(1, 0, 0), new(0, 1, 0), out var frame))
            throw new InvalidOperationException("The contact circle frame is invalid.");
        var circleRail = new CircularArc3d(new(frame, 2), 0, Math.PI).ToBSplineCurve();
        var scale = Math.Sqrt(436);
        var normal = new Vector3d(6 / scale, -20 / scale, 0);
        var lineRail = Rail(corner.Along(normal, 8).Along(new(20, 6, 0), .5),
            new Point3d(0, 24, 10).Along(normal, 8), new(4, 9), reverse);
        var row = rows["short-arc"];
        var placed = new Point3d(row[0], row[1], row[2]);
        var rejected = new Point3d(row[3], row[4], row[5]);
        await Assert.That(row[6]).IsGreaterThan(1);
        var hits = circleRail.IntersectCurve(lineRail);
        await Assert.That(hits.Points.Length).IsEqualTo(2);
        await Assert.That(hits.Points.Any(hit => hit.FirstPoint.OffsetFrom(rejected).Length < 1e-7)).IsTrue();
        var (first, second) = reverse ? (lineRail, circleRail.Reverse()) : (circleRail, lineRail);
        var found = ExactRoundBuilder.TryFindMixedCornerCommonRailCrossing(body, roles, first, second, 8, 8, out var crossing);
        await Assert.That(found).IsTrue();
        await CheckCrossing(crossing, first, second, placed);
    }

    private static async Task<(Brep Body, MixedCornerSideRoles Roles)> ReadSharpMixedCorner()
    {
        var (body, _, first, second, _, _) = await ReadCorner("sharp-notch");
        if (!ExactRoundBuilder.TryGetMixedCornerSideRoles(body, first, second, out var roles))
            throw new InvalidOperationException("The native notch has no mixed corner.");
        return (body, roles);
    }

    private static BSplineCurve Rail(Point3d start, Point3d end, ParameterInterval interval, bool reverse = false) =>
        new LineSegment3d(reverse ? end : start, reverse ? start : end).ToBSplineCurve().Reparameterize(interval);

    private static async Task CheckCrossing(SplineCurveIntersection witness, ICurve3d first, ICurve3d second, Point3d expected)
    {
        await Assert.That(witness.FirstPoint.OffsetFrom(expected).Length).IsLessThan(1e-7);
        await Assert.That(witness.SecondPoint.OffsetFrom(expected).Length).IsLessThan(1e-7);
        await Assert.That(first.Evaluate(witness.FirstParameter, witness.FirstSide).OffsetFrom(expected).Length).IsLessThan(1e-7);
        await Assert.That(second.Evaluate(witness.SecondParameter, witness.SecondSide).OffsetFrom(expected).Length).IsLessThan(1e-7);
    }
}
