namespace TedToolkit.Geometry.Tests;

internal sealed class TrySolveBlendRailCrossingTests
{
    private const double Tolerance = 1e-6;

    [Test]
    [Arguments("box-top-start", .18, false)]
    [Arguments("box-top-end", .36, true)]
    [Arguments("box-wall-start", .18, true)]
    [Arguments("box-outside", 3.4, false)]
    [Arguments("cylinder-seam", .4, false)]
    [Arguments("cylinder-seam", .4, true)]
    public async Task Should_match_the_native_crossing_and_paired_contact(string key, double distance, bool useExplicitSeed)
    {
        var native = (await SolidCoreReference.ReadObservations("blend_rail_crossings",
            "TEDTOOLKIT_BLEND_RAIL_CROSSINGS_REFERENCE"))[key];
        var cylinder = key == "cylinder-seam";
        var body = cylinder ? BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 2) : MakeBox();
        var guide = FindEdge(body, cylinder ? new(-3, 0, 2) : new(1.5, 0, 1));
        var guideFaces = body.GetRadialEdgeUses(guide).ToArray().Select(use => use.Face).Distinct().ToArray();
        var x = key == "box-top-end" ? 3 : 0;
        var crossingWall = key == "box-wall-start";
        var side = FindEdge(body, cylinder ? new(3, 0, 1) : crossingWall ? new(x, 0, .5) : new(x, 1, 1));
        var edge = body.GetEdge(side);
        var choices = body.GetRadialEdgeUses(side).ToArray().Where(use => guideFaces.Contains(use.Face)).ToArray();
        var occurrence = useExplicitSeed ? choices[^1] : choices[0];
        var other = guideFaces.Single(id => id != occurrence.Face);
        var radius = distance / Math.Sqrt(2);
        var trim = ReadTrim(body, occurrence);
        var atSeed = trim.ParameterCurve.Evaluate(double.Lerp(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd, .37));
        var offsetA = SignedOffset(body, occurrence.Face, new(atSeed.X, atSeed.Y),
            cylinder ? new(-1, 0, 0) : crossingWall ? new(0, 1, 0) : new(0, 0, -1), radius);
        var offsetB = SignedOffset(body, other, body.GetFace(other).Surface.ActiveSurfaceBounds.Midpoint,
            cylinder || crossingWall ? new(0, 0, -1) : new(0, 1, 0), radius);
        var seed = useExplicitSeed ? edge.Interval.Evaluate(.37) : (double?)null;

        var found = body.TrySolveBlendRailCrossing(occurrence, other, offsetA, offsetB, out var result, seed);

        await Assert.That(found).IsEqualTo(native[0] == 1).Because(key);
        if (!found)
            return;
        await Assert.That(result.Side).IsEqualTo(occurrence);
        await Assert.That(edge.Interval.Contains(result.EdgeParameter)).IsTrue();
        await AssertNear(result.Contacts.First.Point, ReadPoint(native, 1));
        await AssertNear(result.Contacts.Second.Point, ReadPoint(native, 4));
        await AssertNear(result.Contacts.OffsetCenter, ReadPoint(native, 7));
        await AssertNear(result.Contacts.First.Point, edge.Curve.Evaluate(result.EdgeParameter));
        await CheckContact(body, result.Contacts.First, result.Contacts.OffsetCenter, offsetA);
        await CheckContact(body, result.Contacts.Second, result.Contacts.OffsetCenter, offsetB);
        if (cylinder)
            await Assert.That(result.Contacts.First.Parameters.X).IsEqualTo(atSeed.X).Within(1e-10);
    }

    [Test]
    public async Task Should_resolve_two_selected_side_edges_and_rebuild_rails_from_the_paired_contacts()
    {
        var body = MakeBox();
        var guideId = FindEdge(body, new(1.5, 0, 1));
        var top = FindEdge(body, new(0, 1, 1));
        var wall = FindEdge(body, new(0, 0, .5));
        var a = body.GetRadialEdgeUses(top).ToArray().Single(use => HasFace(body, guideId, use.Face));
        var b = body.GetRadialEdgeUses(wall).ToArray().Single(use => HasFace(body, guideId, use.Face));
        var first = new BlendRolloverRail(a.Face, new LineSegment3d(new(.9, .3, 1), new(-.1, .3, 1)));
        var second = new BlendRolloverRail(b.Face, new LineSegment3d(new(.9, 0, .7), new(-.1, 0, .7)));
        var chart = new BSplineCurve(1, [default, new(1, 0, 0)], [0, 0, 1, 1]);
        var blend = new PlanarSurface3d(default, new(-1, 0, 0), new(0, -1, 1)).CreatePatch(new(0, 0, 1, 1));
        await Assert.That(body.TryAnalyzeBlendRollover(first, second, false, out var analysis)).IsTrue();
        await Assert.That(body.TryGetBlendRolloverStep(blend, new(first, analysis!.First, chart),
            new(second, analysis.Second, chart), true, default, out var step)).IsTrue();
        await Assert.That(step.First.Edge).IsEqualTo(top);
        await Assert.That(step.Second.Edge).IsEqualTo(wall);
        var firstSurface = body.GetFace(a.Face).Surface;
        var secondSurface = body.GetFace(b.Face).Surface;
        var radius = .18 / Math.Sqrt(2);
        var oa = SignedOffset(body, a.Face, firstSurface.ActiveSurfaceBounds.Midpoint, new(0, 0, -1), radius);
        var ob = SignedOffset(body, b.Face, secondSurface.ActiveSurfaceBounds.Midpoint, new(0, 1, 0), radius);

        await Assert.That(body.TrySolveBlendRolloverStepCrossings(step, first, second, oa, ob, out var crossings)).IsTrue();
        var left = crossings.First!.Value.Contacts;
        var mate = crossings.Second!.Value.Contacts;
        await AssertNear(left.OffsetCenter, mate.OffsetCenter);
        await AssertNear(left.First.Point, mate.Second.Point);
        await AssertNear(left.Second.Point, mate.First.Point);
        await Assert.That(left.First.Point.Y).IsEqualTo(radius).Within(Tolerance);

        var farSide = body.GetRadialEdgeUses(FindEdge(body, new(3, 1, 1))).ToArray().Single(use => use.Face == a.Face);
        await Assert.That(body.TrySolveBlendRailCrossing(farSide, b.Face, oa, ob, out var far)).IsTrue();
        var right = far.Contacts;
        var guide = body.GetEdge(guideId);
        var startFirst = guide.Curve.Evaluate(guide.Interval.Min).X == 0;
        RoundRailEnd[] ends = [new(left.First.Point, startFirst, true), new(right.First.Point, !startFirst, true)];
        await Assert.That(ExactRoundBuilder.TryPlanRoundRailStations(guide.Curve, guide.Interval, false, ends, out var plan)).IsTrue();
        var tangent = new Vector3d(startFirst ? 1 : -1, 0, 0);
        RoundSectionWitness[] witnesses = [ReadWitness(left, tangent), ReadWitness(right, tangent)];
        var created = ExactRoundBuilder.TryRebuildRoundRails(plan!, witnesses, new(new(firstSurface, oa), left.First.Parameters),
            new(firstSurface.ActiveSurfaceBounds, SurfaceSeamDirections.None), new(new(secondSurface, ob), left.Second.Parameters),
            new(secondSurface.ActiveSurfaceBounds, SurfaceSeamDirections.None), Tolerance, out var rails);
        await Assert.That(created).IsTrue();
        var t = startFirst ? rails!.FirstRail.DomainStart : rails!.FirstRail.DomainEnd;
        await AssertNear(rails.FirstRail.Evaluate(t), left.First.Point);
        await AssertNear(rails.SecondRail.Evaluate(t), left.Second.Point);
        await AssertNear(rails.Centerline.Evaluate(t), left.OffsetCenter);
    }

    private static RoundSectionWitness ReadWitness(BrepBlendSectionContacts contact, Vector3d tangent) =>
        new(new(contact.OffsetCenter, contact.First.Parameters, contact.Second.Parameters), tangent);

    private static Brep MakeBox() => BrepPrimitives.CreateBox(Frame3d.Identity, 3, 2, 1);

    private static BrepEdgeId FindEdge(Brep body, Point3d midpoint)
    {
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var edge = body.GetEdge(new(i));
            if (edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(midpoint).Length < Tolerance)
                return new(i);
        }
        throw new InvalidOperationException($"Missing edge near {midpoint}.");
    }

    private static bool HasFace(Brep body, BrepEdgeId edge, BrepFaceId face) =>
        body.GetRadialEdgeUses(edge).ToArray().Any(use => use.Face == face);

    private static BrepTrim ReadTrim(Brep body, BrepEdgeUseReference use) =>
        body.GetLoop(body.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);

    private static double SignedOffset(Brep body, BrepFaceId face, Point2d uv, Vector3d towardMaterial, double radius)
    {
        var (_, du, dv) = body.GetFace(face).Surface.EvaluateWithDerivatives(uv.X, uv.Y);
        return Math.CopySign(radius, du.Cross(dv).Dot(towardMaterial));
    }

    private static async Task CheckContact(Brep body, BrepBlendSectionContact contact, Point3d center, double distance)
    {
        var surface = body.GetFace(contact.Face).Surface;
        var (point, du, dv) = surface.EvaluateWithDerivatives(contact.Parameters.X, contact.Parameters.Y);
        await AssertNear(point, contact.Point);
        await Assert.That(du.Cross(dv).TryNormalizeDirection(out var normal)).IsTrue();
        await AssertNear(point.Along(normal, distance), center);
    }

    private static Point3d ReadPoint(double[] values, int index) => new(values[index], values[index + 1], values[index + 2]);

    private static async Task AssertNear(Point3d a, Point3d b) =>
        await Assert.That(a.OffsetFrom(b).Length).IsLessThanOrEqualTo(Tolerance).Because($"{a} vs {b}");
}
