namespace TedToolkit.Geometry.Tests;

internal sealed partial class TryRetraceTangentBlendRolloverTests
{
    private const double Radius = .35;
    private const double Tolerance = 1e-6;

    [Test]
    [Arguments("forward", false)]
    [Arguments("opposed-normal", false)]
    [Arguments("backward", false)]
    [Arguments("curved-support", false)]
    [Arguments("forward", true)]
    public async Task Should_switch_support_and_retrace_both_rails_like_the_pinned_sections(string key, bool swapRails)
    {
        var native = (await SolidCoreReference.ReadObservations("tangent_rollover_retrace",
            "TEDTOOLKIT_TANGENT_ROLLOVER_RETRACE_REFERENCE"))[key];
        var (source, far, offsets, step, crossing) = await Schedule(key);
        await Assert.That(step.First.OppositeNormals).IsEqualTo(native[0] == 1);
        var guideId = offsets.Edge;
        var wall = offsets.SecondFace;
        var oldOffset = offsets.FirstOffset;
        var backwards = key == "backward";
        await AssertNear(crossing.Contacts.OffsetCenter, Point(native, 2));
        if (swapRails)
        {
            offsets = new(guideId, wall, offsets.SecondOffset, offsets.FirstFace, oldOffset);
            step = step with { First = step.Second, Second = step.First };
        }
        var last = ParameterAt(backwards ? .3 : 2.7);

        var rebuilt = source.TryRetraceTangentBlendRollover(step, offsets, crossing, last, out var piece);

        await Assert.That(rebuilt).IsTrue().Because(key);
        await Assert.That(piece!.EndGuideParameter).IsEqualTo(last);
        await Assert.That(piece.StartGuideParameter).IsEqualTo(ParameterAt(native[2])).Within(Tolerance);
        await Assert.That(piece.Seam.First.Face).IsEqualTo(swapRails ? wall : far);
        await Assert.That(piece.Seam.Second.Face).IsEqualTo(swapRails ? far : wall);
        var changedOffset = swapRails ? piece.SecondOffset : piece.FirstOffset;
        var sourceNormal = Math.Sign(-oldOffset);
        await Assert.That(changedOffset * sourceNormal).IsEqualTo(native[1]).Within(Tolerance);
        await AssertNear(piece.Seam.OffsetCenter, crossing.Contacts.OffsetCenter);
        await AssertNear((swapRails ? piece.Seam.Second : piece.Seam.First).Point, crossing.Contacts.First.Point);
        var result = piece.Rails;
        for (var i = 0; i <= 4; i++)
        {
            var t = double.Lerp(result.Centerline.DomainStart, result.Centerline.DomainEnd, i / 4d);
            var j = 5 + 9 * i;
            await AssertNear(result.Centerline.Evaluate(t), Point(native, j));
            await AssertNear((swapRails ? result.SecondRail : result.FirstRail).Evaluate(t), Point(native, j + 3));
            await AssertNear((swapRails ? result.FirstRail : result.SecondRail).Evaluate(t), Point(native, j + 6));
            await AssertNear(Lift(piece.Seam.First.Face, result.FirstParameters.Evaluate(t)), result.FirstRail.Evaluate(t));
            await AssertNear(Lift(piece.Seam.Second.Face, result.SecondParameters.Evaluate(t)), result.SecondRail.Evaluate(t));
        }
        if (key == "curved-support")
            await Assert.That(result.Centerline.Evaluate(result.Centerline.DomainEnd).Z)
                .IsLessThan(piece.Seam.OffsetCenter.Z - .005);
        await Assert.That(source.TryRetraceTangentBlendRollover(step, offsets, crossing, ParameterAt(backwards ? 2.7 : .3),
            out var offFace)).IsFalse();
        await Assert.That(offFace).IsNull();

        double ParameterAt(double x)
        {
            var guide = source.GetEdge(guideId);
            return guide.Interval.Evaluate(guide.Curve.Evaluate(guide.Interval.Min).X == 0 ? x / 3 : 1 - x / 3);
        }

        Point3d Lift(BrepFaceId face, Point2d uv) => source.GetFace(face).Surface.Evaluate(uv.X, uv.Y);
    }

    private static async Task<(Brep Source, BrepFaceId Far, BrepBlendEdgeOffsets Offsets, BlendRolloverStep Step,
        BrepBlendRailCrossing Crossing)> Schedule(string key)
    {
        var prepared = Prepare(key);
        var (source, guide, near, far, wall, side) = prepared;
        // The curved fixture replaces the support downstream of a schedule from the solid.
        var schedulingBody = key == "curved-support" ? Prepare("forward") : prepared;
        var backwards = key == "backward";
        var first = MakeRail(schedulingBody.Near, Radius, 1);
        var second = MakeRail(schedulingBody.Wall, 0, 1 - Radius);
        await Assert.That(schedulingBody.Body.TryAnalyzeBlendRollover(first, second, false, out var analysis)).IsTrue();
        await Assert.That(analysis!.Kind).IsEqualTo(BlendRolloverKind.Segmented);
        var chart = new LineSegment3d(default, new(1, 0, 0)).ToBSplineCurve();
        var surface = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)).CreatePatch(new(0, 0, 3, 1));
        var a = new BlendRolloverSideSearch(first, analysis.First, chart);
        var b = new BlendRolloverSideSearch(second, analysis.Second, chart);
        await Assert.That(schedulingBody.Body.TryGetBlendRolloverStep(surface, a, b, true, default, out var step)).IsTrue();
        await Assert.That(step.First.Edge).IsEqualTo(schedulingBody.Side);
        await Assert.That(step.First.IsTangent).IsTrue();
        step = step with { First = step.First with { Edge = side } };
        first = first with { Face = near };
        second = second with { Face = wall };
        var oldOffset = ReadOffset(source, near, new(0, 0, -1));
        var wallOffset = ReadOffset(source, wall, new(0, 1, 0));
        var offsets = new BrepBlendEdgeOffsets(guide, near, oldOffset, wall, wallOffset);
        await Assert.That(source.TrySolveBlendRolloverStepCrossings(step, first, second, oldOffset, wallOffset,
            out var hits)).IsTrue();
        await Assert.That(hits.First.HasValue).IsTrue();
        return (source, far, offsets, step, hits.First!.Value);

        BlendRolloverRail MakeRail(BrepFaceId face, double y, double z) =>
            new(face, new LineSegment3d(new(backwards ? 2.85 : .15, y, z), new(backwards ? .15 : 2.85, y, z)));
    }

    private static (Brep Body, BrepEdgeId Guide, BrepFaceId Near, BrepFaceId Far, BrepFaceId Wall, BrepEdgeId Side) Prepare(string key)
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 2, 1);
        var top = CliffRolloverRailTests.FindTopUse(source, 0).Face;
        var (from, to) = key == "backward" ? (.1, .55) : (.55, .1);
        var crease = new LineSegment3d(new(0, from, 1), new(3, to, 1));
        (var body, var parts) = source.SplitFaceByCurves(top, [crease]) ??
            throw new InvalidOperationException("The fixture needs a diagonal division of the top face.");
        var guide = FindEdge(body, new(1.5, 0, 1));
        var side = FindEdge(body, new(1.5, (from + to) / 2, 1));
        var guideFaces = body.GetRadialEdgeUses(guide).ToArray().Select(use => use.Face).ToArray();
        var near = parts.Single(part => guideFaces.Contains(part.Face)).Face;
        var far = parts.Single(part => part.Face != near).Face;
        var wall = guideFaces.Single(face => face != near);
        if (key == "curved-support")
        {
            var remove = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
                .Where(id => id != near && id != wall).ToArray();
            var originalSupports = body.RemoveFaces(remove);
            var newSupport = BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(1, 2,
                [new(0, .55, 1), new(.075, 1.05, 1), new(.15, 1.55, .8),
                 new(3, .1, 1), new(3.075, .6, 1), new(3.15, 1.1, .8)],
                [0, 0, 3, 3], [0, 0, 0, 1, 1, 1]));
            body = BrepStitcher.IntoShell([originalSupports, newSupport], Tolerance).Body;
            guide = FindEdge(body, new(1.5, 0, 1));
            side = FindEdge(body, new(1.5, (from + to) / 2, 1));
            guideFaces = body.GetRadialEdgeUses(guide).ToArray().Select(use => use.Face).ToArray();
            var sideFaces = body.GetRadialEdgeUses(side).ToArray().Select(use => use.Face).ToArray();
            near = guideFaces.Intersect(sideFaces).Single();
            wall = guideFaces.Single(face => face != near);
            far = sideFaces.Single(face => face != near);
            if (ReadOffset(body, near, new(0, 0, -1)) != ReadOffset(body, far, new(0, 0, -1)))
                body = BrepStitcher.FlipFaces(body, [far]);
        }
        if (key == "opposed-normal")
            body = BrepStitcher.FlipFaces(body, [far]);
        return (body, guide, near, far, wall, side);
    }

    private static BrepEdgeId FindEdge(Brep body, Point3d midpoint) =>
        Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var edge = body.GetEdge(id);
            return edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(midpoint).Length < Tolerance;
        });

    private static double ReadOffset(Brep body, BrepFaceId id, Vector3d material)
    {
        var surface = body.GetFace(id).Surface;
        var uv = surface.ActiveSurfaceBounds.Midpoint;
        var (_, du, dv) = surface.EvaluateWithDerivatives(uv.X, uv.Y);
        return Math.CopySign(Radius, du.Cross(dv).Dot(material));
    }

    private static Point3d Point(double[] row, int index) => new(row[index], row[index + 1], row[index + 2]);

    private static async Task AssertNear(Point3d actual, Point3d expected) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThanOrEqualTo(Tolerance).Because($"{actual} vs {expected}");
}
