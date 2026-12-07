namespace TedToolkit.Geometry.Tests;

internal sealed partial class TryGetBlendRolloverStepTests
{
    private const double Tolerance = 1e-6;
    private static readonly BSplineSurface Blend =
        new PlanarSurface3d(default, new(0, 1, 0), new(1, 0, 0)).CreatePatch(new(0, 0, 1, 1));

    /// <summary>Compares the selected side, interval, and corner continuation with the pinned native selector.</summary>
    [Test]
    [Arguments("leaving", 0, true)]
    [Arguments("same-edge", 1, true)]
    [Arguments("skip-crash", 0, false)]
    [Arguments("unprocessed-start", 0, true)]
    [Arguments("unprocessed-end", 0, true)]
    [Arguments("corner", 1, true)]
    [Arguments("corner-follow", 1, true)]
    [Arguments("tangent", 0, true)]
    public async Task Should_choose_the_same_side_as_the_pinned_segment_walker(string key, int interval, bool convex)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 2, 1);
        var face = CliffRolloverRailTests.FindTopUse(box, 0).Face;
        if (key == "tangent")
        {
            var split = box.SplitFaceByCurves(face, [new LineSegment3d(new(0, 1, 1), new(3, 1, 1))]);
            await Assert.That(split).IsNotNull();
            (box, var faces) = split!.Value;
            face = faces.Single(part => part.Interior.Y < 1).Face;
        }
        var rail = new BlendRolloverRail(face, MakeRail(key));
        var other = new BlendRolloverRail(face, MakeRail("retained"));
        var analyzed = box.TryAnalyzeBlendRollover(rail, other, false, out var analysis);
        await Assert.That(analyzed).IsTrue();
        var search = new BlendRolloverSideSearch(rail, analysis!.First, MakeUv(0),
            StartProcessed: key != "unprocessed-start", EndProcessed: key != "unprocessed-end");
        var native = (await SolidCoreReference.ReadObservations("blend_rollover_steps",
            "TEDTOOLKIT_BLEND_ROLLOVER_STEPS_REFERENCE"))[key];

        var found = box.TryFindBlendRolloverSide(Blend, search, interval, convex, out var choice);
        if (key == "corner-follow")
        {
            await Assert.That(found).IsTrue();
            await Assert.That(choice.Corner).IsNotNull();
            found = box.TryFindBlendRolloverSide(Blend, search, choice.IntervalIndex, convex, out choice, choice.Corner);
        }

        await Assert.That(found).IsTrue().Because(key);
        await Assert.That(choice.IntervalIndex).IsEqualTo((int)native[0]);
        await Assert.That(choice.TrimSideFaces).IsEqualTo(native[1] == 1);
        await Assert.That(choice.IsTangent).IsEqualTo(native[2] == 1);
        await Assert.That(choice.OppositeNormals).IsEqualTo(native[3] == 1);
        var index = 5;
        await Assert.That(choice.Edge.HasValue).IsEqualTo(native[4] == 1);
        if (choice.Edge is { } side)
        {
            await AssertNear(EdgeMidpoint(box, side), ReadPoint(native, index));
            index += 3;
        }
        await Assert.That(choice.Corner.HasValue).IsEqualTo(native[index++] == 1);
        if (choice.Corner is { } corner)
        {
            await AssertNear(box.GetVertex(corner.Vertex).Point, ReadPoint(native, index));
            var use = corner.Use;
            var trim = box.GetLoop(box.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            await AssertNear(EdgeMidpoint(box, trim.Edge!.Value), ReadPoint(native, index + 3));
        }
    }

    /// <summary>Verifies the shared longitudinal station rule when two classified rails reach the same side at different parameters.</summary>
    [Test]
    [Arguments(.0005, true)]
    [Arguments(.002, false)]
    [Arguments(-.002, false)]
    public async Task Should_advance_only_the_earlier_rail_when_its_cut_is_separate(double offset, bool together)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 2, 1);
        var face = CliffRolloverRailTests.FindTopUse(box, 0).Face;
        var curve = MakeRail("leaving");
        var first = new BlendRolloverRail(face, curve);
        var second = new BlendRolloverRail(face, curve.Reparameterize(new(offset, 1 + offset)));
        await Assert.That(box.TryAnalyzeBlendRollover(first, second, false, out var analysis)).IsTrue();
        var a = new BlendRolloverSideSearch(first, analysis!.First, MakeUv(0));
        var b = new BlendRolloverSideSearch(second, analysis.Second, MakeUv(offset));
        var native = (await SolidCoreReference.ReadObservations("blend_rollover_classification",
            "TEDTOOLKIT_BLEND_ROLLOVER_CLASSIFICATION_REFERENCE"))["segmented"];

        var found = box.TryGetBlendRolloverStep(Blend, a, b, true, default, out var step);

        await Assert.That(found).IsTrue();
        await Assert.That(step.IsFirst).IsTrue();
        await Assert.That(step.IsLast).IsFalse();
        await Assert.That(step.SplitHint).IsNotNull();
        await Assert.That(step.SplitHint!.Value).IsEqualTo(native[3] + Math.Min(0, offset)).Within(Tolerance);
        await Assert.That(step.Next.FirstInterval).IsEqualTo(together || offset > 0 ? 1 : 0);
        await Assert.That(step.Next.SecondInterval).IsEqualTo(together || offset < 0 ? 1 : 0);
        await Assert.That(step.First.Edge).IsEqualTo(step.Second.Edge);
        await Assert.That(step.First.Edge).IsNotNull();
    }

    /// <summary>Verifies that an unfinished corner walk takes precedence over parameter advancement.</summary>
    [Test]
    public async Task Should_hold_both_interval_positions_during_a_corner_walk()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 2, 1);
        var face = CliffRolloverRailTests.FindTopUse(box, 0).Face;
        var first = new BlendRolloverRail(face, MakeRail("corner"));
        var second = new BlendRolloverRail(face, MakeRail("retained"));
        await Assert.That(box.TryAnalyzeBlendRollover(first, second, false, out var analysis)).IsTrue();
        var a = new BlendRolloverSideSearch(first, analysis!.First, MakeUv(0));
        var b = new BlendRolloverSideSearch(second, analysis.Second, MakeUv(0));

        var found = box.TryGetBlendRolloverStep(Blend, a, b, true, new(1, 0), out var firstStep);

        await Assert.That(found).IsTrue();
        await Assert.That(firstStep.Next.Corner).IsNotNull();
        await Assert.That(firstStep.SplitHint).IsNull();
        await Assert.That(firstStep.Next.FirstInterval).IsEqualTo(1);
        await Assert.That(firstStep.Next.SecondInterval).IsEqualTo(0);
        await Assert.That(box.TryGetBlendRolloverStep(Blend, a, b, true, firstStep.Next, out var next)).IsTrue();
        await Assert.That(next.Next.Corner).IsNull();
        await Assert.That(next.SplitHint).IsNotNull();
        await Assert.That(next.Next.FirstInterval).IsEqualTo(2);
    }

    [Test]
    [Arguments("corner-low", .35)]
    [Arguments("corner-high", .7)]
    [Arguments("corner-missing", 1.3)]
    public async Task Should_cut_the_scheduled_non_tangent_corner_like_the_pinned_geometry(string key, double height)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 2, 1);
        var face = CliffRolloverRailTests.FindTopUse(box, 0).Face;
        var first = new BlendRolloverRail(face, MakeRail("corner"));
        var second = new BlendRolloverRail(face, MakeRail("retained"));
        await Assert.That(box.TryAnalyzeBlendRollover(first, second, false, out var analysis)).IsTrue();
        var a = new BlendRolloverSideSearch(first, analysis!.First, MakeUv(0));
        var b = new BlendRolloverSideSearch(second, analysis.Second, MakeUv(0));
        await Assert.That(box.TryGetBlendRolloverStep(Blend, a, b, true, new(1, 0), out var step)).IsTrue();
        await Assert.That(step.Next.Corner.HasValue).IsTrue();
        await Assert.That(step.First.IsTangent).IsFalse();
        var active = new PlanarSurface3d(new(0, 0, height), new(0, 1, 0), new(1, 0, 0)).CreatePatch(new(0, 0, 2, 3));
        var native = (await SolidCoreReference.ReadObservations("segmented_rollover_edits",
            "TEDTOOLKIT_SEGMENTED_ROLLOVER_EDITS_REFERENCE"))[key];

        var found = box.TryCutBlendCliffCorner(active, step, out var cut);

        await Assert.That(found).IsEqualTo(native[0] == 1);
        if (!found)
        {
            await Assert.That(cut).IsNull();
            return;
        }
        var contact = cut!.Contact;
        await AssertNear(contact.Point, ReadPoint(native, 1));
        await AssertNear(active.Evaluate(contact.BlendParameters.X, contact.BlendParameters.Y), contact.Point);
        var result = cut.Body;
        await AssertNear(result.GetVertex(cut.Vertex).Point, ReadPoint(native, 4));
        var before = result.GetEdge(contact.Edge);
        var after = result.GetEdge(cut.FollowingEdge!.Value);
        await Assert.That(Math.Min(before.Interval.Length, after.Interval.Length)).IsEqualTo(native[7]).Within(Tolerance);
        await Assert.That(Math.Max(before.Interval.Length, after.Interval.Length)).IsEqualTo(native[8]).Within(Tolerance);
        await Assert.That(before.EndVertex).IsEqualTo(cut.Vertex);
        await Assert.That(after.StartVertex).IsEqualTo(cut.Vertex);
        await Assert.That(before.Interval.Max).IsEqualTo(after.Interval.Min);
        await Assert.That(result.Faces.Length).IsEqualTo((int)native[9]);
        await Assert.That(result.Edges.Length).IsEqualTo((int)native[10]);
        await Assert.That(result.Vertices.Length).IsEqualTo((int)native[11]);
        await Assert.That(result.IsManifoldSolid).IsEqualTo(native[12] == 1);
        await Assert.That(result.CheckTopology()).IsEmpty();
        foreach (var edge in new[] { contact.Edge, cut.FollowingEdge.Value })
        foreach (var use in result.GetRadialEdgeUses(edge).ToArray())
        {
            var faceUse = new BrepFaceUse(use.Face, false);
            await Assert.That(result.TryEvaluateEdgeUseUv(use, faceUse, .4, out var uv)).IsTrue();
            var point = result.EvaluateEdgeUseWithTangent(new(edge, use.IsUpper, null!), .4).Point;
            await AssertNear(result.GetFace(use.Face).Surface.Evaluate(uv.Point.X, uv.Point.Y), point);
        }
    }

    private static BSplineCurve MakeRail(string key)
    {
        Point3d[] points = key switch
        {
            "unprocessed-start" => [new(.5, -.3, 1), new(1.5, .6, 1)],
            "unprocessed-end" => [new(.5, .6, 1), new(1.5, -.3, 1)],
            "corner" or "corner-follow" => [new(1.25, .5, 1), new(2.25, -.5, 1), new(3.5, -.5, 1), new(3.5, 1.5, 1), new(2.5, 1.5, 1)],
            "retained" => [new(.5, .4, 1), new(2.5, .4, 1)],
            "tangent" => [new(.5, .4, 1), new(2.5, 1.4, 1)],
            _ => [new(.5, .6, 1), new(1.5, -.3, 1), new(2.5, .6, 1)],
        };
        var knots = new double[points.Length + 2];
        for (var i = 0; i < points.Length; i++)
            knots[i + 1] = (double)i / (points.Length - 1);
        knots[^1] = 1;
        return new(1, points, knots);
    }

    private static BSplineCurve MakeUv(double offset) =>
        new(1, [default, new(1, 0, 0)], [offset, offset, 1 + offset, 1 + offset]);

    private static Point3d EdgeMidpoint(Brep body, BrepEdgeId edge)
    {
        var value = body.GetEdge(edge);
        return value.Curve.Evaluate(value.Interval.Midpoint);
    }

    private static Point3d ReadPoint(double[] values, int i) => new(values[i], values[i + 1], values[i + 2]);

    private static async Task AssertNear(Point3d actual, Point3d expected) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThanOrEqualTo(Tolerance).Because($"{actual} vs {expected}");
}
