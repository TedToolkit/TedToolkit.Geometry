using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class TryAnalyzeBlendRolloverTests
{
    private const double Tolerance = 1e-6;
    private static readonly Point3d[] Retained = [new(.5, .6, 1), new(2.5, .6, 1)];

    /// <summary>Checks normalized rail intervals, rollover dispatch, and the selected full guide against the pinned solver.</summary>
    [Test]
    [Arguments("inside", false)]
    [Arguments("along-edge", false)]
    [Arguments("edge-to-face", false)]
    [Arguments("short-start", false)]
    [Arguments("short-end", false)]
    [Arguments("segmented", false)]
    [Arguments("whole-first", true)]
    [Arguments("whole-second", true)]
    [Arguments("whole-right", true)]
    [Arguments("unclosed", false)]
    public async Task Should_classify_and_select_the_same_rollover_as_the_pinned_solver(string key, bool closed)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 2, 1);
        var front = CliffRolloverRailTests.FindTopUse(box, 0);
        var first = new BlendRolloverRail(front.Face, MakeRail(key));
        var second = new BlendRolloverRail(front.Face, MakeRail(key == "whole-second" ? "reverse-outside" : "inside"));
        var native = (await SolidCoreReference.ReadObservations("blend_rollover_classification",
            "TEDTOOLKIT_BLEND_ROLLOVER_CLASSIFICATION_REFERENCE"))[key];

        var accepted = box.TryAnalyzeBlendRollover(first, second, closed, out var analysis, Tolerance);

        await Assert.That(accepted).IsTrue();
        await Assert.That((int)analysis!.Kind).IsEqualTo((int)native[0]);
        var next = await AssertIntervals(analysis.First, native, 1);
        next = await AssertIntervals(analysis.Second, native, next);
        if (analysis.Kind != BlendRolloverKind.Full)
        {
            await Assert.That(next).IsEqualTo(native.Length);
            return;
        }

        var rolled = analysis.First.IsOutside ? first : second;
        var side = ReadSide(box, front.Face, material: key == "whole-right");
        var nativeEdge = box.GetLoop(box.GetFace(front.Face).Loops[0]).GetTrim(front.TrimIndex).Edge!.Value;
        var selected = box.TrySelectFullCliffRollover(rolled, nativeEdge, side, out var guide);

        await Assert.That(selected).IsTrue();
        await Assert.That(guide.BoundaryEdgeCount).IsEqualTo((int)native[next++]);
        await Assert.That(guide.TrimSideFaces).IsEqualTo(native[next++] == 1);
        var trim = box.GetLoop(box.GetFace(guide.FirstBoundaryUse.Face).Loops[0]).GetTrim(guide.FirstBoundaryUse.TrimIndex);
        var id = trim.Edge!.Value;
        var hit = box.ClosestPointOnEdge(id, rolled.Curve.Evaluate(rolled.Curve.DomainStart));
        await Assert.That(hit).IsNotNull();
        var point = new Point3d(native[next], native[next + 1], native[next + 2]);
        await Assert.That(hit!.Value.Point.OffsetFrom(point).Length).IsLessThanOrEqualTo(Tolerance);
        await Assert.That(box.TryGetEdgeTangent(id, hit.Value.EdgeParameter!.Value, out var direction)).IsTrue();
        if (trim.IsReversed ^ guide.ReverseBoundary)
            direction = direction.Scale(-1);
        var expected = new Vector3d(native[next + 3], native[next + 4], native[next + 5]);
        await Assert.That(direction.Subtract(expected).Length).IsLessThanOrEqualTo(Tolerance);
    }

    /// <summary>Checks that a rail touching a straight boundary at one polyline corner stays on the original face.</summary>
    [Test]
    public async Task Should_retain_a_rail_that_grazes_a_sharp_rim_without_leaving_the_face()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 2, 1);
        var guide = CliffRolloverRailTests.FindTopUse(box, 0);
        var curve = MakeRail("grazing");
        var first = new BlendRolloverRail(guide.Face, curve);
        var retained = new BlendRolloverRail(guide.Face, MakeRail("inside"));
        var native = (await SolidCoreReference.ReadObservations("blend_rollover_classification",
            "TEDTOOLKIT_BLEND_ROLLOVER_CLASSIFICATION_REFERENCE"))["grazing"];

        var accepted = box.TryAnalyzeBlendRollover(first, retained, false, out var analysis, Tolerance);

        await Assert.That(native[0]).IsEqualTo((double)BlendRolloverKind.Segmented);
        await Assert.That(accepted).IsTrue();
        await Assert.That(analysis!.Kind).IsEqualTo(BlendRolloverKind.Retained);
        await Assert.That(analysis.First.Intervals.Length).IsEqualTo(1);
        for (var i = 0; i <= 16; i++)
        {
            var p = curve.Evaluate(i / 16d);
            await Assert.That(p.Y).IsGreaterThanOrEqualTo(0);
            await Assert.That(p.Y).IsLessThanOrEqualTo(2);
            await Assert.That(p.X).IsGreaterThanOrEqualTo(0);
            await Assert.That(p.X).IsLessThanOrEqualTo(3);
        }
    }

    /// <summary>Checks that traced closed rails can drive a sharp rollover without supplying a guide trim or traversal direction.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_route_a_closed_rail_into_extension_and_replacement(bool secondRolls)
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 2, 1);
        var front = CliffRolloverRailTests.FindTopUse(source, 0);
        var edge = source.GetLoop(source.GetFace(front.Face).Loops[0]).GetTrim(front.TrimIndex).Edge!.Value;
        var side = ReadSide(source, front.Face, material: false);
        var trimSide = ReadSide(source, front.Face, material: true);
        var outside = new BlendRolloverRail(front.Face, Polyline(
            [new(.5, -.5, 1), new(3.5, -.5, 1), new(3.5, 2.5, 1), new(-.5, 2.5, 1), new(-.5, -.5, 1), new(.5, -.5, 1)]));
        var inside = new BlendRolloverRail(front.Face, Polyline(
            [new(.5, .4, 1), new(2.5, .4, 1), new(2.5, 1.6, 1), new(.5, 1.6, 1), new(.5, .4, 1)]));
        var (first, second) = secondRolls ? (inside, outside) : (outside, inside);
        var blend = new PlanarSurface3d(new(0, 0, 1.25), new(1, 0, 0), new(0, 1, 0)).CreatePatch(new(0, 0, 3, 2));
        var native = (await SolidCoreReference.ReadObservations("blend_rollover_classification",
            "TEDTOOLKIT_BLEND_ROLLOVER_CLASSIFICATION_REFERENCE"))["closed-loop"];

        var analyzed = source.TryAnalyzeBlendRollover(first, second, true, out var analysis);
        var recovered = source.TryRecoverFullCliffRollover(blend, edge, side, first, second, .5, out var body);
        var trimRequired = source.TryRecoverFullCliffRollover(blend, edge, trimSide, first, second, .5, out var unavailable);
        var lower = new PlanarSurface3d(new(0, 0, .75), new(1, 0, 0), new(0, 1, 0)).CreatePatch(new(0, 0, 3, 2));
        var trimmed = source.TryRecoverFullCliffRollover(lower, edge, trimSide, first, second, .5, out var cut);

        await Assert.That(analyzed).IsTrue();
        await Assert.That((int)analysis!.Kind).IsEqualTo((int)native[0]);
        var next = await AssertIntervals(secondRolls ? analysis.Second : analysis.First, native, 1);
        _ = await AssertIntervals(secondRolls ? analysis.First : analysis.Second, native, next);
        await Assert.That(recovered).IsTrue();
        await Assert.That(trimRequired).IsFalse();
        await Assert.That(unavailable).IsNull();
        await Assert.That(trimmed).IsTrue();
        await Assert.That(cut!.GetVolume(1e-8)).IsEqualTo(4.5).Within(3 * Tolerance);
        var record = BrepConverter.ToRecordWithRadialUses(body!);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepOperations.Measure(record, 1e-8).Volume).IsEqualTo(7.5).Within(3 * Tolerance);
        await Assert.That(source.GetVolume()).IsEqualTo(6).Within(Tolerance);
    }

    private static BrepFaceUse ReadSide(Brep body, BrepFaceId face, bool material) =>
        body.Regions.ToArray().Where(r => material ? !r.IsVoid : r.IsExterior)
            .SelectMany(r => r.Shells.ToArray()).SelectMany(id => body.GetShell(id).Faces.ToArray()).Single(use => use.Face == face);

    private static async Task<int> AssertIntervals(BlendRolloverRailAnalysis actual, double[] native, int index)
    {
        await Assert.That(actual.Intervals.Length).IsEqualTo((int)native[index++]);
        foreach (var part in actual.Intervals)
        {
            await Assert.That(part.Parameters.Min).IsEqualTo(native[index++]).Within(Tolerance);
            await Assert.That(part.Parameters.Max).IsEqualTo(native[index++]).Within(Tolerance);
            await Assert.That(part.Midpoint.Classification.Location != BrepFacePointLocation.Outside).IsEqualTo(native[index++] == 1);
        }
        return index;
    }

    private static BSplineCurve MakeRail(string key) => Polyline(key switch
    {
        "along-edge" => [new(.4, 0, 1), new(2.7, 0, 1)],
        "grazing" => [new(.3, .6, 1), new(1.5, 0, 1), new(2.7, .6, 1)],
        "edge-to-face" => [new(.4, 0, 1), new(1.1, 0, 1), new(1.5, .6, 1), new(2.3, .6, 1)],
        "short-start" => [new(-.000025, .6, 1), new(1.5, .6, 1)],
        "short-end" => [new(.5, .6, 1), new(3.000030, .6, 1)],
        "segmented" => [new(.5, .6, 1), new(1.5, -.3, 1), new(2.5, .6, 1)],
        "whole-first" or "unclosed" => [new(.5, -.5, 1), new(2.8, -.5, 1)],
        "reverse-outside" => [new(2.5, -.5, 1), new(.2, -.5, 1)],
        "whole-right" => [new(3.3, .4, 1), new(3.3, 1.7, 1)],
        _ => Retained,
    });

    private static BSplineCurve Polyline(Point3d[] points)
    {
        var knots = new double[points.Length + 2];
        for (var i = 0; i < points.Length; i++)
            knots[i + 1] = (double)i / (points.Length - 1);
        knots[^1] = 1;
        return new(1, points, knots);
    }
}
