using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceControlSeamTests
{
    private const double Tolerance = 1e-7;
    private static readonly double[] Linear = [0, 0, 1, 1];
    private static readonly double[] Cubic = [0, 0, 0, 0, 1, 1, 1, 1];
    private static readonly double[] Retimed = [2, 2, 2, 2, 7, 7, 7, 7];
    private static readonly double[] Five = [0, 0, 0, 0, .5, 1, 1, 1, 1];
    private static readonly Point3d[] Row = [default, new(1, 0, .5), new(2, 0, -.5), new(3, 0, 0)];

    [Test]
    [Arguments("same")]
    [Arguments("reversed")]
    [Arguments("closed-weights")]
    [Arguments("unclamped")]
    [Arguments("degree")]
    [Arguments("count")]
    [Arguments("knots")]
    [Arguments("weights")]
    [Arguments("points")]
    public async Task Should_match_the_native_boundary_pairs_and_diagnostics(string name)
    {
        var plain = Ruled();
        var (first, second) = name switch
        {
            "same" => (plain, Ruled()),
            "reversed" => (plain, Ruled(reverse: true, along: Retimed)),
            "closed-weights" => (Ruled(closed: true, weights: [1, .5, .75, 1]),
                Ruled(reverse: true, closed: true, along: Retimed, weights: [4, 2, 3, 4])),
            "unclamped" => (plain, Ruled(across: [0, 1, 2, 3])),
            "degree" => (plain, Ruled(along: [0, 0, 0, .5, 1, 1, 1])),
            "count" => (plain, Ruled(along: Five)),
            "knots" => (Ruled(along: Five), Ruled(along: [0, 0, 0, 0, .4, 1, 1, 1, 1])),
            "weights" => (plain, Ruled(weights: [1, 1, 2, 1])),
            "points" => (plain, Ruled(gap: .125)),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        var result = first.MatchBoundaryControlPoints(SurfaceBoundarySides.MinimumU, second, SurfaceBoundarySides.MinimumU, Tolerance);
        var data = result.Mismatch is { } mismatch ? Encode(mismatch) :
            [0, result.Pairs.Length, .. result.Pairs.SelectMany(p => new double[] { p.First.U, p.First.V, p.Second.U, p.Second.V })];
        await SurfaceControlNetEditTests.CheckValues(data, (await CurvatureSampleReference.Read())[$"control-seam-{name}"], 2e-12);
    }

    [Test]
    [Arguments("absolute")]
    [Arguments("soft")]
    [Arguments("interior")]
    public async Task Should_move_sewn_panels_and_validate_the_shared_edge_after_record_round_trip(string mode)
    {
        var original = Sewn();
        var record = BrepConverter.ToRecordWithRadialUses(original);
        var reference = await CurvatureSampleReference.Read();
        var seam = BrepOperations.GetControlSeams(record).Single();
        await SurfaceControlNetEditTests.CheckValues(
            [original.Faces.Length, original.Edges.Length, original.Vertices.Length, seam.Match.Pairs.Length], reference["control-seam-body"], 0);
        await Assert.That(seam.Match.Mismatch).IsNull();
        var lower = FindLower(original);
        var upper = new BrepFaceId(1 - lower.Index);
        var moved = mode switch
        {
            "absolute" => BrepOperations.SetFaceControlPoints(record, lower, [new(new(2, 1), new(1, 1, 1.25))]),
            "soft" => BrepOperations.MoveFaceControlPoints(record, lower, [new(1, 1)], new(0, 0, .5), new(1)),
            "interior" => BrepOperations.SetFaceControlPoints(record, lower, [new(new(1, 1), new(1, .5, .75))]),
            _ => throw new ArgumentOutOfRangeException(nameof(mode)),
        };
        var after = BrepConverter.ToKernel(moved);
        await SurfaceControlNetEditTests.CheckValues(Encode(after.GetFace(lower).NurbsForm), reference[$"control-seam-{mode}-lower"], 2e-12);
        await SurfaceControlNetEditTests.CheckValues(Encode(after.GetFace(upper).NurbsForm), reference[$"control-seam-{mode}-upper"], 2e-12);
        var rebuiltSeam = after.GetControlSeams().Single();
        await Assert.That(rebuiltSeam.Edge).IsEqualTo(seam.Edge);
        await Assert.That(rebuiltSeam.Match.Mismatch).IsNull();
        await Assert.That(after.GetRadialEdgeUses(seam.Edge).SequenceEqual(original.GetRadialEdgeUses(seam.Edge))).IsTrue();
        var spatial = after.GetEdge(seam.Edge);
        foreach (var use in after.GetRadialEdgeUses(seam.Edge).ToArray())
        {
            var face = after.GetFace(use.Face);
            var trim = after.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            var inside = spatial.Curve.TryBoundLiftGap(trim.ParameterCurve, face.NurbsForm, out var gap, spatial.Interval, sufficientBound: Tolerance);
            await Assert.That(inside).IsTrue();
            await Assert.That(gap).IsLessThanOrEqualTo(Tolerance);
        }
        if (mode == "interior")
            await Assert.That(after.Edges.ToArray().Select(edge => edge.Interval).SequenceEqual(original.Edges.ToArray().Select(edge => edge.Interval))).IsTrue();
        await Assert.That(original.GetFace(lower).NurbsForm.ControlPoints[9].Z).IsEqualTo(.5);
    }

    [Test]
    public async Task Should_refuse_an_incompatible_seam_by_edge_and_allow_an_interior_edit()
    {
        var original = Sewn(mismatch: true);
        var lower = FindLower(original);
        var seams = original.GetControlSeams();
        await Assert.That(seams.Length).IsEqualTo(1);
        var seam = seams[0];
        var actual = seam.Match.Mismatch!.Value;
        var native = (await CurvatureSampleReference.Read())["control-seam-body-mismatch"];
        var values = Encode(actual);
        await Assert.That(values[0]).IsEqualTo(native[0]);
        await Assert.That(Math.Min(values[1], values[2])).IsEqualTo(Math.Min(native[1], native[2]));
        await Assert.That(Math.Max(values[1], values[2])).IsEqualTo(Math.Max(native[1], native[2]));
        await Assert.That(() => original.WithFaceControlPointMoves(lower, [new(new(2, 1), new(1, 1, 1.25))]))
            .Throws<BrepControlSeamMismatchException>().WithMessageMatching($"*edge {seam.Edge.Index}*KnotCount*");
        var edited = original.WithFaceControlPointMoves(lower, [new(new(1, 1), new(1, .5, .75))]);
        var other = new BrepFaceId(1 - lower.Index);
        await Assert.That(edited.GetFace(other)).IsSameReferenceAs(original.GetFace(other));
        await Assert.That(edited.GetEdge(seam.Edge).Curve).IsSameReferenceAs(original.GetEdge(seam.Edge).Curve);
    }

    [Test]
    public async Task Should_follow_a_moved_corner_transitively_across_two_shared_edges()
    {
        var originals = new[] { Grid(0, 0), Grid(1, 0), Grid(1, 1) };
        var body = BrepStitcher.IntoShell(originals, Tolerance).Body;
        var before = body.GetControlSeams();
        await Assert.That(before.Length).IsEqualTo(2);
        var selected = Enumerable.Range(0, body.Faces.Length)
            .Single(i => body.Faces[i].NurbsForm.ControlPoints[0] == default);
        var after = body.WithFaceControlPointMoves(new(selected), [new(new(1, 1), new(1, 1, .5))]);
        var hits = after.Faces.ToArray().Count(face => face.NurbsForm.ControlPoints.Contains(new Point3d(1, 1, .5)));
        await Assert.That(hits).IsEqualTo(3);
        await Assert.That(after.Vertices.ToArray().Count(vertex => vertex.Point == new Point3d(1, 1, .5))).IsEqualTo(1);
        await Assert.That(after.GetControlSeams().All(seam => seam.Match.Mismatch is null)).IsTrue();
    }

    private static double[] Encode(SurfaceControlSeamMismatch mismatch) => mismatch.Kind switch
    {
        SurfaceControlSeamMismatchKind.Degree or SurfaceControlSeamMismatchKind.KnotCount =>
            [(int)mismatch.Kind + 1, mismatch.FirstValue!.Value, mismatch.SecondValue!.Value],
        SurfaceControlSeamMismatchKind.Knots or SurfaceControlSeamMismatchKind.Weights => [(int)mismatch.Kind + 1, mismatch.Index!.Value],
        SurfaceControlSeamMismatchKind.Points => [(int)mismatch.Kind + 1, mismatch.Index!.Value, mismatch.Gap!.Value],
        _ => [(int)mismatch.Kind + 1],
    };

    private static double[] Encode(BSplineSurface surface) =>
        [surface.ControlPointCountU, surface.ControlPointCountV, .. surface.ControlPoints.ToArray().SelectMany(p => new[] { p.X, p.Y, p.Z })];


    private static Brep Sewn(bool mismatch = false)
    {
        var a = Panel(upper: false);
        var b = Panel(upper: true);
        if (mismatch)
            b = b.InsertKnotsV([4.5]);
        return BrepStitcher.IntoShell([Sheet(a), Sheet(b)], Tolerance).Body;
    }

    private static BrepFaceId FindLower(Brep body) =>
        new(Enumerable.Range(0, body.Faces.Length).Single(face => body.Faces[face].NurbsForm.ControlPoints[0].Y == 0));

    private static Brep Grid(int x, int y)
    {
        Point3d Point(int u, int v) => new(u, v, .125 * u * v);
        return Sheet(new(1, 1, [Point(x, y), Point(x, y + 1), Point(x + 1, y), Point(x + 1, y + 1)], Linear, Linear));
    }

    private static Brep Sheet(BSplineSurface surface) => BrepPrimitives.CreateRectangularSplineSheet(surface, null).WithTolerance(Tolerance);

    private static BSplineSurface Panel(bool upper)
    {
        var controls = new Point3d[12];
        for (var i = 0; i < 3; i++)
            for (var j = 0; j < 4; j++)
            {
                var y = (upper ? 1 : 0) + i * .5;
                controls[i * 4 + j] = new(j, y, y == 1 ? Row[j].Z : i * (j % 2) * .0625);
            }
        return new(2, 3, controls, [0, 0, 0, 1, 1, 1], upper ? Retimed : Cubic);
    }

    private static BSplineSurface Ruled(bool reverse = false, bool closed = false, double[]? across = null, double[]? along = null,
        double[]? weights = null, double gap = 0)
    {
        var knots = along ?? Cubic;
        var count = knots.Length == 9 ? 5 : 4;
        var controls = new Point3d[2 * count];
        var actualWeights = weights is null ? [] : new double[2 * count];
        for (var i = 0; i < 2; i++)
            for (var column = 0; column < count; column++)
            {
                var j = reverse ? count - column - 1 : column;
                var point = Row[closed && j == 3 ? 0 : Math.Min(3, j)];
                controls[i * count + column] = point with { Y = i, Z = point.Z + (j == 2 ? gap : 0) };
                if (weights is not null)
                    actualWeights[i * count + column] = weights[j];
            }
        return BSplineSurface.CreateUnclamped(1, knots.Length - count - 1, controls, across ?? Linear, knots, actualWeights);
    }
}
