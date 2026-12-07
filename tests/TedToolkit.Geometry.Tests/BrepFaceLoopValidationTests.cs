namespace TedToolkit.Geometry.Tests;

internal sealed class BrepFaceLoopValidationTests
{
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    [Arguments(5)]
    [Arguments(6)]
    [Arguments(7)]
    [Arguments(8)]
    public async Task Should_match_the_native_nesting_contact_and_shared_vertex_checks(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())["brep-face-loop-validation"];
        var body = MakeFace(scenario);
        var evidence = body.CheckFaceLoops(new(0), checkIntersections: true);
        var trimmed = evidence.Where(issue => issue.Kind == BrepFaceLoopIssueKind.IntersectingTrims).ToArray();
        var shared = evidence.Where(issue => issue.Kind == BrepFaceLoopIssueKind.SharedVertex).ToArray();
        var nesting = evidence.Where(issue => issue.Kind is BrepFaceLoopIssueKind.OutsideOuterLoop
            or BrepFaceLoopIssueKind.OnOuterBoundary or BrepFaceLoopIssueKind.NestedInnerLoop).ToArray();
        var offset = 3 * scenario;
        await Assert.That(nesting.Length == 0).IsEqualTo(native[offset] != 0);
        await Assert.That(trimmed.Length == 0).IsEqualTo(native[offset + 1] != 0);
        await Assert.That(shared.Length == 0).IsEqualTo(native[offset + 2] != 0);
        await Assert.That(evidence.All(issue => issue.Loop != issue.OtherLoop)).IsTrue();
        if (scenario == 4)
        {
            await Assert.That(body.CheckFaceLoops(new(0))).IsEmpty();
            await Assert.That(trimmed.Single().Parameters).IsNotNull();
        }
        if (scenario == 5)
            await Assert.That(body.GetVertex(shared.Single().Vertex!.Value).Point).IsEqualTo(new Point3d(3, 3, 0));
    }

    [Test]
    public async Task Should_report_a_misplaced_hole_in_the_solid_check_before_evaluating_volume()
    {
        var body = BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 4, 1, 2, 0, 360);
        var cap = body.Faces.ToArray().First(face => face.Loops.Length == 2);
        var hole = cap.Loops[1];
        var loops = body.Loops.ToArray();
        var uses = loops[hole.Index].Edges.ToArray();
        for (var i = 0; i < uses.Length; i++)
        {
            var source = (BSplineCurve)uses[i].ParameterCurve;
            var shifted = Array.ConvertAll(source.ControlPoints.ToArray(), point => point.Along(new(1, 0, 0), 4));
            uses[i] = uses[i] with { ParameterCurve = new BSplineCurve(source.Degree, shifted, source.Knots, source.Weights) };
        }
        loops[hole.Index] = new(uses);
        var invalid = new Brep(body.Vertices.ToArray(), body.Edges.ToArray(), loops, body.Faces.ToArray(),
            body.Shells.ToArray(), body.Regions.ToArray(), body.Tolerance);
        var check = invalid.CheckOutwardSolid();
        await Assert.That(check.Status).IsEqualTo(BrepSolidCheckStatus.InvalidFaceLoops);
        await Assert.That(check.FaceLoopIssue?.Kind).IsEqualTo(BrepFaceLoopIssueKind.OutsideOuterLoop);
        await Assert.That(check.Loop).IsEqualTo(hole);
        await Assert.That(check.Volume).IsNull();
    }

    [Test]
    [Arguments(0, 0)]
    [Arguments(2, 1)]
    [Arguments(4, 2)]
    [Arguments(5, 3)]
    [Arguments(6, 4)]
    [Arguments(8, 5)]
    [Arguments(9, 6)]
    [Arguments(10, 7)]
    [Arguments(11, 8)]
    public async Task Should_match_native_spatial_vertex_and_edge_coincidence(int scenario, int row)
    {
        var native = (await CurvatureSampleReference.Read())["brep-face-boundary-coincidence"];
        var body = MakeFace(scenario);
        var evidence = body.CheckFaceBoundaryCoincidence(new(0));
        await Assert.That(evidence.CoincidentVertices is null).IsEqualTo(native[2 * row] != 0);
        await Assert.That(evidence.OverlappingEdges is null).IsEqualTo(native[2 * row + 1] != 0);
        await Assert.That(evidence.HasUnmeasuredEdges).IsFalse();
        if (scenario == 10)
            await Assert.That(evidence.CoincidentVertices).IsEqualTo((new BrepVertexId(0), new BrepVertexId(4)));
        if (scenario == 11)
            await Assert.That(evidence.OverlappingEdges).IsEqualTo((new BrepEdgeId(6), new BrepEdgeId(8)));
    }

    [Test]
    public async Task Should_observe_cancellation()
    {
        var body = MakeFace(0);
        using var cancellation = new CancellationTokenSource();
        cancellation.Cancel();
        await Assert.That(() => body.CheckFaceLoops(new(0), cancellationToken: cancellation.Token))
            .Throws<OperationCanceledException>();
        await Assert.That(() => body.CheckFaceBoundaryCoincidence(new(0), cancellation.Token))
            .Throws<OperationCanceledException>();
    }

    internal static Brep MakeFace(int scenario)
    {
        Bounds2d[] holes = scenario switch
        {
            0 => [new(1, 2, 3, 4), new(6, 6, 8, 8)],
            1 => [new(10.5, 3, 11.5, 5)],
            2 => [new(0, 3, 1, 5)],
            3 => [new(1, 1, 7, 7), new(3, 3, 4, 4)],
            4 => [new(2, 2, 5, 5), new(4, 4.5, 7, 8)],
            5 => [new(1, 1, 3, 3), new(3, 3, 5, 5)],
            6 => [new(1, 1, 4, 4), new(4, 1, 7, 4)],
            7 or 9 or 10 or 12 => [],
            11 => [new(1, 1, 4, 5), new(4, 2, 7, 4)],
            13 or 15 or 16 or 17 or 18 => [new(2, 2, 5, 5), new(2, 2, 5, 5)],
            14 => [new(2, 2, 5, 5), new(2, 2, 5, 5), new(2, 2, 5, 5)],
            19 => [new(1, 1, 9, 9), new(3, 3, 7, 7), new(4, 4, 6, 6)],
            20 => [new(2, 2, 5, 5), new(6.25, 3, 7, 4)],
            _ => [new(2, 2, 5, 5), new(5.5, 3, 7, 4)],
        };
        Bounds2d[] rectangles = [new(0, 0, 10, 10), .. holes];
        var vertices = new List<BrepVertex>();
        var edges = new List<BrepEdge>();
        var loops = new List<BrepLoop>();
        for (var i = 0; i < rectangles.Length; i++)
        {
            var bounds = rectangles[i];
            var x = bounds.Min.X;
            var y = bounds.Min.Y;
            var u = bounds.Max.X;
            var v = bounds.Max.Y;
            Point3d[] corners = i == 0 || scenario == 19 && i == 2 ? [new(x, y, 0), new(u, y, 0), new(u, v, 0), new(x, v, 0)]
                : [new(x, y, 0), new(x, v, 0), new(u, v, 0), new(u, y, 0)];
            var ids = new BrepVertexId[corners.Length];
            var reversed = scenario == 16 && i == 2;
            // Record order visits the stored endpoints of the first edge, even when its use is reversed.
            for (var index = 0; index < ids.Length; index++)
            {
                var j = reversed && index < 2 ? 1 - index : index;
                var existing = scenario == 5 ? vertices.FindIndex(vertex => vertex.Point == corners[j]) : -1;
                ids[j] = new(existing < 0 ? vertices.Count : existing);
                if (existing < 0)
                    vertices.Add(new(corners[j]) { Tolerance = 1e-7 });
            }
            var uses = new BrepEdgeUse[4];
            for (var j = 0; j < uses.Length; j++)
            {
                var next = (j + 1) % uses.Length;
                var a = corners[j];
                var b = corners[next];
                ICurve3d curve = scenario is (8 or 20) && i == 1 && j == 2
                    ? new BSplineCurve(2, [a, new(7, 3.5, 0), b], [0, 0, 0, 1, 1, 1], [1, .8, 1])
                    : new LineSegment3d(reversed ? b : a, reversed ? a : b);
                ICurve3d parameterCurve = curve;
                if (i == 2 && scenario is 15 or 17 or 18)
                {
                    var height = scenario switch { 15 => 0.3, 17 => 3e-7, _ => 5e-7 };
                    parameterCurve = new LineSegment3d(a, b);
                    curve = new BSplineCurve(2, [a, new((a.X + b.X) / 2, (a.Y + b.Y) / 2, height), b], [0, 0, 0, 1, 1, 1]);
                }
                uses[j] = new(new(edges.Count), reversed, parameterCurve);
                edges.Add(new(curve, new(0, 1), ids[reversed ? next : j], ids[reversed ? j : next]) { Tolerance = 1e-7 });
            }
            loops.Add(new(uses));
        }
        if (scenario == 7)
            loops.Add(new([], new(0)));
        if (scenario is 9 or 10)
        {
            loops.Add(new([], new(vertices.Count)));
            vertices.Add(new(new(scenario == 9 ? 1e-12 : 0.5e-12, 0, 0)) { Tolerance = 1e-7 });
        }
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var idsOfLoops = Enumerable.Range(0, loops.Count).Select(index => new BrepLoopId(index)).ToArray();
        return new([.. vertices], [.. edges], [.. loops], [new(plane, new(-2, -2, 12, 12), idsOfLoops)],
            [new(new(0), [new(new(0), false), new(new(0), true)])], [new(true, [new(0)])], 1e-7);
    }
}
