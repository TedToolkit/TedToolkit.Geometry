namespace TedToolkit.Geometry.Tests;

internal sealed class BrepFaceLoopContainmentTests
{
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(3)]
    [Arguments(4)]
    [Arguments(5)]
    [Arguments(6)]
    [Arguments(7)]
    [Arguments(8)]
    [Arguments(9)]
    [Arguments(12)]
    [Arguments(19)]
    [Arguments(20)]
    public async Task Should_match_solidcore_area_loop_roles_winding_and_final_bisector_parents(int scenario)
    {
        var expected = (await ReadNative())[$"loops-{scenario}"];
        var body = BrepFaceLoopValidationTests.MakeFace(scenario);
        await Assert.That(expected[0]).IsEqualTo(1d);
        await Assert.That(body.TryClassifyFaceLoops(new(0), out var actual)).IsTrue();
        await Assert.That(actual.Length).IsEqualTo((expected.Length - 1) / 3);
        for (var i = 0; i < actual.Length; i++)
        {
            var offset = 1 + i * 3;
            await Assert.That(actual[i].Loop.Index).IsEqualTo(i);
            await Assert.That((int)actual[i].Role).IsEqualTo((int)expected[offset]);
            var direction = actual[i].Orientation switch
            {
                BrepLoopOrientation.Counterclockwise => 1d,
                BrepLoopOrientation.Clockwise => -1d,
                _ => 0d,
            };
            await Assert.That(direction).IsEqualTo(expected[offset + 1]);
            if (expected[offset + 2] >= 0)
                await Assert.That(actual[i].Parent?.Index).IsEqualTo((int)expected[offset + 2]);
            else
                await Assert.That(actual[i].Parent).IsNull();
        }

        if (scenario is 4 or 5 or 6 or 8)
        {
            var checks = body.CheckFaceLoops(new(0), checkIntersections: true);
            await Assert.That(checks.Any(issue => issue.Kind == BrepFaceLoopIssueKind.IntersectingTrims)).IsTrue();
        }
    }

    [Test]
    public async Task Should_match_native_refusal_when_the_inner_loop_touches_the_outer_loop()
    {
        const int scenario = 2;
        var expected = (await ReadNative())[$"loops-{scenario}"];
        await Assert.That(expected[0]).IsEqualTo(0d);
        var body = BrepFaceLoopValidationTests.MakeFace(scenario);
        await Assert.That(body.TryClassifyFaceLoops(new(0), out var loops)).IsFalse();
        await Assert.That(loops).IsEmpty();
    }

    [Test]
    public async Task Should_classify_a_short_loop_across_disjoint_edge_clocks()
    {
        var expected = (await ReadNative())["loops-mixed-clocks"];
        await Assert.That(expected.SequenceEqual(new[] { 1d, (int)BrepFaceLoopRole.Outer, 1d, -1d })).IsTrue();
        Point3d[] corners = [new(0, 0, 0), new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)];
        var vertices = corners.Select(point => new BrepVertex(point) { Tolerance = 1e-7 }).ToArray();
        var edges = new BrepEdge[corners.Length];
        var boundary = new BrepEdgeUse[corners.Length];
        for (var i = 0; i < corners.Length; i++)
        {
            var next = (i + 1) % corners.Length;
            var start = 10d * i;
            var end = start + 1;
            var curve = new BSplineCurve(1, [corners[i], corners[next]], [start, start, end, end]);
            // Each edge falls below the ten-zone test. The last sample uses the first trim as a hint.
            edges[i] = new(curve, new(start, end), new(i), new(next)) { Tolerance = .06 };
            boundary[i] = new(new(i), false, curve);
        }

        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var body = new Brep(vertices, edges, [new(boundary)], [new(plane, new(-.2, -.2, 1.2, 1.2), [new(0)])],
            [new(new(0), [new(new(0), false), new(new(0), true)])], [new(true, [new(0)])], 1e-7);
        await Assert.That(body.TryClassifyFaceLoops(new(0), out var loops)).IsTrue();
        await Assert.That(loops.Single()).IsEqualTo(new BrepFaceLoopClassification(new(0), BrepFaceLoopRole.Outer,
            BrepLoopOrientation.Counterclockwise, null));
    }

    [Test]
    public async Task Should_observe_cancellation()
    {
        var body = BrepFaceLoopValidationTests.MakeFace(3);
        await Assert.That(() => body.TryClassifyFaceLoops(new(0), out _, new(true))).Throws<OperationCanceledException>();
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("face_loop_containment", "TEDTOOLKIT_FACE_LOOP_CONTAINMENT_REFERENCE");
}
