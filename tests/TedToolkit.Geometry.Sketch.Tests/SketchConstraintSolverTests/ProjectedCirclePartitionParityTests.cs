// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Replays crates/sketch/src/link_identity_tests.rs::circular_face_repartition_keeps_saved_profile_curve_ids.

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class ProjectedCirclePartitionParityTests
{
    [Test]
    public async Task Should_keep_the_four_saved_quadrants_across_an_arbitrary_new_two_arc_seam()
    {
        var saved = Quadrants();
        var read = Seam(1, default);
        SketchCurveRef2d[] arcs = [Arc(0), Arc(1), Arc(2), Arc(3)];
        if (!SketchConstraintSolver.TryRebindProjectedFace(saved, [0, 1, 2, 3, 4], arcs, read, out var result,
            dependentSources: [Arc(3)]))
            throw new InvalidOperationException("An unnamed circular boundary must survive repartition.");

        var solved = SketchConstraintSolver.Solve(result.Request);
        var held = result.Request.Arcs.SequenceEqual(saved.Arcs) && result.LinkedCurves.AsSpan().SequenceEqual(arcs);
        var points = result.Request.Points.SequenceEqual(saved.Points);
        var ids = result.Curves.All(match => match.RetainsIdentity && !match.IsPartial && !match.IsReversed &&
            match.Previous == match.Current);
        var offsets = true;
        foreach (var arc in arcs)
            offsets &= result.TryRebindOffsetSource(new(arc), out var offset) && offset.Curve == arc;
        var area = 0d;
        for (var i = 0; i < 4; i++)
        {
            var arc = solved.GetArcDimensions(i);
            area += .5 * arc.Radius * arc.Radius * arc.Sweep;
        }
        var count = result.LinkedPoints.Length;
        await Assert.That(solved.Succeeded).IsTrue();
        await Assert.That(held && points && ids && offsets).IsTrue();
        await Assert.That(count).IsEqualTo(5);
        await Assert.That(area).IsEqualTo(4 * Math.PI).Within(1e-10);
    }

    [Test]
    public async Task Should_keep_the_stored_traversal_and_offset_on_a_second_refresh()
    {
        var saved = Quadrants(reversed: true);
        var seam = Seam(1, new(2.9e-8, 0));
        if (!SketchConstraintSolver.TryRebindProjectedFace(saved, [0, 1, 2, 3, 4],
            [Arc(0), Arc(1), Arc(2), Arc(3)], seam, out var first))
            throw new InvalidOperationException();
        var secondRead = new SketchSolveRequest2d([new(default), new(new(-2, 0)), new(new(0, -2)), new(new(2, 0))])
        {
            Arcs = [new(0, 3, 1), new(0, 2, 3), new(0, 1, 2)],
        };
        if (!SketchConstraintSolver.TryRebindProjectedFace(first.Request, first.LinkedPoints.AsSpan(), first.LinkedCurves.AsSpan(),
            secondRead, out var second))
            throw new InvalidOperationException();
        var unchanged = second.Request.Arcs.SequenceEqual(saved.Arcs) && second.Request.Points.SequenceEqual(saved.Points);
        var source = new SketchOffsetSource2d(Arc(2), Forward: false);
        var preserved = second.TryRebindOffsetSource(source, out var match) && source == match;
        await Assert.That(unchanged && preserved).IsTrue();
    }

    [Test]
    public async Task Should_leave_named_and_open_link_matches_to_their_edge_correspondence()
    {
        var saved = Quadrants();
        var read = Seam(1, default);
        SketchCurveRef2d[] old = [Arc(0), Arc(1), Arc(2), Arc(3)];
        int[] points = [0, 1, 2, 3, 4];
        var open = SketchConstraintSolver.RebindProjectedLink(saved, points, old, read);
        var openCount = open.Request.Arcs.Length;
        var accepted = SketchConstraintSolver.TryRebindProjectedFace(saved, points, old, read, out var named,
            namedMatches: [new(Arc(2), Arc(1))]);
        var namedCount = named.Request.Arcs.Length;
        await Assert.That(openCount).IsEqualTo(2);
        await Assert.That(accepted).IsTrue();
        await Assert.That(namedCount).IsEqualTo(2);
    }

    [Test]
    public async Task Should_reject_incomplete_duplicate_and_double_coverage()
    {
        var held = Quadrants();
        var seam = Seam(1, default);
        var half = new SketchSolveRequest2d(seam.Points) { Arcs = [seam.Arcs[0]] };
        var duplicate = new SketchSolveRequest2d(seam.Points) { Arcs = [seam.Arcs[0], seam.Arcs[0]] };
        var twice = new SketchSolveRequest2d([new(default), new(new(2, 0)), new(new(0, 2)), new(new(-2, 0)), new(new(0, -2))])
        {
            Arcs = [new(0, 1, 3), new(0, 3, 1), new(0, 2, 4), new(0, 4, 2)],
        };
        SketchCurveRef2d[] old = [Arc(0), Arc(1), Arc(2), Arc(3)];
        int[] points = [0, 1, 2, 3, 4];
        var partialRead = SketchConstraintSolver.TryRebindProjectedFace(held, points, old, half, out _);
        var duplicateRead = SketchConstraintSolver.TryRebindProjectedFace(held, points, old, duplicate, out _);
        var doubleRead = SketchConstraintSolver.TryRebindProjectedFace(held, points, old, twice, out _);
        await Assert.That(partialRead || duplicateRead || doubleRead).IsFalse();
    }

    [Test]
    public async Task Should_follow_a_changed_radius_or_center_instead_of_replaying_the_saved_edges()
    {
        var held = Quadrants();
        SketchCurveRef2d[] old = [Arc(0), Arc(1), Arc(2), Arc(3)];
        var moved = true;
        foreach (var next in new[] { (2d, default(Point2d)), (1d, new Point2d(3.1e-8, 0)) })
        {
            var geometry = Seam(next.Item1, next.Item2);
            if (!SketchConstraintSolver.TryRebindProjectedFace(held, [0, 1, 2, 3, 4], old, geometry, out var current))
                throw new InvalidOperationException();
            var count = current.Request.Arcs.Length;
            var center = current.Request.Points[current.Request.Arcs[0].Center].Position;
            moved &= count == 2 && center == next.Item2;
        }
        await Assert.That(moved).IsTrue();
    }

    private static SketchCurveRef2d Arc(int index) => new(SketchCurveKind2d.Arc, index);

    private static SketchSolveRequest2d Quadrants(bool reversed = false) =>
        new(new SketchPoint2d[] { new(default, true), new(new(2, 0), true), new(new(0, 2), true), new(new(-2, 0), true), new(new(0, -2), true) })
        {
            Arcs = new SketchArc2d[] { new(0, 1, 2, IsFixed: true), new(0, 2, 3, IsFixed: true),
                new(0, 3, 4, IsReversed: reversed, IsFixed: true), new(0, 4, 1, IsFixed: true) },
        };

    private static SketchSolveRequest2d Seam(double scale, Point2d c) =>
        new(new SketchPoint2d[] { new(c), new(new(c.X - 2 * scale, c.Y)), new(new(c.X + 1.2 * scale, c.Y + 1.6 * scale)) })
        {
            Arcs = new SketchArc2d[] { new(0, 1, 2), new(0, 2, 1) },
        };
}
