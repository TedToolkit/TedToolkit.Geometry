// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Replays engine/src/cmd/sketch_project_tests.rs::a_partial_cylinders_side_viewed_across_its_axis_keeps_following_the_face.

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class ProjectedCurvedFaceParityTests
{
    private static Frame3d Side => Frame3d.TryCreate(default, new(1, 0, 0), new(0, 0, 1), out var frame)
        ? frame : throw new InvalidOperationException();

    [Test]
    public async Task Should_refresh_the_sector_height_with_a_silhouette_and_without_the_near_cut()
    {
        var before = Sector(10);
        var after = Sector(16);
        if (!SketchConstraintSolver.TryProjectCurvedFace(before, Wall(before), Side, out var initial, out var names) ||
            !SketchConstraintSolver.TryProjectCurvedFace(after, Wall(after), Side, out var changed, out var nextNames))
            throw new InvalidOperationException("Both side views should produce closed projected boundaries.");

        var far = 40 * Math.Cos(100 * Math.PI / 180);
        var old = Corners(initial, far, 40, 10);
        var fresh = Corners(changed, far, 40, 16);
        var lostNames = names.IsEmpty && nextNames.IsEmpty;
        var points = Enumerable.Range(0, initial.Points.Length).ToArray();
        var curves = Enumerable.Range(0, initial.Segments.Length).Select(i => new SketchCurveRef2d(SketchCurveKind2d.Segment, i)).ToArray();
        if (!SketchConstraintSolver.TryRebindProjectedFace(initial, points, curves, changed, out var updated))
            throw new InvalidOperationException("The height edit should retain its projected wall.");

        var retained = updated.Curves.Length == 4 && updated.Curves.All(match => match.RetainsIdentity && !match.IsPartial);
        var solved = SketchConstraintSolver.Solve(updated.Request);
        var closed = Corners(updated.Request, far, 40, 16);
        var cornersFollow = true;
        foreach (var i in points)
        {
            var oldPoint = initial.Points[i].Position;
            var current = updated.Request.Points[updated.PointMap[i]].Position;
            cornersFollow &= current.DistanceTo(new(oldPoint.X, oldPoint.Y * 1.6)) < 1e-8;
        }
        await Assert.That(old && fresh && closed && cornersFollow).IsTrue();
        await Assert.That(retained && lostNames && solved.Succeeded).IsTrue();
    }

    [Test]
    public async Task Should_use_both_generators_of_a_complete_cylinder_without_the_topological_seam()
    {
        var body = BrepPrimitives.CreateCylinder(default, 15, 30);
        var accepted = SketchConstraintSolver.TryProjectCurvedFace(body, Wall(body), Side, out var view, out var edges);
        var rectangle = accepted && Corners(view, -15, 15, 30);
        await Assert.That(rectangle && edges.IsEmpty).IsTrue();
    }

    [Test]
    public async Task Should_keep_source_edge_addresses_on_a_closed_monotone_projection()
    {
        // Seen along Y this sector's x coordinate is strictly decreasing.
        // The two radial cuts are the true outline and each rim is a single line.
        var body = BrepPrimitives.CreateCylinder(default, 40, 10, 20, 100);
        var support = Wall(body);
        if (!SketchConstraintSolver.TryProjectCurvedFace(body, support, Side, out var view, out var owners))
            throw new InvalidOperationException();
        var rectangle = Corners(view, 40 * Math.Cos(100 * Math.PI / 180), 40 * Math.Cos(20 * Math.PI / 180), 10);
        var sources = owners.SequenceEqual(body.GetFaceEdgeIds(support));
        await Assert.That(rectangle && sources).IsTrue();
    }

    [Test]
    public async Task Should_refuse_a_nonlinear_image_a_planar_support_and_an_invalid_address()
    {
        var wall = Sector(10);
        var curved = SketchConstraintSolver.TryProjectCurvedFace(wall, Wall(wall), Frame3d.Identity, out var refused, out var edges);
        var empty = refused.Points.IsEmpty && edges.IsEmpty;
        var block = BrepPrimitives.CreateBox(default, 1, 2, 3);
        var flat = SketchConstraintSolver.TryProjectCurvedFace(block, new(0), Side, out _, out _);
        await Assert.That(curved || flat).IsFalse();
        await Assert.That(empty).IsTrue();
        await Assert.That(() => Run(wall, new(-1), default)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => Run(wall, Wall(wall), new(true))).Throws<OperationCanceledException>();

        static bool Run(Brep body, BrepFaceId id, CancellationToken token) =>
            SketchConstraintSolver.TryProjectCurvedFace(body, id, Side, out _, out _, token);
    }

    private static Brep Sector(double height) => BrepPrimitives.CreateCylinder(default, 40, height, -30, 100);

    private static BrepFaceId Wall(Brep body) => Enumerable.Range(0, body.Faces.Length)
        .Select(i => new BrepFaceId(i)).Single(id => !body.GetFace(id).Surface.IsPlanar());

    private static bool Corners(SketchSolveRequest2d request, double left, double right, double height)
    {
        if (request.Points.Length != 4 || request.Segments.Length != 4)
            return false;
        var points = request.Points.ToArray();
        Point2d[] expected = [new(left, 0), new(left, height), new(right, 0), new(right, height)];
        if (expected.Any(corner => points.Count(p => p.IsFixed && p.Position.DistanceTo(corner) < 1e-8) != 1))
            return false;
        var degree = new int[4];
        foreach (var segment in request.Segments)
        {
            degree[segment.Start]++;
            degree[segment.End]++;
            var change = points[segment.End].Position.OffsetFrom(points[segment.Start].Position);
            if (Math.Min(Math.Abs(change.X), Math.Abs(change.Y)) > 1e-8)
                return false;
        }
        return degree.All(value => value == 2);
    }
}
