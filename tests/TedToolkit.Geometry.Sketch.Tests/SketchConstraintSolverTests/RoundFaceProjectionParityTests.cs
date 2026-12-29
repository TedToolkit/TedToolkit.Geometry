// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises doc/src/project.rs::closed_by_silhouettes and sketch/src/link_loops.rs on round hosts.

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class RoundFaceProjectionParityTests
{
    [Test]
    public async Task Should_maintain_the_closed_silhouette_when_the_ball_moves_and_grows()
    {
        var before = BrepPrimitives.CreateSphere(Frame3d.Identity, 6);
        var edited = BrepPrimitives.CreateSphere(Frame3d.Identity.Translate(new(2, -3, 4)), 9);
        if (!SketchConstraintSolver.TryProjectCurvedFace(before, Support(before), Frame3d.Identity, out var initial, out var original) ||
            !SketchConstraintSolver.TryProjectCurvedFace(edited, Support(edited), Frame3d.Identity, out var fresh, out var names))
            throw new InvalidOperationException("A seam-only ball must close on its equator.");

        var round = original.IsEmpty && names.IsEmpty && initial.Circles.Length == 1 && initial.Points.Length == 1 &&
            initial.Segments.IsEmpty && initial.Arcs.IsEmpty && initial.Circles[0].IsFixed && Math.Abs(initial.Circles[0].Radius - 6) < 1e-8;
        var retained = SketchConstraintSolver.TryRebindProjectedFace(initial, [0], [new(SketchCurveKind2d.Circle, 0)],
            fresh, out var rebound) && rebound.Curves.Length == 1 && rebound.Curves[0].RetainsIdentity &&
            rebound.Request.Circles.Length == 1 && Math.Abs(rebound.Request.Circles[0].Radius - 9) < 1e-8 &&
            rebound.Request.Points[rebound.PointMap[0]].Position.DistanceTo(new(2, -3)) < 1e-8 &&
            SketchConstraintSolver.Solve(rebound.Request).Succeeded;
        await Assert.That(round && retained).IsTrue();
    }

    [Test]
    public async Task Should_rebind_a_pair_of_closed_rims_after_a_frustum_edit()
    {
        var body = BrepPrimitives.CreateCone(Frame3d.Identity, 10, 5, 12);
        var next = BrepPrimitives.CreateCone(Frame3d.Identity, 12, 6, 24);
        if (!SketchConstraintSolver.TryProjectCurvedFace(body, Support(body), Frame3d.Identity, out var initial, out var owners) ||
            !SketchConstraintSolver.TryProjectCurvedFace(next, Support(next), Frame3d.Identity, out var fresh, out var newOwners))
            throw new InvalidOperationException("The two projected rims should be a nested pair of circles.");

        var matched = owners.Length == 2 && newOwners.Length == 2 && owners.Distinct().Count() == 2 &&
            initial.Circles.Length == 2 && initial.Points.Length == 1 &&
            HasRadii(initial, 5, 10) &&
            SketchConstraintSolver.TryRebindProjectedFace(initial, [0],
                [new(SketchCurveKind2d.Circle, 0), new(SketchCurveKind2d.Circle, 1)], fresh, out var updated) &&
            updated.Curves.All(match => match.RetainsIdentity && !match.IsPartial) &&
            HasRadii(updated.Request, 6, 12) &&
            SketchConstraintSolver.Solve(updated.Request).Succeeded;
        await Assert.That(matched).IsTrue();
    }

    [Test]
    public async Task Should_leave_the_two_radial_edges_attached_to_their_projected_arcs()
    {
        var body = BrepPrimitives.CreateCone(Frame3d.Identity, 12, 6, 11, 0, 90);
        if (!SketchConstraintSolver.TryProjectCurvedFace(body, Support(body), Frame3d.Identity, out var sector, out var owners))
            throw new InvalidOperationException("Two arcs and two radial edges should form a closed sector.");

        var exact = sector.Arcs.Length == 2 && sector.Segments.Length == 2 && sector.Circles.IsEmpty &&
            sector.Points.Length == 5 && owners.Length == 4 && owners.Distinct().Count() == 4;
        var points = sector.Points.ToArray();
        var perimeter = new HashSet<int>();
        foreach (var arc in sector.Arcs)
        {
            var center = points[arc.Center].Position;
            var a = points[arc.Start].Position.OffsetFrom(center);
            var b = points[arc.End].Position.OffsetFrom(center);
            exact &= center.DistanceTo(default) < 1e-8 && a.Cross(b) > 0 && Math.Abs(a.Dot(b)) < 1e-8;
            perimeter.Add(arc.Start);
            perimeter.Add(arc.End);
        }
        foreach (var line in sector.Segments)
            exact &= perimeter.Remove(line.Start) && perimeter.Remove(line.End);
        for (var i = 0; i < owners.Length; i++)
        {
            var edge = body.GetEdge(owners[i]);
            var a = Frame3d.Identity.DropToPlane(edge.Curve.Evaluate(edge.Interval.Min));
            var b = Frame3d.Identity.DropToPlane(edge.Curve.Evaluate(edge.Interval.Max));
            var segment = i < sector.Segments.Length;
            var j = i - sector.Segments.Length;
            var start = points[segment ? sector.Segments[i].Start : sector.Arcs[j].Start].Position;
            var end = points[segment ? sector.Segments[i].End : sector.Arcs[j].End].Position;
            exact &= a.DistanceTo(start) < 1e-8 && b.DistanceTo(end) < 1e-8 ||
                a.DistanceTo(end) < 1e-8 && b.DistanceTo(start) < 1e-8;
        }
        var solved = SketchConstraintSolver.Solve(sector).Succeeded;
        await Assert.That(exact && perimeter.Count == 0 && solved).IsTrue();
    }

    private static bool HasRadii(SketchSolveRequest2d sketch, double inner, double outer)
    {
        var values = sketch.Circles.ToArray().Select(c => c.Radius).Order().ToArray();
        return values.Length == 2 && Math.Abs(values[0] - inner) <= 1e-8 && Math.Abs(values[1] - outer) <= 1e-8;
    }

    private static BrepFaceId Support(Brep body) => Enumerable.Range(0, body.Faces.Length)
        .Select(i => new BrepFaceId(i)).Single(id => !body.GetFace(id).Surface.IsPlanar());
}
