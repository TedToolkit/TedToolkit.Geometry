// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// crates/sketch/src/wire_solve_tests.rs::perpendicular_to_plane_lifts_even_from_in_plane_start_and_tangent_plane_works.

using Kind = TedToolkit.Geometry.Sketch.WireConstraintKind;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class WirePlaneContactTests
{
    private static Vector3d Delta(Point3d a, Point3d b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);

    private static readonly Plane3d Ground = new(default, new(0, 0, 1));

    [Test]
    public async Task Should_lift_an_in_plane_segment_onto_the_normal_through_the_fixed_start()
    {
        var result = SketchConstraintSolver.SolveWires(new([new(2, 3, 0), new(12, 3, 0)])
        {
            Segments = [new(0, 1)],
            Constraints = [new(Kind.Fix, 0) { Position = new(2, 3, 0) }, new(Kind.PerpendicularToPlane, 0) { Plane = Ground }],
        });
        await Assert.That(result.Succeeded).IsTrue();
        await Assert.That(result.Points[1].X).IsEqualTo(2d).Within(1e-6);
        await Assert.That(result.Points[1].Y).IsEqualTo(3d).Within(1e-6);
        await Assert.That(Math.Abs(result.Points[1].Z)).IsGreaterThan(1d);
        await Assert.That(result.DegreesOfFreedom).IsEqualTo(1);
    }

    [Test]
    [Arguments(WireEnd3d.Start)]
    [Arguments(WireEnd3d.End)]
    public async Task Should_place_the_selected_arc_tip_and_tangent_on_the_plane(WireEnd3d end)
    {
        var result = SketchConstraintSolver.SolveWires(new([new(0, 0, 4), new(5, 0, 9), new(10, 0, 4)])
        {
            Arcs = [new(0, 1, 2)],
            Constraints = [new(Kind.TangentArcToPlane, 0) { ArcEnd = end, Plane = Ground }],
        });
        await Assert.That(result.Succeeded).IsTrue();
        var arc = result.Arcs.Single();
        var at = result.Points[end == WireEnd3d.Start ? 0 : 2];
        var radius = Delta(at, arc.Circle.Center);
        var tangent = Delta(result.Points[1], result.Points[0]).Cross(Delta(result.Points[2], result.Points[0])).Cross(radius);
        await Assert.That(Math.Abs(at.Z)).IsLessThan(1e-6);
        await Assert.That(Math.Abs(tangent.Z) / tangent.Length).IsLessThan(1e-6);
    }

    [Test]
    [Arguments(WireEnd3d.Start)]
    [Arguments(WireEnd3d.End)]
    public async Task Should_align_only_the_selected_control_leg(WireEnd3d end)
    {
        Point3d[] original = [new(0, 0, 2), new(4, 0, 6), new(8, 2, 9), new(12, 4, 12)];
        var result = SketchConstraintSolver.SolveWires(new(original)
        {
            Splines = [new([0, 1, 2, 3], 3)],
            Constraints = [new(Kind.TangentSplineToPlane, 0) { SegmentEnd = end, Plane = Ground }],
        });
        await Assert.That(result.Succeeded).IsTrue();
        for (var i = 0; i < original.Length; i++)
        {
            if ((i < 2) == (end == WireEnd3d.Start))
                await Assert.That(Math.Abs(result.Points[i].Z)).IsLessThan(1e-6);
            else
                await Assert.That(result.Points[i]).IsEqualTo(original[i]);
        }
    }

    [Test]
    public async Task Should_keep_both_points_on_the_resolved_model_plane()
    {
        var result = SketchConstraintSolver.SolveWires(new([new(0, 0, 3), new(5, 0, -1)])
        {
            Segments = [new(0, 1)],
            References = [WireReference3d.FromModelPlane(new(new(0, 0, 2), new(0, 0, 1)))],
            Constraints = [new(Kind.TangentSegmentToPlane, 0) { PlaneReference = 0 }],
        });
        await Assert.That(result.Succeeded).IsTrue();
        await Assert.That(result.Points[0].Z).IsEqualTo(2d).Within(1e-6);
        await Assert.That(result.Points[1].Z).IsEqualTo(2d).Within(1e-6);
    }

    [Test]
    public async Task Should_reject_a_fit_spline_as_a_control_leg()
    {
        await Assert.That(() => SketchConstraintSolver.SolveWires(new([default, new(1, 1, 0), new(2, 0, 0)])
        {
            Splines = [new([0, 1, 2])],
            Constraints = [new(Kind.TangentSplineToPlane, 0) { Plane = Ground }],
        })).Throws<ArgumentOutOfRangeException>();
    }
}
