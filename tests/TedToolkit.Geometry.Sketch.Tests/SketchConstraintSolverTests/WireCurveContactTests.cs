// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts tangent_curve_solves_3d_lines_arcs_and_control_splines_to_2d_curves and
// tangent_endpoint_order_and_plane_line_endpoint_are_preserved in sketch/src/wire_solve_tests.rs.

using Kind = TedToolkit.Geometry.Sketch.WireConstraintKind;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class WireCurveContactTests
{
    [Test]
    public async Task Should_solve_a_free_line_arc_and_control_spline_against_two_planar_curves()
    {
        var planar = SketchConstraintSolver.Solve(new SketchSolveRequest2d([new(new(0, 0)), new(new(20, 0))])
        {
            Segments = [new(0, 1)],
            Circles = [new(0, 10)],
        });
        var result = SketchConstraintSolver.SolveWires(new([
            new(-5, 14, 3), new(8, 15, 5),
            new(11, .5, 2), new(15, .5, 7), new(20, .5, 2),
            new(4, 2, 3), new(9, 4, 5), new(14, 8, 9), new(18, 10, 14)])
        {
            Segments = [new(0, 1)],
            Arcs = [new(2, 3, 4)],
            Splines = [new([5, 6, 7, 8], 3)],
            References =
            [
                WireReference3d.FromPlanarCurve(planar, new(SketchCurveKind2d.Segment, 0), Frame3d.Identity),
                WireReference3d.FromPlanarCurve(planar, new(SketchCurveKind2d.Circle, 0), Frame3d.Identity),
            ],
            Constraints =
            [
                new(Kind.TangentSegmentToArc, 0, 1) { SecondIsReference = true },
                new(Kind.TangentArcToArc, 0, 1) { SecondIsReference = true, ArcEnd = WireEnd3d.Start },
                new(Kind.TangentSplineToSegment, 0, 0) { SecondIsReference = true, SegmentEnd = WireEnd3d.Start },
            ],
        });
        await Assert.That(result.Succeeded).IsTrue();
        var p = result.Points;
        await Assert.That(Math.Abs(p[0].Z)).IsLessThan(1e-6);
        await Assert.That(Math.Abs(p[1].Z)).IsLessThan(1e-6);
        var run = Delta(p[1], p[0]);
        var distance = Delta(p[0], default).Cross(run).Length / run.Length;
        await Assert.That(distance).IsEqualTo(10d).Within(1e-5);

        var source = result.Arcs.Single().Circle;
        var tangent = source.Frame.ZAxis.Cross(Delta(p[2], source.Center));
        var circleTangent = new Vector3d(-p[2].Y, p[2].X, 0);
        await Assert.That(Math.Abs(p[2].Z)).IsLessThan(1e-6);
        await Assert.That(double.Hypot(p[2].X, p[2].Y)).IsEqualTo(10d).Within(1e-5);
        await Assert.That(tangent.Cross(circleTangent).Length / (tangent.Length * circleTangent.Length)).IsLessThan(1e-6);
        foreach (var tip in new[] { p[5], p[6] })
        {
            await Assert.That(Math.Abs(tip.Y)).IsLessThan(1e-6);
            await Assert.That(Math.Abs(tip.Z)).IsLessThan(1e-6);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_a_selected_end_on_the_model_circle_and_align_the_near_leg(bool controlSpline)
    {
        Point3d[] sites = [new(6, 5, 4), new(5, 2, 2), new(2, 3, .4), new(2, 0, .3)];
        var result = SketchConstraintSolver.SolveWires(new(sites)
        {
            Segments = controlSpline ? [] : [new(2, 3)],
            Splines = controlSpline ? [new([0, 1, 2, 3], 3)] : [],
            References = [WireReference3d.FromCircle(new(Frame3d.Identity, 2))],
            Constraints = [new(controlSpline ? Kind.TangentSplineToArc : Kind.TangentSegmentEndToArc, 0, 0)
                { SecondIsReference = true, SegmentEnd = WireEnd3d.End }],
        });
        await Assert.That(result.Succeeded).IsTrue();
        var at = result.Points[3];
        var leg = Delta(result.Points[2], at);
        await Assert.That(Math.Abs(at.Z)).IsLessThan(1e-6);
        await Assert.That(double.Hypot(at.X, at.Y)).IsEqualTo(2d).Within(1e-6);
        await Assert.That(Math.Abs(leg.Z)).IsLessThan(1e-6);
        await Assert.That(Math.Abs(leg.Dot(Delta(at, default))) / leg.Length).IsLessThan(1e-6);
        await Assert.That(result.Points[0]).IsEqualTo(sites[0]);
    }

    [Test]
    public async Task Should_keep_the_explicit_arc_end_on_the_supporting_line_even_past_its_segment()
    {
        // The second endpoint is near the supporting line of a disjoint finite trim.
        var result = SketchConstraintSolver.SolveWires(new([new(1, 0, 0), new(0, 1, 0), new(-.9, .05, .15)])
        {
            Arcs = [new(0, 1, 2)],
            References = [WireReference3d.FromLine(new(-1, 5, 0), new(-1, 6, 0))],
            Constraints = [new(Kind.TangentArcToSegment, 0, 0) { SecondIsReference = true, ArcEnd = WireEnd3d.End }],
        });
        await Assert.That(result.Succeeded).IsTrue();
        var end = result.Points[2];
        var circle = result.Arcs.Single().Circle;
        var tangent = circle.Frame.ZAxis.Cross(Delta(end, circle.Center));
        await Assert.That(end.X).IsEqualTo(-1d).Within(1e-6);
        await Assert.That(Math.Abs(end.Z)).IsLessThan(1e-6);
        await Assert.That(Math.Abs(tangent.Y) / tangent.Length).IsEqualTo(1d).Within(1e-6);
    }

    [Test]
    public async Task Should_move_both_arc_charts_and_match_tangent_lines_in_either_direction()
    {
        Point3d[] initial = [new(6, 0, .2), new(4, 2, .2), new(2, 0, .2), new(-2, 0, 0), new(0, -2, 0), new(2, 0, 0)];
        var result = SketchConstraintSolver.SolveWires(new(initial)
        {
            Arcs = [new(0, 1, 2), new(3, 4, 5)],
            Constraints = [new(Kind.TangentArcToArc, 0, 1) { ArcEnd = WireEnd3d.End }],
        });
        await Assert.That(result.Succeeded).IsTrue();
        var first = result.Arcs[0].Circle;
        var second = result.Arcs[1].Circle;
        var at = result.Points[2];
        var radius = Delta(at, second.Center);
        var a = first.Frame.ZAxis.Cross(Delta(at, first.Center));
        var b = second.Frame.ZAxis.Cross(radius);
        await Assert.That(radius.Length).IsEqualTo(second.Radius).Within(1e-6);
        await Assert.That(Math.Abs(radius.Dot(second.Frame.ZAxis))).IsLessThan(1e-6);
        await Assert.That(a.Cross(b).Length / (a.Length * b.Length)).IsLessThan(1e-6);
        await Assert.That(result.Points.Take(3).SequenceEqual(initial.Take(3))).IsFalse();
        await Assert.That(result.Points.Skip(3).SequenceEqual(initial.Skip(3))).IsFalse();
    }

    [Test]
    [Arguments(WireEnd3d.Start)]
    [Arguments(WireEnd3d.End)]
    public async Task Should_bind_the_selected_line_tip_first_for_a_plane(WireEnd3d end)
    {
        var result = SketchConstraintSolver.SolveWires(new([new(0, 0, 4), new(10, 0, 9)])
        {
            Segments = [new(0, 1)],
            Constraints = [new(Kind.TangentSegmentEndToPlane, 0) { SegmentEnd = end, Plane = new(default, new(0, 0, 1)) }],
        });
        await Assert.That(result.Succeeded).IsTrue();
        await Assert.That(Math.Abs(result.Points[0].Z)).IsLessThan(1e-6);
        await Assert.That(Math.Abs(result.Points[1].Z)).IsLessThan(1e-6);
    }

    [Test]
    public async Task Should_refuse_self_contact_invalid_tips_fit_splines_and_unsupported_reference_roles()
    {
        await Assert.That(() => Solve(new(Kind.TangentArcToArc, 0, 0))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => Solve(new(Kind.TangentArcToSegment, 0, 0) { ArcEnd = (WireEnd3d)3 }))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => Solve(new(Kind.TangentSplineToSegment, 0, 0))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => Solve(new(Kind.TangentSegmentEndToArc, 0, 0) { SegmentEnd = (WireEnd3d)2 }))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => Solve(new(Kind.TangentSegmentToArc, 0, 0) { FirstIsReference = true }))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => Solve(new(Kind.TangentSegmentToArc, 0, 0) { SecondIsReference = true }))
            .Throws<ArgumentOutOfRangeException>();

        static WireSolveResult3d Solve(WireConstraint3d relation) =>
            SketchConstraintSolver.SolveWires(new([new(1, 0, 0), new(0, 1, 0), new(-1, 0, 0), new(2, 1, 1)])
            {
                Segments = [new(2, 3)],
                Arcs = [new(0, 1, 2)],
                Splines = [new([0, 1, 2])],
                References = [WireReference3d.FromLine(default, new(1, 0, 0))],
                Constraints = [relation],
            });
    }

    private static Vector3d Delta(Point3d a, Point3d b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
}
