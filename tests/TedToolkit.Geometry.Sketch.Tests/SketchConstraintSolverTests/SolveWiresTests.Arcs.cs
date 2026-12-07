using Kind = TedToolkit.Geometry.Sketch.WireConstraintKind;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed partial class SolveWiresTests
{
    /// <summary>Solves the radius of a semicircle with fixed endpoints and returns exact arc geometry through the fitted points.</summary>
    [Test]
    public async Task Should_resize_a_spatial_arc_through_fixed_endpoints()
    {
        var native = Read("radius-through-fixed-ends");
        Point3d[] points = [new(-5, 0, 0), new(0, 5, 0), new(5, 0, 0)];
        var result = SolveArcs(points, [new(0, 1, 2)], [],
            Fix(0, points[0]), Fix(2, points[2]), new(Kind.ArcRadius, 0) { Value = 8 });
        var arc = result.Arcs.Single();

        await MatchReport(result, native);
        await MatchDimensions(result, native);
        await Assert.That(arc.Circle.Radius).IsEqualTo(native.Arcs.Single().Radius).Within(1e-7);
        await Assert.That(result.Points[0]).IsEqualTo(points[0]);
        await Assert.That(result.Points[2]).IsEqualTo(points[2]);
        await Assert.That(result.Points[1]).IsNotEqualTo(points[1]);
        await MatchPoint(arc.Circle.Evaluate(arc.StartAngleRadians), native.Points[0]);
        await MatchPoint(arc.Circle.Evaluate(arc.EndAngleRadians), native.Points[2]);
        var through = arc.ClosestPointTo(result.Points[1]);
        await Assert.That(through.Distance).IsLessThan(1e-8);
        await Assert.That(through.AngleRadians).IsGreaterThan(arc.StartAngleRadians);
        await Assert.That(through.AngleRadians).IsLessThan(arc.EndAngleRadians);
    }

    /// <summary>Moves both semicircles off their minimum radius while the second radius remains a reference dimension.</summary>
    [Test]
    public async Task Should_propagate_a_driving_radius_over_equal_arcs()
    {
        var native = Read("a-driving-radius-moves-two-semicircles");
        Point3d[] points = [new(0, 0, 0), new(3, 3, 0), new(6, 0, 0), new(0, 20, 0), new(3, 23, 0), new(6, 20, 0)];
        var result = SolveArcs(points, [new(0, 1, 2), new(3, 4, 5)], [],
            Fix(0, points[0]), Fix(2, points[2]), Fix(3, points[3]), Fix(5, points[5]),
            new(Kind.ArcRadius, 0) { Value = 5 }, new(Kind.EqualRadius, 0, 1), new(Kind.ArcRadius, 1) { IsDriven = true });

        await MatchReport(result, native);
        await MatchDimensions(result, native);
        for (var index = 0; index < result.Arcs.Length; index++)
            await Assert.That(result.Arcs[index].Circle.Radius).IsEqualTo(native.Arcs[index].Radius).Within(1e-7);
    }

    /// <summary>Accumulates derivatives across all eighteen coordinates of two independently moving arcs.</summary>
    [Test]
    public async Task Should_move_both_arcs_when_all_six_fit_points_are_free()
    {
        var native = Read("equal-radius-with-six-free-points");
        Point3d[] points = [new(0, 0, 0), new(3, 3, 0), new(6, 0, 0), new(0, 20, 2), new(5, 20, 7), new(10, 20, 2)];
        var result = SolveArcs(points, [new(0, 1, 2), new(3, 4, 5)], [], new WireConstraint3d(Kind.EqualRadius, 0, 1));

        await MatchReport(result, native);
        await Assert.That(result.Arcs[0].Circle.Radius).IsEqualTo(result.Arcs[1].Circle.Radius).Within(1e-7);
        await Assert.That(result.Arcs[0].Circle.Radius).IsGreaterThan(3.1);
        await Assert.That(result.Arcs[1].Circle.Radius).IsLessThan(4.9);
    }

    /// <summary>Constrains the outgoing tangent at the selected ends and rejects the reversed continuation direction.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_join_an_arc_and_segment_in_the_outgoing_tangent_direction(bool atArcStart)
    {
        var native = Read(atArcStart ? "line-end-leaves-arc-start" : "folded-line-leaves-arc-end");
        var h = 10 / Math.Sqrt(2);
        Point3d[] points = atArcStart
            ? [new(10, 0, 0), new(h, 0, h), new(0, 0, 10), new(11, .5, -8), new(10, 0, 0)]
            : [new(10, 0, 0), new(h, h, 0), new(0, 10, 0), new(0, 10, 0), new(8, 10.5, 0)];
        var result = SolveArcs(points, [new(0, 1, 2)], [new(3, 4)], Fix(0, points[0]), Fix(1, points[1]), Fix(2, points[2]),
            new(Kind.Tangent, 0, 0)
            {
                SegmentEnd = atArcStart ? WireEnd3d.End : WireEnd3d.Start,
                ArcEnd = atArcStart ? WireEnd3d.Start : WireEnd3d.End,
            });

        await MatchReport(result, native);
        await MatchFixedArc(result.Arcs.Single(), native.Arcs.Single());
        var contact = result.Points[atArcStart ? 4 : 3];
        var far = result.Points[atArcStart ? 3 : 4];
        await MatchPoint(contact, native.Points[atArcStart ? 4 : 3]);
        await Assert.That(far.Y - contact.Y).IsEqualTo(0).Within(1e-8);
        if (atArcStart)
        {
            await Assert.That(far.X - contact.X).IsEqualTo(0).Within(1e-8);
            await Assert.That(far.Z - contact.Z).IsLessThan(0);
        }
        else
        {
            await Assert.That(far.Z - contact.Z).IsEqualTo(0).Within(1e-8);
            await Assert.That(far.X - contact.X).IsLessThan(0);
        }
    }

    /// <summary>Uses the whole supporting circle and differentiates its fit points when the constrained point is fixed.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_constrain_a_spatial_point_to_an_arc_circle(bool moveArc)
    {
        var native = Read(moveArc ? "moving-arc-circle-through-fixed-point" : "point-on-circle-outside-arc-sweep");
        var h = 10 / Math.Sqrt(2);
        Point3d[] points = [new(10, 0, 0), new(h, h, 0), new(0, 10, 0), new(-12, 0, 3)];
        var result = moveArc
            ? SolveArcs(points, [new(0, 1, 2)], [], Fix(3, points[3]), new(Kind.PointOnArc, 3, 0))
            : SolveArcs(points, [new(0, 1, 2)], [], Fix(0, points[0]), Fix(1, points[1]), Fix(2, points[2]), new(Kind.PointOnArc, 3, 0));
        var arc = result.Arcs.Single();
        var point = result.Points[3];
        var radial = arc.Circle.Frame.DropToPlane(point);

        await MatchReport(result, native);
        await Assert.That(point.GetSignedProjection(arc.Circle.Center, arc.Circle.Frame.ZAxis)).IsEqualTo(0).Within(1e-7);
        await Assert.That(double.Hypot(radial.X, radial.Y)).IsEqualTo(arc.Circle.Radius).Within(1e-7);
        if (moveArc)
        {
            await Assert.That(point).IsEqualTo(points[3]);
            await Assert.That(result.Points.Take(3).SequenceEqual(points.Take(3))).IsFalse();
        }
        else
        {
            await MatchPoints(result, native);
            await MatchFixedArc(arc, native.Arcs.Single());
            await Assert.That(arc.ClosestPointTo(point).Distance).IsGreaterThan(1);
        }
    }

    /// <summary>Restores an arc pulled collinear and keeps the position of an independent solved line.</summary>
    [Test]
    public async Task Should_rollback_a_collapsed_arc_and_commit_independent_wire_motion()
    {
        var native = Read("collapsed-arc-keeps-independent-wire");
        Point3d[] points = [new(0, 0, 0), new(5, 5, 0), new(10, 0, 0), new(0, 0, 0), new(10, 0, 0), new(20, 0, 0), new(21, 1, 30)];
        var result = SolveArcs(points, [new(0, 1, 2)], [new(3, 4), new(5, 6)], Fix(3, points[3]), Fix(4, points[4]),
            new(Kind.Coincident, 0, 3), new(Kind.Coincident, 2, 4), new(Kind.PointOnLine, 1, 0),
            new(Kind.AlongAxis, 1) { Axis = WireAxis3d.Z });

        // The native rank count includes the two point-on-line rows it solved before the arc failed to rebuild.
        await MatchReport(result, native, expectedFreedom: native.Dof + 2);
        await MatchPoints(result, native);
        await MatchFixedArc(result.Arcs.Single(), native.Arcs.Single());
    }

    private static WireSolveResult3d SolveArcs(Point3d[] points, WireArc3d[] arcs, WireSegment3d[] segments,
        params WireConstraint3d[] constraints) =>
        SketchConstraintSolver.SolveWires(new(points) { Arcs = arcs, Segments = segments, Constraints = constraints });

    private static async Task MatchFixedArc(CircularArc3d arc, NativeArc native)
    {
        var normal = arc.Circle.Frame.ZAxis;
        await MatchPoint(arc.Circle.Center, native.Center);
        await MatchPoint(new(normal.X, normal.Y, normal.Z), native.Normal);
        await Assert.That(arc.Circle.Radius).IsEqualTo(native.Radius).Within(1e-8);
        await Assert.That(arc.EndAngleRadians - arc.StartAngleRadians).IsEqualTo(native.Sweep).Within(1e-8);
    }
}
