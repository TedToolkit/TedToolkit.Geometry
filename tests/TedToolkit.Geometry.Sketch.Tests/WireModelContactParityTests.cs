// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Combines wire_solve.rs::tangent_relation with the included endpoints in wire_solve_tests.rs
// and the model rim in sketch_3d_frame_tests.rs::tangent_3d_to_2d_curves_model_edges_and_planar_faces.

using Kind = TedToolkit.Geometry.Sketch.WireConstraintKind;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class WireModelContactParityTests
{
    private static readonly WireConstraint3d Tangent = new(Kind.TangentSegmentToArc, 0, 1) { SecondIsReference = true };

    [Test]
    [Arguments(false, WireEnd3d.Start)]
    [Arguments(true, WireEnd3d.Start)]
    [Arguments(false, WireEnd3d.End)]
    [Arguments(true, WireEnd3d.End)]
    public async Task Should_select_the_authored_trim_contact_before_solving_and_rebind_it_after_resize(bool reverse, WireEnd3d tip)
    {
        // Neither line tip lies on the circle yet. These trim points are independent of the
        // support samples at zero, 120 and 240 degrees.
        var sign = tip == WireEnd3d.Start ? 1 : -1;
        Point3d[] initial = [new(3, sign * 10.4, .2), new(0, sign * 9.5, .15)];
        WireReference3d[] references = [WireReference3d.FromEdgeEndpoint(1, tip), Rim(10)];
        var join = reverse ? new WireConstraint3d(Kind.Coincident, 0, 1) { FirstIsReference = true }
            : new WireConstraint3d(Kind.Coincident, 1, 0) { SecondIsReference = true };
        var tangent = Select(initial, references, [join]);
        await Assert.That(tangent).IsEqualTo(Tangent with { Kind = Kind.TangentSegmentEndToArc, SegmentEnd = WireEnd3d.End });

        var first = Rebuild(initial);
        await Check(first, 10);
        references[1] = Rim(12);
        var next = Rebuild(first.Points.ToArray());
        await Check(next, 12);

        WireSolveResult3d Rebuild(Point3d[] points) => SketchConstraintSolver.SolveWires(new(points)
        {
            Segments = [new(0, 1)],
            References = references,
            Constraints = [join, tangent],
        });

        async Task Check(WireSolveResult3d solve, double radius)
        {
            await Assert.That(solve.Succeeded).IsTrue();
            await Assert.That(solve.Points.Length).IsEqualTo(2);
            await Assert.That(solve.Points[1]).IsEqualTo(new Point3d(0, sign * radius, 0));
            await Assert.That(Math.Abs(solve.Points[0].Y - sign * radius)).IsLessThan(1e-6);
            await Assert.That(Math.Abs(solve.Points[0].Z)).IsLessThan(1e-6);
            await Assert.That(Math.Abs(solve.Points[0].X)).IsGreaterThan(1e-3);
        }
    }

    [Test]
    public async Task Should_match_the_target_slot_instead_of_identical_edges_or_independent_fixed_points()
    {
        Point3d[] initial = [new(3, 7, 1), new(0, 8, 1)];
        WireReference3d[] refs =
        [
            WireReference3d.FromEdgeEndpoint(1, WireEnd3d.Start), Rim(10), Rim(10),
            WireReference3d.FromEdgeEndpoint(2, WireEnd3d.Start), WireReference3d.FromPoint(new(0, 10, 0)),
        ];
        var other = new WireConstraint3d(Kind.Coincident, 1, 3) { SecondIsReference = true };
        await Assert.That(Select(initial, refs, [other])).IsEqualTo(Tangent);
        await Assert.That(Select(initial, refs, [other with { Second = 4 }])).IsEqualTo(Tangent);
        var own = other with { Second = 0 };
        var attached = Select(initial, refs, [other, own]);
        await Assert.That(attached.Kind).IsEqualTo(Kind.TangentSegmentEndToArc);
        await Assert.That(attached.SegmentEnd).IsEqualTo(WireEnd3d.End);
        await Assert.That(Select(initial, refs, [own with { First = 0 }, own])).IsEqualTo(Tangent);
        var both = Select([new(-10, 0, 0), initial[1]], refs, [own]);
        await Assert.That(both).IsEqualTo(Tangent);
        var explicitStart = Select(initial, refs, [own], WireEnd3d.Start);
        await Assert.That(explicitStart).IsEqualTo(attached with { SegmentEnd = WireEnd3d.Start });
    }

    [Test]
    public async Task Should_refuse_an_invalid_edge_slot_and_report_missing_trim_data_at_the_affected_constraint()
    {
        await Assert.That(() => WireReference3d.FromEdgeEndpoint(-1, WireEnd3d.Start))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => WireReference3d.FromEdgeEndpoint(1, (WireEnd3d)2))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => Bind(WireReference3d.FromPoint(new(1, 0, 0))))
            .Throws<ArgumentOutOfRangeException>();
        foreach (var source in new[] { WireReference3d.Unresolved(WireReferenceKind.Circle),
            WireReference3d.FromCircle(new(Frame3d.Identity, 10)), Rim(10, WireSpace3d.World) })
        {
            var result = Bind(source);
            await Assert.That(result.Succeeded).IsFalse();
            await Assert.That(result.FailingConstraints.Single()).IsEqualTo(0);
            await Assert.That(result.Points[0]).IsEqualTo(new Point3d(5, 6, 7));
        }

        static WireSolveResult3d Bind(WireReference3d source) => SketchConstraintSolver.SolveWires(new([new(5, 6, 7)])
        {
            References = [WireReference3d.FromEdgeEndpoint(1, WireEnd3d.Start), source],
            Constraints = [new(Kind.Coincident, 0, 0) { SecondIsReference = true }],
        });
    }

    [Test]
    [Arguments(false, WireEnd3d.Start)]
    [Arguments(true, WireEnd3d.Start)]
    [Arguments(false, WireEnd3d.End)]
    [Arguments(true, WireEnd3d.End)]
    public async Task Should_join_an_included_line_at_its_authored_tip_before_the_arc_moves(bool reverse, WireEnd3d tip)
    {
        Point3d[] initial = [new(0, -1, 0), new(.7, -.7, 0), new(1.02, .01, 0)];
        var contact = new Point3d(1, 0, 0);
        var far = new Point3d(1, 3, 0);
        var line = tip == WireEnd3d.Start ? WireReference3d.FromLine(contact, far) : WireReference3d.FromLine(far, contact);
        WireReference3d[] references = [line, WireReference3d.FromEdgeEndpoint(0, tip), WireReference3d.FromLine(contact, far)];
        var join = reverse ? new WireConstraint3d(Kind.Coincident, 1, 2) { FirstIsReference = true }
            : new WireConstraint3d(Kind.Coincident, 2, 1) { SecondIsReference = true };
        var relation = new WireConstraint3d(Kind.TangentArcToSegment, 0, 0) { SecondIsReference = true };
        var selected = Resolve();
        await Assert.That(selected).IsEqualTo(new WireConstraint3d(Kind.Tangent, 0, 0)
            { FirstIsReference = true, SegmentEnd = tip, ArcEnd = WireEnd3d.End });
        var result = SketchConstraintSolver.SolveWires(new(initial)
        {
            Arcs = [new(0, 1, 2)],
            References = references,
            Constraints = [join, selected],
        });
        await Assert.That(result.Succeeded).IsTrue();
        await Assert.That(result.Points[2]).IsEqualTo(contact);

        // The two included lines share an endpoint, but only one is joined by slot.
        references[1] = WireReference3d.FromEdgeEndpoint(2, WireEnd3d.Start);
        await Assert.That(Resolve().Kind).IsEqualTo(Kind.TangentArcToSegment);

        WireConstraint3d Resolve() => SketchConstraintSolver.ResolveWireTangent(new(initial)
        {
            Arcs = [new(0, 1, 2)],
            References = references,
            Constraints = [join],
        }, relation);
    }

    private static WireReference3d Rim(double radius, WireSpace3d space = WireSpace3d.Component) =>
        WireReference3d.FromCircularEdge(new(Frame3d.Identity, radius), new(0, radius, 0), new(0, -radius, 0), space);

    private static WireConstraint3d Select(Point3d[] points, WireReference3d[] references,
        WireConstraint3d[] constraints, WireEnd3d? tip = null) =>
        SketchConstraintSolver.ResolveWireTangent(new(points)
        {
            Segments = [new(0, 1)],
            References = references,
            Constraints = constraints,
        }, Tangent, tip);
}
