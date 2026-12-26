using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PlanarProfileCubicRestrictionTests
{
    [Test]
    public async Task Should_prove_full_and_exact_subintervals_in_either_traversal()
    {
        var source = Cubic(new(0, 0), new(2, 4), new(4, -2), new(8, 2));
        var left = Cubic(new(0, 0), new(1, 2), new(2, 1.5), new(3.25, 1));
        var right = Cubic(new(3.25, 1), new(4.5, .5), new(6, 0), new(8, 2));
        var middle = Cubic(new(1.53125, 1.4375), new(2.59375, 1.5625), new(3.78125, .4375), new(5.34375, .5625));

        foreach (var piece in new[] { source, left, right, middle })
        {
            await Assert.That(PlanarProfileOperations.CubicContains(source, piece)).IsTrue();
            await Assert.That(PlanarProfileOperations.CubicContains(source, new ProfileBezierRecord([.. piece.Controls.Reverse()]))).IsTrue();
        }
        await Assert.That(PlanarProfileOperations.CubicContains(left, source)).IsFalse();
    }

    [Test]
    public async Task Should_propose_the_interior_split_root_even_when_both_span_ends_share_its_coordinate()
    {
        // x(t) = 3t(1-t)(1-2t) has simultaneous roots at both span ends and the first split.
        var source = Cubic(new(0, 0), new(1, .015625), new(-1, .03125), new(0, .046875));
        var piece = Cubic(new(0, .0234375), new(-.125, .02734375), new(-.25, .03125), new(-.28125, .03515625));
        await Assert.That(PlanarProfileOperations.CubicContains(source, piece)).IsTrue();
        await Assert.That(PlanarProfileOperations.CubicContains(source, new ProfileBezierRecord([.. piece.Controls.Reverse()]))).IsTrue();
    }

    [Test]
    public async Task Should_invert_the_faster_coordinate_at_a_turn_of_the_wider_axis()
    {
        // The first control of this restriction moves in Y at the top of the parabola in X.
        var source = Cubic(new(0, 0), new(100, 1), new(100, 2), new(0, 3));
        var piece = Cubic(new(75, 1.5), new(75, 1.75), new(68.75, 2), new(56.25, 2.25));
        await Assert.That(PlanarProfileOperations.CubicContains(source, piece)).IsTrue();
    }

    [Test]
    public async Task Should_use_the_hull_direction_when_the_restriction_tangent_vanishes()
    {
        var source = Cubic(new(0, 0), new(1, 1), new(0, 0), new(1, 1));
        var piece = Cubic(new(.5, .5), new(.5, .5), new(.5, .5), new(1, 1));
        await Assert.That(PlanarProfileOperations.CubicContains(source, piece)).IsTrue();

        // A constant source still has nonempty parameter intervals.
        var constant = Cubic(new(2, 3), new(2, 3), new(2, 3), new(2, 3));
        await Assert.That(PlanarProfileOperations.CubicContains(constant, constant)).IsTrue();
    }

    [Test]
    public async Task Should_require_every_control_and_cap_the_scale_dependent_tolerance()
    {
        var source = Cubic(new(1000000, 1000000), new(1000002, 1000004), new(1000004, 999998), new(1000008, 1000002));
        var piece = Cubic(new(1000000, 1000000), new(1000001, 1000002), new(1000002, 1000001.5), new(1000003.25, 1000001));
        var control = piece.Controls[1];
        var rounded = piece with { Controls = piece.Controls.SetItem(1, control with { X = Math.BitIncrement(control.X) }) };
        var changed = piece with { Controls = piece.Controls.SetItem(1, control with { X = control.X + 5e-9 }) };
        await Assert.That(PlanarProfileOperations.CubicContains(source, piece)).IsTrue();
        await Assert.That(PlanarProfileOperations.CubicContains(source, rounded)).IsTrue();
        await Assert.That(PlanarProfileOperations.CubicContains(source, changed)).IsFalse();
    }

    [Test]
    public async Task Should_refuse_other_segment_kinds_an_empty_restriction_and_unproved_controls()
    {
        var source = Cubic(new(0, 0), new(2, 4), new(4, -2), new(8, 2));
        var line = new ProfileLineRecord(new(0, 0), new(8, 2));
        var arc = new ProfileArcRecord(new(0, 0), 1, 0, Math.PI);
        var conic = new ProfileConicRecord(new(0, 0), new(2, 3), new(4, 0), .7);
        var quadratic = new ProfileBezierRecord([new(0, 0), new(2, 4), new(8, 2)]);
        var point = Cubic(new(3.25, 1), new(3.25, 1), new(3.25, 1), new(3.25, 1));
        var onlyEndpoints = Cubic(new(0, 0), new(1, 3), new(2, 1.5), new(3.25, 1));
        var outside = Cubic(new(-1, 0), new(1, 2), new(2, 1.5), new(3.25, 1));
        foreach (var nonCubic in new ProfileSegmentRecord[] { line, arc, conic, quadratic })
        {
            await Assert.That(PlanarProfileOperations.CubicContains(source, nonCubic)).IsFalse();
            await Assert.That(PlanarProfileOperations.CubicContains(nonCubic, source)).IsFalse();
        }
        await Assert.That(PlanarProfileOperations.CubicContains(source, point)).IsFalse();
        await Assert.That(PlanarProfileOperations.CubicContains(source, onlyEndpoints)).IsFalse();
        await Assert.That(PlanarProfileOperations.CubicContains(source, outside)).IsFalse();
    }

    [Test]
    public async Task Should_emit_split_roots_once_in_rising_order_and_keep_budget_exhaustion_distinct()
    {
        // Native #33570: tangent_edge.rs::a_bernstein_root_on_a_split_point_is_given_once.
        await CheckRoots([.375, -.25, .125], [.5, .75]);
        await CheckRoots([0, 1d / 6, -1d / 6, 0], [0, .5, 1]);
        await CheckRoots([.1875, -.3125, .1875], [.25, .75]);
        await CheckRoots([.25, -.25, .25], [.5]);
        await CheckRoots([1, .5, 2], []);

        List<double> unresolved = [];
        var work = 0;
        await Assert.That(PlanarProfileCubicRestriction.AppendBernsteinRoots([.375, -.25, .125], 0, 1, 48, ref work, unresolved)).IsFalse();
        await Assert.That(unresolved.SequenceEqual(new[] { 0d, 1d })).IsTrue();

        static async Task CheckRoots(double[] coefficients, double[] expected)
        {
            var budget = 128;
            List<double> roots = [];
            var isolated = PlanarProfileCubicRestriction.AppendBernsteinRoots(coefficients, 0, 1, 48, ref budget, roots);
            await Assert.That(isolated).IsTrue();
            await Assert.That(roots.SequenceEqual(expected)).IsTrue();
        }
    }

    private static ProfileBezierRecord Cubic(Coordinate2 a, Coordinate2 b, Coordinate2 c, Coordinate2 d) => new([a, b, c, d]);
}
