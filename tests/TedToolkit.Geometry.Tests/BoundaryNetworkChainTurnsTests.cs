// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests;

internal sealed class BoundaryNetworkChainTurnsTests
{
    /// <summary>Replays the native half-circle stations within a single supplied piece.</summary>
    [Test]
    public async Task Should_keep_the_rational_knot_station_with_no_authored_turn()
    {
        // SolidCore nurbs/network/sources.rs::a_half_circle_has_a_joint_at_its_quarter.
        var w = Math.Sqrt(.5);
        var half = new BSplineCurve(2, [new(1, 0, 0), new(1, 1, 0), new(0, 1, 0), new(-1, 1, 0), new(-1, 0, 0)],
            [0, 0, 0, .5, .5, 1, 1, 1], [1, w, 1, w, 1]);

        var chain = BoundaryNetworkCurve.FromChain([new(half, new(0, 1))]);

        await Assert.That(chain.JointParameters.Length).IsEqualTo(1);
        await Assert.That(chain.JointParameters[0]).IsEqualTo(.5).Within(1e-9);
        await CheckPoint(chain.Spline.Evaluate(.25), new(w, w, 0));
        await CheckPoint(chain.Spline.Evaluate(.75), new(-w, w, 0));
        await Assert.That(chain.SharpestJoint.HasValue).IsFalse();
    }

    /// <summary>Replays native unequal lengths, the modeled elbow, and its turn.</summary>
    [Test]
    public async Task Should_report_a_turn_between_two_authored_pieces()
    {
        // SolidCore nurbs/network/sources.rs::a_chain_of_two_lines_runs_by_length.
        var chain = BoundaryNetworkCurve.FromChain([Line(default, new(10, 0, 0)), Line(new(10, 0, 0), new(10, 5, 0))]);

        await Assert.That(chain.JointParameters.Length).IsEqualTo(1);
        await Assert.That(chain.JointParameters[0]).IsEqualTo(10d / 15).Within(1e-12);
        await CheckPoint(chain.Spline.Evaluate(.5), new(7.5, 0, 0));
        await CheckPoint(chain.Spline.Evaluate(.8), new(10, 2, 0));
        await CheckPoint(chain.Spline.Evaluate(1), new(10, 5, 0));
        await Assert.That(chain.SharpestJoint.HasValue).IsTrue();
        var turn = chain.SharpestJoint.GetValueOrDefault();
        await CheckPoint(turn.Point, new(10, 0, 0));
        await Assert.That(turn.TurnRadians).IsEqualTo(Math.PI / 2).Within(1e-12);
    }

    /// <summary>Checks that a reversed spline's internal corner can be sharper than the reported authored transition.</summary>
    [Test]
    public async Task Should_report_the_authored_transition_after_a_sharper_internal_corner()
    {
        var elbow = new BSplineCurve(1, [default, new(1, 0, 0), new(1, 1, 0)], [0, 0, .5, 1, 1]);
        var chain = BoundaryNetworkCurve.FromChain([new(elbow, new(0, 1), true), Line(default, new(-1, -1, 0))]);

        var total = 2 + Math.Sqrt(2);
        await Assert.That(chain.JointParameters.Length).IsEqualTo(2);
        await Assert.That(chain.JointParameters[0]).IsEqualTo(1 / total).Within(1e-12);
        await Assert.That(chain.JointParameters[1]).IsEqualTo(2 / total).Within(1e-12);
        await CheckPoint(chain.Spline.Evaluate(chain.JointParameters[0]), new(1, 0, 0));
        await Assert.That(chain.SharpestJoint.HasValue).IsTrue();
        var turn = chain.SharpestJoint.GetValueOrDefault();
        await CheckPoint(turn.Point, default);
        await Assert.That(turn.TurnRadians).IsEqualTo(Math.PI / 4).Within(1e-12);
    }

    /// <summary>Checks that a reversed piece clipped to an interior knot enters along its retained span.</summary>
    [Test]
    public async Task Should_take_the_turn_on_the_retained_side_of_a_reversed_interval()
    {
        // SolidCore nurbs/network/sources.rs::a_piece_takes_its_tangent_on_its_own_side_of_a_knot.
        var elbow = new BSplineCurve(1, [default, new(1, 0, 0), new(1, 1, 0)], [0, 0, .5, 1, 1]);
        var chain = BoundaryNetworkCurve.FromChain([Line(new(2, -1, 0), new(1, 0, 0)), new(elbow, new(0, .5), true)]);

        await Assert.That(chain.JointParameters.Length).IsEqualTo(1);
        await Assert.That(chain.JointParameters[0]).IsEqualTo(Math.Sqrt(2) / (Math.Sqrt(2) + 1)).Within(1e-12);
        await Assert.That(chain.SharpestJoint.HasValue).IsTrue();
        var turn = chain.SharpestJoint.GetValueOrDefault();
        await CheckPoint(turn.Point, new(1, 0, 0));
        await Assert.That(turn.TurnRadians).IsEqualTo(Math.PI / 4).Within(1e-12);
        await CheckPoint(chain.Spline.Evaluate(1), default);
    }

    /// <summary>Checks the first authored turn on a tie and the sketch gap refusal.</summary>
    [Test]
    public async Task Should_pick_the_first_equal_turn_and_refuse_disconnected_pieces()
    {
        var first = Line(default, new(1, 0, 0));
        var second = Line(new(1, 0, 0), new(1, 1, 0));
        var chain = BoundaryNetworkCurve.FromChain([first, second, Line(new(1, 1, 0), new(2, 1, 0))]);

        await Assert.That(chain.SharpestJoint.HasValue).IsTrue();
        var turn = chain.SharpestJoint.GetValueOrDefault();
        await CheckPoint(turn.Point, new(1, 0, 0));
        await Assert.That(turn.TurnRadians).IsEqualTo(Math.PI / 2).Within(1e-12);
        await Assert.That(() => BoundaryNetworkCurve.FromChain([first, Line(new(1, 1e-3, 0), new(1, 1, 0))]))
            .Throws<ArgumentException>();
    }

    private static SurfaceBoundaryEdge Line(Point3d start, Point3d end) => new(new LineSegment3d(start, end), new(0, 1));

    private static async Task CheckPoint(Point3d actual, Point3d expected)
    {
        await Assert.That(actual.TryGetDistance(expected, out var distance)).IsTrue();
        await Assert.That(distance.Value).IsLessThan(1e-12);
    }
}
