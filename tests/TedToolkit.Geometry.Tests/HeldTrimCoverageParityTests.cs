// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/face/p2.rs::a_trim_not_covered_before_its_end_moves_is_not_bounded_after.

namespace TedToolkit.Geometry.Tests;

internal sealed class HeldTrimCoverageParityTests
{
    private const double Zone = 1e-5;

    [Test]
    [Arguments(2e-3, 1e-3, false)]
    [Arguments(1e-3, 1e-7, false)]
    [Arguments(2e-3, .5, false)]
    [Arguments(0d, 1e-3, true)]
    [Arguments(1e-7, 1e-3, true)]
    [Arguments(1e-7, 1e-7, false)]
    public async Task Should_cover_only_an_edit_of_a_previously_covered_trim(double bow, double miss, bool raised)
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var face = body.GetFace(new(0));
        var use = body.GetLoop(face.Loops[0]).GetTrim(0);
        var id = use.Edge!.Value;
        var edge = body.GetEdge(id);
        var start = use.ParameterCurve.Evaluate(edge.Interval.Min);
        var end = use.ParameterCurve.Evaluate(edge.Interval.Max);
        var direction = end.OffsetFrom(start);
        direction = direction.Scale(1 / direction.Length);
        var inward = new Vector3d(-direction.Y, direction.X, 0).Scale(use.IsReversed ? -1 : 1);
        var middle = start.Along(end.OffsetFrom(start), .5).Along(inward, 2 * bow);
        var before = Guide(start);
        var after = Guide(start.Along(direction, miss));
        var covered = body.HeldTrimCoverageTolerance(face, id, Zone, before, after, CancellationToken.None);
        if (raised)
        {
            await Assert.That(covered).IsGreaterThanOrEqualTo(miss - 1e-12);
            await Assert.That(covered).IsLessThan(miss + 1e-6);
        }
        else
            await Assert.That(covered).IsEqualTo(Zone);

        BSplineCurve Guide(Point3d first) => new(2, [first, middle, end],
            [edge.Interval.Min, edge.Interval.Min, edge.Interval.Min, edge.Interval.Max, edge.Interval.Max, edge.Interval.Max]);
    }

    [Test]
    public async Task Should_limit_a_proved_raise_by_the_body_zone_and_observe_cancellation()
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var body = BrepPrimitives.CreatePlanarRectangle(plane, new(0, 0, 10, 10));
        var face = body.GetFace(new(0));
        var id = new BrepEdgeId(0);
        var before = new LineSegment3d(default, new(10, 0, 0));
        var after = new LineSegment3d(new(.001, 0, 0), new(10, 0, 0));
        var raised = body.HeldTrimCoverageTolerance(face, id, Zone, before, after, CancellationToken.None);
        await Assert.That(raised).IsGreaterThanOrEqualTo(.001);
        await Assert.That(raised).IsLessThan(.001001);
        var small = body.WithTolerance(1e-6);
        var limited = small.HeldTrimCoverageTolerance(face, id, Zone, before, after, CancellationToken.None);
        await Assert.That(limited).IsEqualTo(Zone);
        var cancelled = new CancellationToken(canceled: true);
        await Assert.That(() => body.HeldTrimCoverageTolerance(face, id, Zone, before, after, cancelled))
            .Throws<OperationCanceledException>();
    }
}
