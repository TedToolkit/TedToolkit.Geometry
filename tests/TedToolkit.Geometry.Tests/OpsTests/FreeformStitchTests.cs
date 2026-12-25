// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Curved variants of solidcore-ops/tests/stitch.rs (#17295) exercise the surviving
// interval and relative orientation in topology/brep/p7.rs::glue_edges_general_searching.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class FreeformStitchTests
{
    [Test]
    [Arguments(0d, false, false)]
    [Arguments(0d, false, true)]
    [Arguments(0d, true, false)]
    [Arguments(0d, true, true)]
    [Arguments(.019, false, false)]
    [Arguments(.019, false, true)]
    [Arguments(.019, true, false)]
    [Arguments(.019, true, true)]
    public async Task Should_transfer_the_curved_side_to_the_surviving_interval(double gap, bool reverse, bool swap)
    {
        var left = Sheet(0, 2);
        var right = Sheet(2 + gap, 10, reverse);
        BrepRecord[] sheets = swap ? [right, left] : [left, right];
        var gathered = BrepOperations.Gather(sheets);
        var before = JsonSerializer.Serialize(gathered);
        var sewn = BrepOperations.Sew(sheets, .02);
        var (body, id) = await CheckJoin(sewn, 7, 6);

        var seam = body.GetEdge(id);
        var original = BrepConverter.ToKernel(sheets[0]).GetEdge(new(swap ? 3 : 1));
        await Assert.That(seam.Interval).IsEqualTo(original.Interval);
        var kept = (BSplineCurve)seam.Curve;
        var source = (BSplineCurve)original.Curve;
        await Assert.That(kept.ControlPoints.SequenceEqual(source.ControlPoints)).IsTrue();
        await Assert.That(kept.Knots.SequenceEqual(source.Knots)).IsTrue();
        await Assert.That(kept.Weights.SequenceEqual(source.Weights)).IsTrue();
        if (gap > 0)
        {
            // The two curves differ by a constant translation orthogonal to every tangent.
            var radius = 2 * ((2 + gap) - 2);
            await Assert.That(seam.Tolerance).IsEqualTo(radius).Within(1e-12);
            await Assert.That(body.Tolerance).IsEqualTo(radius * 1.01 / 1000).Within(1e-15);
        }

        var tracked = BrepOperations.StitchWithHistory(gathered, .02);
        await Assert.That(JsonSerializer.Serialize(tracked.Sewn.Body)).IsEqualTo(JsonSerializer.Serialize(sewn.Body));
        var origins = tracked.History.Edges[id.Index].Origins;
        await Assert.That(origins.Length).IsEqualTo(2);
        await Assert.That(origins.Contains(new BrepHistoryEdgeOrigin.Edge(0, swap ? 3 : 1))).IsTrue();
        await Assert.That(origins.Contains(new BrepHistoryEdgeOrigin.Edge(0, swap ? 5 : 7))).IsTrue();
        await Assert.That(JsonSerializer.Serialize(gathered)).IsEqualTo(before);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_both_windows_when_a_short_quadratic_splits_the_long_one(bool swap)
    {
        var left = Sheet(0, 2);
        var right = Sheet(2, 10, half: true);
        BrepRecord[] sheets = swap ? [right, left] : [left, right];
        var sewn = BrepOperations.Stitch(BrepOperations.Gather(sheets), .02);
        var (body, id) = await CheckJoin(sewn, 8, 7);
        await Assert.That(body.GetEdge(id).Interval).IsEqualTo(swap ? new ParameterInterval(10, 12) : new(2, 3));
        var remaining = sewn.OpenEdges.Select(body.GetEdge).Single(e => e.Interval == new ParameterInterval(3, 4));
        await Assert.That(remaining.Curve.Evaluate(3)).IsEqualTo(new Point3d(2, 1, .25));
    }

    [Test]
    [Arguments(.021, .5, 8)]
    [Arguments(0d, .75, 6)]
    public async Task Should_leave_edges_open_when_the_endpoints_or_the_interior_miss(double gap, double pole, int vertices)
    {
        var result = BrepOperations.Sew([Sheet(0, 2), Sheet(2 + gap, 10, pole: pole)], .02);
        result.Body.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(result.IsClosed).IsFalse();
        await Assert.That((result.Body.Faces.Length, result.Body.Edges.Length, result.Body.Vertices.Length))
            .IsEqualTo((2, 8, vertices));
        await Assert.That(result.OpenEdges.Length).IsEqualTo(8);
        await Assert.That(result.OpenEdges.SequenceEqual(BrepOperations.GetOpenEdges(result.Body))).IsTrue();
    }

    private static async Task<(Brep Body, BrepEdgeId Edge)> CheckJoin(BrepSewResult sewn, int edges, int vertices)
    {
        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(sewn.Body))!;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(sewn.IsClosed).IsFalse();
        await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length)).IsEqualTo((2, edges, vertices));
        await Assert.That(sewn.OpenEdges.Length).IsEqualTo(edges - 1);
        await Assert.That(sewn.OpenEdges.SequenceEqual(BrepOperations.GetOpenEdges(record))).IsTrue();
        var check = BrepOperations.Check(record, BrepValidationLevel.Full, BrepToleranceScope.Stitched);
        await Assert.That(check.IsValid).IsTrue().Because(string.Join(", ", check.Findings));

        var body = BrepConverter.ToKernel(record);
        var id = new BrepEdgeId(Enumerable.Range(0, edges).Single(i => record.Edges[i].Uses!.Value.Length == 2));
        var seam = body.GetEdge(id);
        var limit = seam.Tolerance == 0 ? body.Tolerance : Math.Min(seam.Tolerance, .02);
        await Assert.That(body.TryBoundEdgeTrimGap(id, limit, out var lift)).IsTrue();
        await Assert.That(lift).IsLessThanOrEqualTo(limit);
        return (body, id);
    }

    private static BrepRecord Sheet(double x, double v, bool reverse = false, bool half = false, double pole = .5)
    {
        // de Casteljau at 1/2 gives the first half of the bowed side exactly.
        Point3d[] Row(double at) => half
            ? [new(at, 0, 0), new(at, .5, .25), new(at, 1, .25)]
            : [new(at, reverse ? 2 : 0, 0), new(at, 1, pole), new(at, reverse ? 0 : 2, 0)];
        var surface = new BSplineSurface(1, 2, [.. Row(x), .. Row(x + 2)],
            [0, 0, 1, 1], [v, v, v, v + 2, v + 2, v + 2]);
        return BrepConverter.ToRecord(BrepPrimitives.CreateSurfaceSheet(surface));
    }
}
