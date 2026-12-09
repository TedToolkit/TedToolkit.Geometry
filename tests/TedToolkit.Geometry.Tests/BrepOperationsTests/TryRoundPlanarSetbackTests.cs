// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/tests/blend.rs::a_setback_too_long_at_a_corner_is_refused_by_the_kernel (#3145).

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TryRoundPlanarSetbackTests
{
    /// <summary>Reports the original corner and local limit, builds at that exact value, and refuses the next larger value.</summary>
    [Test]
    [Arguments(1e-5, 9.98999999999996)]
    [Arguments(1e-6, 9.99899999999996)]
    public async Task Should_report_the_inclusive_native_overlap_limit(double uprightZone, double expected)
    {
        const double height = 10;
        const double bodyZone = 1e-5;
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 30, 20, height);
        var corner = new BrepVertexId(Enumerable.Range(0, box.Vertices.Length).Single(index =>
            box.GetVertex(new(index)).Point == new Point3d(30, 0, height)));
        var upright = Pick(box, new(30, 0, 5));
        var rounds = new BrepEdgeRound[] { new(Pick(box, new(15, 0, height)), 1), new(Pick(box, new(30, 10, height)), 1), new(upright, 1) };
        var input = BrepConverter.ToRecordWithRadialUses(box) with { Tolerance = bodyZone };
        input = input with { Edges = input.Edges.SetItem(upright.Index, input.Edges[upright.Index] with { Tolerance = uprightZone }) };
        var before = JsonSerializer.Serialize(input);
        await Assert.That(input.Edges[upright.Index].IsRayTraversalReversed).IsTrue();

        var overlong = BrepOperations.TryRoundPlanarSetback(input, corner, rounds, 50, out var absent, out var refusal);
        await Assert.That(overlong).IsFalse();
        await Assert.That(absent).IsNull();
        var named = refusal ?? throw new InvalidOperationException("The certified corner must report its overlap limit.");
        await Assert.That(named.Vertex).IsEqualTo(corner);
        // The pinned line bracket for the upright debits 4.020799806523492e-14 from its exact 10-unit chord.
        await Assert.That(named.Largest).IsEqualTo(expected);
        await Assert.That(named.Largest).IsEqualTo(height - 1000 * uprightZone).Within(1e-12);

        foreach (var outside in new[] { Math.BitIncrement(named.Largest), named.Largest + 1e-9 })
        {
            var accepted = BrepOperations.TryRoundPlanarSetback(input, corner, rounds, outside, out absent, out refusal);
            await Assert.That(accepted).IsFalse();
            await Assert.That(absent).IsNull();
            await Assert.That(refusal).IsEqualTo((BrepSetbackTooLongRefusal?)named);
        }

        var atLimit = BrepOperations.TryRoundPlanarSetback(input, corner, rounds, named.Largest, out var record, out refusal);
        await Assert.That(atLimit).IsTrue();
        await Assert.That(refusal).IsNull();
        var output = record ?? throw new InvalidOperationException("The reported overlap limit must allow this stock to round.");
        output.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(output, validateTopology: true);
        var full = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((15, 36, 23));
        await Assert.That(body.GetVolume(1e-10)).IsLessThan(6000);
        var rim = body.Faces.ToArray().Single(face => face.SurfaceLabel is CylinderFaceLabel cylinder && cylinder.Radius == 1 &&
            Math.Abs(cylinder.Frame.ZAxis.Z) > 1 - 1e-12);
        var controls = rim.Surface.ControlPoints.ToArray();
        await Assert.That(controls.Max(point => point.Z) - controls.Min(point => point.Z)).IsEqualTo(height - named.Largest).Within(1e-12);

        var selected = rounds.Select(round => round.Edge.Index).ToHashSet();
        var originalTraversal = input.Edges.Select((edge, id) => (edge, id)).Where(item => !selected.Contains(item.id))
            .Select(item => item.edge.IsRayTraversalReversed).ToArray();
        await Assert.That(originalTraversal.Any(reversed => reversed)).IsTrue();
        await Assert.That(output.Edges.Take(originalTraversal.Length).Select(edge => edge.IsRayTraversalReversed)
            .SequenceEqual(originalTraversal)).IsTrue();

        var incomplete = BrepOperations.TryRoundPlanarSetback(input, corner, rounds.AsSpan(0, 2), 50, out absent, out refusal);
        await Assert.That(incomplete).IsFalse();
        await Assert.That(absent).IsNull();
        await Assert.That(refusal).IsNull();
        await Assert.That(() => BrepOperations.TryRoundPlanarSetback(input, corner, rounds, 50, out _, out _,
            cancellationToken: new CancellationToken(true))).Throws<OperationCanceledException>();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) => new(Enumerable.Range(0, body.Edges.Length).Single(index =>
    {
        var edge = body.GetEdge(new(index));
        return edge.Curve.Evaluate(edge.Interval.Midpoint) == point;
    }));
}
