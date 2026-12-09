// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/tests/blend.rs::an_edge_with_no_blend_is_named.

using System.IO.Compression;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TryRoundSelectedEdgesWithRefusalTests
{
    /// <summary>Reports the input edge of the smooth slot seam and preserves the rejected record.</summary>
    [Test]
    public async Task Should_name_the_native_smooth_slot_seam()
    {
        var primitive = BrepPrimitives.CreateLinearSweep([
            new LineSegment3d(new(0, 0, 0), new(10, 0, 0)).ToBSplineCurve(),
            HalfCircle([new(10, 0, 0), new(12, 0, 0), new(12, 2, 0), new(12, 4, 0), new(10, 4, 0)]),
            new LineSegment3d(new(10, 4, 0), new(0, 4, 0)).ToBSplineCurve(),
            HalfCircle([new(0, 4, 0), new(-2, 4, 0), new(-2, 2, 0), new(-2, 0, 0), new(0, 0, 0)]),
        ], new(0, 0, 1), 2);
        var input = BrepConverter.ToRecordWithRadialUses(primitive);
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var stock = BrepConverter.ToKernel(input, validateTopology: true);
        var edge = Pick(stock, new(10, 0, 1));
        var before = JsonSerializer.Serialize(input);
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That((stock.Faces.Length, stock.Edges.Length, stock.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That(stock.GetVolume(1e-10)).IsEqualTo(80 + 8 * Math.PI).Within(1e-9);
        await Assert.That(stock.GetRadialEdgeUses(edge).Length).IsEqualTo(2);
        await Assert.That(stock.TryBoundEdgeTrimGap(edge, stock.Tolerance, out var held)).IsTrue();
        await Assert.That(held).IsLessThan(1e-10);

        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(input, [new(edge, .5)], out var result, out var made, out var refusal);
        await Assert.That(accepted).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(made.IsEmpty).IsTrue();
        var smooth = refusal as BrepSelectedRoundRefusal.NotBlendable ?? throw new InvalidOperationException("Expected the smooth seam refusal.");
        await Assert.That(smooth.Edge).IsEqualTo(edge);
        await Assert.That(smooth.Reason).IsEqualTo(BrepSelectedRoundUnblendableReason.Smooth);

        var legacy = BrepOperations.TryRoundSelectedEdges(input, [new(edge, .5)], out var oldResult, out var oldMade, out var oldRefusal);
        await Assert.That(legacy).IsFalse();
        await Assert.That(oldResult).IsNull();
        await Assert.That(oldMade.IsEmpty).IsTrue();
        await Assert.That(oldRefusal).IsNull();
        await Assert.That(() => BrepOperations.TryRoundSelectedEdgesWithRefusal(input, [new(edge, .5)], out _, out _, out _,
            new CancellationToken(true))).Throws<OperationCanceledException>();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
    }

    /// <summary>Preserves sharp and knife rounds and exposes the existing radius refusal details.</summary>
    [Test]
    public async Task Should_preserve_success_and_existing_resolution_details()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 30, 20, 10);
        var sharp = Pick(box, new(0, 0, 5));
        var input = BrepConverter.ToRecordWithRadialUses(box) with { Tolerance = 1e-5 };
        await CheckSuccess(input, sharp, .5);

        var legacy = BrepOperations.TryRoundSelectedEdges(input, [new(sharp, 4e-5)], out _, out _, out var oldRefusal);
        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(input, [new(sharp, 4e-5)], out var result, out var made, out var refusal);
        await Assert.That(legacy).IsFalse();
        await Assert.That(accepted).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(made.IsEmpty).IsTrue();
        var tooSmall = refusal as BrepSelectedRoundRefusal.RoundTooSmall ?? throw new InvalidOperationException("Expected a resolution refusal.");
        await Assert.That((BrepRoundTooSmallRefusal?)tooSmall.Details).IsEqualTo(oldRefusal);
        await Assert.That(tooSmall.Details.Edge).IsEqualTo(sharp);

        const string fixture = "851-fillet-knife-edge-tip-r2.bodies.json.gz";
        using var file = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", fixture));
        using var archive = new GZipStream(file, CompressionMode.Decompress);
        using var document = await JsonDocument.ParseAsync(archive);
        var knife = BrepConverter.FromSolidCoreRecord(document.RootElement.GetProperty("b22"));
        await CheckSuccess(knife, new(4), 2);

        var unqualified = BrepOperations.TryRoundSelectedEdgesWithRefusal(knife, [new(new(4), 21)], out var unchanged, out var faces, out var detail);
        await Assert.That(unqualified).IsFalse();
        await Assert.That(unchanged).IsNull();
        await Assert.That(faces.IsEmpty).IsTrue();
        await Assert.That(detail).IsNull();
    }

    private static async Task CheckSuccess(BrepRecord input, BrepEdgeId edge, double radius)
    {
        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(input, [new(edge, radius)], out var output, out var made, out var refusal);
        await Assert.That(accepted).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(made.Length).IsEqualTo(1);
        var result = output ?? throw new InvalidOperationException("Expected a closed round result.");
        result.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(result, validateTopology: true).CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
    }

    private static BSplineCurve HalfCircle(Point3d[] controls) =>
        new(2, controls, [0, 0, 0, .5, .5, 1, 1, 1], [1, Math.Sqrt(.5), 1, Math.Sqrt(.5), 1]);

    private static BrepEdgeId Pick(Brep body, Point3d point) => new(Enumerable.Range(0, body.Edges.Length).Single(index =>
    {
        var edge = body.GetEdge(new(index));
        var middle = edge.Curve.Evaluate(edge.Interval.Midpoint);
        return double.Hypot(double.Hypot(middle.X - point.X, middle.Y - point.Y), middle.Z - point.Z) < 1e-12;
    }));
}
