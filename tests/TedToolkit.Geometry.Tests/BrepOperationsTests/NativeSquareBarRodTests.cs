// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/tests/wr697_end_and_join.rs::a_square_bar_rounded_on_its_four_long_edges_is_a_rod.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeSquareBarRodTests
{
    /// <summary>Joins four marked quarter rounds to a closed rod when both widths are exactly twice the radius.</summary>
    [Test]
    public async Task Should_round_all_four_long_edges_to_one_rod_at_the_native_exact_fit()
    {
        var (source, guides) = ReadBar();
        var stock = BrepConverter.ToRecordWithRadialUses(source);
        var before = JsonSerializer.Serialize(stock);
        var rounds = guides.Select(edge => new BrepEdgeRound(edge, 2)).ToArray();
        await Assert.That(BrepOperations.TryRoundSelectedEdges(stock, rounds, out var portable, out var made)).IsTrue();
        await Assert.That(made.Length).IsEqualTo(4);
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(before);

        var serialized = JsonSerializer.Serialize(portable);
        var result = JsonSerializer.Deserialize<BrepRecord>(serialized)!;
        result.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(result, validateTopology: true);
        var validation = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validation.IsValid).IsTrue().Because(string.Join(" | ", validation.Findings));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(80 * Math.PI).Within(1e-6);

        var corners = new HashSet<(double Y, double Z)>();
        foreach (var faceId in made)
        {
            var face = body.GetFace(faceId);
            var label = face.SurfaceLabel as CylinderFaceLabel ??
                throw new InvalidOperationException("Each selected edge must have its own cylindrical round.");
            await Assert.That(label.Radius).IsEqualTo(2d);
            await Assert.That((label.Frame.Origin.Y, label.Frame.Origin.Z)).IsEqualTo((2d, 2d));
            await Assert.That(Math.Abs(label.Frame.ZAxis.X)).IsEqualTo(1d);
            await Assert.That(face.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(label.Frame, label.Radius))).IsTrue();
            var corner = label.Frame.Origin.Along(label.Frame.XAxis.Add(label.Frame.YAxis), 2);
            corners.Add((corner.Y, corner.Z));
        }
        await Assert.That(corners.SetEquals([(0d, 0d), (0d, 4d), (4d, 0d), (4d, 4d)])).IsTrue();

        var rails = body.Edges.ToArray().Where(edge => edge.Curve is LineSegment3d)
            .Select(edge => (LineSegment3d)edge.Curve).ToArray();
        await Assert.That(rails.Length).IsEqualTo(4);
        await Assert.That(rails.All(line => Math.Min(line.Start.X, line.End.X) == 0 &&
            Math.Max(line.Start.X, line.End.X) == 20 && line.Start.Y == line.End.Y && line.Start.Z == line.End.Z)).IsTrue();
        await Assert.That(rails.Select(line => (line.Start.Y, line.Start.Z)).ToHashSet()
            .SetEquals([(0d, 2d), (2d, 0d), (2d, 4d), (4d, 2d)])).IsTrue();

        await Assert.That(BrepOperations.TryRoundSelectedBoxEdges(stock, rounds, out var direct, out var directFaces)).IsTrue();
        await Assert.That(directFaces.OrderBy(id => id.Index).SequenceEqual(made)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(direct)).IsEqualTo(serialized);
    }

    /// <summary>Keeps the ordinary clearance result and refuses a radius beyond the touching-side fit.</summary>
    [Test]
    [Arguments(1.9, true)]
    [Arguments(2.1, false)]
    public async Task Should_preserve_the_ordinary_result_on_either_side_of_the_exact_fit(double radius, bool accepted)
    {
        var (source, guides) = ReadBar();
        var stock = BrepConverter.ToRecordWithRadialUses(source);
        var rounds = guides.Select(edge => new BrepEdgeRound(edge, radius)).ToArray();
        var rounded = BrepOperations.TryRoundSelectedEdges(stock, rounds, out var result, out var made);
        await Assert.That(rounded).IsEqualTo(accepted);
        if (accepted)
        {
            var body = BrepConverter.ToKernel(result!, validateTopology: true);
            await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((10, 24, 16));
            await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            await Assert.That(made.Length).IsEqualTo(4);
        }
        else
        {
            await Assert.That(result).IsNull();
            await Assert.That(made.IsEmpty).IsTrue();
        }
    }

    private static (Brep Body, BrepEdgeId[] Guides) ReadBar()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 20, 4, 4);
        var guides = Enumerable.Range(0, body.Edges.Length).Select(index => new BrepEdgeId(index)).Where(id =>
        {
            var edge = body.GetEdge(id);
            return body.GetVertex(edge.StartVertex!.Value).Point.X != body.GetVertex(edge.EndVertex!.Value).Point.X;
        }).ToArray();
        return (body, guides);
    }
}
