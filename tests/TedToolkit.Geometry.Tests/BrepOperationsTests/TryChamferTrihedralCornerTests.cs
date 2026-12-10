// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TryChamferTrihedralCornerTests
{
    /// <summary>Builds the native two-distance box mitre with either request order and checks the three actual bevel planes.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_join_named_two_distance_chamfers_at_the_native_mitre(bool reversed)
    {
        // The authored 40×30×20 box and three bevel planes are from
        // solidcore-ops/tests/blend_chamfer_corner.rs::a_box_corner_s_two_distance_chamfers_mitre.
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity, 40, 30, 20);
        var input = BrepConverter.ToRecordWithRadialUses(stock);
        var before = JsonSerializer.Serialize(input);
        var size = ChamferSize.FromSetbacks(2, 3);
        BrepChamferRequest[] requests =
        [
            Pick(new(20, 30, 20), point => point.Z == 20),
            Pick(new(40, 15, 20), point => point.Z == 20),
            // On the vertical edge both supports tie for facing +Z. The native plane
            // u/2 + v/3 = 1 identifies +Y as the first support without relying on edge IDs.
            Pick(new(40, 30, 10), point => point.Y == 30),
        ];
        if (reversed)
            Array.Reverse(requests);
        if (!BrepOperations.TryChamferTrihedralCorner(input, requests, out var edited, out var faces))
            throw new InvalidOperationException("The native two-distance chamfer fits.");

        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
        edited.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(edited, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((9, 21, 14));
        await Assert.That(BrepOperations.Measure(edited, 1e-9).Volume).IsEqualTo(23741.2).Within(1e-6);
        var mitre = new Point3d(38.8, 28.8, 18.8);
        await Assert.That(result.Vertices.ToArray().Count(vertex => vertex.Point.OffsetFrom(mitre).Length <= 1e-8)).IsEqualTo(1);
        await Assert.That(faces.Length).IsEqualTo(3);

        for (var i = 0; i < result.Edges.Length; i++)
        {
            var owners = result.GetRadialEdgeUses(new(i)).ToArray().Select(use => use.Face.Index).Order().ToArray();
            if (owners.Any(owner => owner >= stock.Faces.Length))
                continue;
            var source = Enumerable.Range(0, stock.Edges.Length).Single(index => stock.GetRadialEdgeUses(new(index))
                .ToArray().Select(use => use.Face.Index).Order().SequenceEqual(owners));
            await Assert.That(RayDirection(result.GetEdge(new(i))).Dot(RayDirection(stock.GetEdge(new(source))))).IsGreaterThan(0);
        }

        for (var i = 0; i < faces.Length; i++)
        {
            var plane = reversed ? 2 - i : i;
            foreach (var id in result.GetFaceEdgeIds(faces[i]))
            {
                var edge = result.GetEdge(id);
                foreach (var end in new[] { edge.Interval.Min, edge.Interval.Max })
                {
                    var point = edge.Curve.Evaluate(end);
                    var (u, v, w) = (40 - point.X, 30 - point.Y, 20 - point.Z);
                    var level = plane switch
                    {
                        0 => v / 2 + w / 3,
                        1 => u / 2 + w / 3,
                        _ => u / 2 + v / 3,
                    };
                    await Assert.That(level).IsEqualTo(1).Within(1e-8);
                }
            }
        }

        BrepChamferRequest Pick(Point3d middle, Func<Point3d, bool> isFirst)
        {
            var edge = new BrepEdgeId(Enumerable.Range(0, stock.Edges.Length).Single(i =>
            {
                var candidate = stock.GetEdge(new(i));
                return candidate.Curve.Evaluate(candidate.Interval.Midpoint) == middle;
            }));
            var first = stock.GetRadialEdgeUses(edge).ToArray().Single(use =>
            {
                var chart = stock.GetFace(use.Face).Surface;
                var center = chart.ActiveSurfaceBounds.Midpoint;
                return isFirst(chart.Evaluate(center.X, center.Y));
            }).Face;
            return new(edge, first, size);
        }

        static Vector3d RayDirection(BrepEdge edge) => edge.Curve.Evaluate(edge.Interval.Max)
            .OffsetFrom(edge.Curve.Evaluate(edge.Interval.Min)).Scale(edge.RayTraversalIsReversed ? -1 : 1);
    }
}
