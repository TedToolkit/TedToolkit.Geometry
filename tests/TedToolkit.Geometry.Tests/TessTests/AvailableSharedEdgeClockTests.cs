// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts shared pcurve sampling in solidcore-tess/src/mesher/mod.rs::boundary.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class AvailableSharedEdgeClockTests
{
    private const int SharedEdge = 0;
    private const double Mid = 1d / 4096;
    private const double NearStart = 1d / (1L << 34);
    private const double Reach = 5e-12;

    /// <summary>Uses the shared space-curve parameter on both sides of the same held edge, including a reversed near-matched trim.</summary>
    [Test]
    [Arguments(1)]
    [Arguments(3)]
    public async Task Should_publish_the_shared_edge_clock_on_both_available_faces(int planningDegree)
    {
        var stock = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 6, 4));
        var exact = CreateBox(stock, 0);
        var shifted = CreateBox(stock, NearStart);
        shifted.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(shifted, validateTopology: true);
        var validation = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validation.IsValid).IsTrue().Because(string.Join(" | ", validation.Findings));

        var settings = new BrepTessellationOptions(.01, maximumEdgeLength: .7)
        {
            IncludeCornerNormals = true,
            MaximumPlanningDegreeOfParallelism = planningDegree,
        };
        var baseline = BrepTessellator.TessellateAvailable(exact, settings);
        var direct = BrepTessellator.TessellateAvailable(shifted, settings);
        var plan = BrepTessellator.PrepareAvailable(shifted, settings);
        var prepared = plan.Evaluate();
        await Assert.That(prepared.UnsampledEdges.IsEmpty && prepared.UnmeshedFaces.IsEmpty).IsTrue();
        await Assert.That(prepared.Vertices.SequenceEqual(direct.Vertices)).IsTrue();
        await Assert.That(prepared.Triangles.SequenceEqual(direct.Triangles)).IsTrue();
        await Assert.That(prepared.CornerNormals.SequenceEqual(direct.CornerNormals)).IsTrue();
        await Assert.That(prepared.TopologicalVertices.SequenceEqual(direct.TopologicalVertices)).IsTrue();
        await Assert.That(SameRows(prepared.EdgeVertices, direct.EdgeVertices)).IsTrue();
        await Assert.That(SameRows(prepared.EdgeFaces, direct.EdgeFaces)).IsTrue();
        await Assert.That(prepared.EdgeFaces[SharedEdge].Length).IsEqualTo(2);
        var stations = prepared.EdgeVertices[SharedEdge];
        await Assert.That(stations.Length).IsGreaterThan(3);
        await Assert.That(stations.Select(vertex => prepared.Vertices[vertex]).SequenceEqual(
            baseline.EdgeVertices[SharedEdge].Select(vertex => baseline.Vertices[vertex]))).IsTrue();

        var edge = shifted.Edges[SharedEdge];
        var from = shifted.Vertices[edge.StartVertex!.Value].Point;
        var to = shifted.Vertices[edge.EndVertex!.Value].Point;
        var interiors = stations.Skip(1).SkipLast(1).ToHashSet();
        var published = new Dictionary<int, HashSet<int>>();
        var maxDifferentLift = 0d;
        foreach (var use in edge.Uses!.Value)
        {
            var faceId = new BrepFaceId(use.Face);
            var face = body.GetFace(faceId);
            var trim = body.GetLoopTrim(new(faceId, false), face.Loops[use.LoopIndex], use.TrimIndex);
            var seen = new HashSet<int>();
            published.Add(use.Face, seen);
            for (var i = 0; i < plan.Triangles.Length; i++)
            {
                var triangle = plan.Triangles[i];
                if (triangle.Face != use.Face)
                    continue;
                var uv = plan.GetCornerParameters(i);
                await CheckCorner(triangle.A, uv.A);
                await CheckCorner(triangle.B, uv.B);
                await CheckCorner(triangle.C, uv.C);
            }

            async Task CheckCorner(int vertex, Point2d uv)
            {
                if (!interiors.Contains(vertex) && vertex != stations[0] && vertex != stations[^1])
                    return;
                var saved = prepared.Vertices[vertex];
                var held = new Point3d(saved.X, saved.Y, saved.Z);
                var actual = face.Surface.Evaluate(uv.X, uv.Y);
                await Assert.That(actual.OffsetFrom(held).Length).IsLessThan(Reach);
                if (!interiors.Contains(vertex))
                    return;
                seen.Add(vertex);
                var fraction = FractionOnBoxSide(saved, from, to);
                var parameter = 2 * fraction / (2 * Mid + Math.Sqrt(4 * Mid * Mid + 4 * (1 - 2 * Mid) * fraction));
                var sameParameter = trim.ParameterCurve.Evaluate(parameter);
                var expected = face.Surface.Evaluate(sameParameter.X, sameParameter.Y);
                await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(Reach);
                if (trim.IsReversed)
                {
                    var own = trim.ParameterCurve.Evaluate(double.Lerp(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd, parameter));
                    var old = face.Surface.Evaluate(own.X, own.Y);
                    maxDifferentLift = Math.Max(maxDifferentLift, old.OffsetFrom(held).Length);
                }
            }
        }
        await Assert.That(published.Values.All(seen => seen.SetEquals(interiors))).IsTrue();
        await Assert.That(maxDifferentLift).IsGreaterThan(4e-11);
    }

    private static bool SameRows(ImmutableArray<ImmutableArray<int>> left, ImmutableArray<ImmutableArray<int>> right) =>
        left.Length == right.Length && left.Zip(right).All(pair => pair.First.SequenceEqual(pair.Second));

    private static BrepRecord CreateBox(BrepRecord stock, double slack)
    {
        var edge = stock.Edges[SharedEdge];
        var a = stock.Vertices[edge.StartVertex!.Value].Point;
        var b = stock.Vertices[edge.EndVertex!.Value].Point;
        var modeled = edge with
        {
            Curve = new SplineCurveRecord(2, [a, Interpolate(a, b, Mid), b], [0, 0, 0, 1, 1, 1], []),
            Start = 0,
            End = 1,
        };
        var loops = stock.Loops.ToBuilder();
        foreach (var use in edge.Uses!.Value)
        {
            var loopId = stock.Faces[use.Face].Loops[use.LoopIndex];
            var loop = loops[loopId];
            var trim = loop.Trims[use.TrimIndex];
            var guide = (SegmentRecord)trim.ParameterCurve;
            var extended = trim.IsReversed ? slack : 0;
            // Restrict the same quadratic clock to a slightly wider starting range, pinning its first UV endpoint.
            var middle = Mid - extended * (1 - Mid);
            var changed = trim with
            {
                ParameterCurve = new SplineCurveRecord(2, [guide.Start, Interpolate(guide.Start, guide.End, middle), guide.End],
                    [-extended, -extended, -extended, 1, 1, 1], []),
                ParameterInterval = null,
            };
            loops[loopId] = loop with { Trims = loop.Trims.SetItem(use.TrimIndex, changed) };
        }
        return stock with { Edges = stock.Edges.SetItem(SharedEdge, modeled), Loops = loops.ToImmutable() };
    }

    private static Coordinate3 Interpolate(Coordinate3 a, Coordinate3 b, double t) =>
        new(double.Lerp(a.X, b.X, t), double.Lerp(a.Y, b.Y, t), double.Lerp(a.Z, b.Z, t));

    private static double FractionOnBoxSide(Coordinate3 p, Coordinate3 a, Coordinate3 b)
    {
        if (a.X != b.X)
            return (p.X - a.X) / (b.X - a.X);
        if (a.Y != b.Y)
            return (p.Y - a.Y) / (b.Y - a.Y);
        return (p.Z - a.Z) / (b.Z - a.Z);
    }
}
