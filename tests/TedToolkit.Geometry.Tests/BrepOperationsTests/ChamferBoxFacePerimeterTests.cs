// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the square and rectangular face-consumption cases in solidcore/tests/issue_2401_refusal_sizes.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class ChamferBoxFacePerimeterTests
{
    /// <summary>Reports the original limiting face and proves the native margin's common setback on strict readback.</summary>
    [Test]
    [Arguments(10d, 5d, 1e-5, false)]
    [Arguments(10d, 5.01, 1e-5, false)]
    [Arguments(6d, 3.5, 3e-5, true)]
    public async Task Should_name_the_consumed_rectangle_and_build_at_the_reported_fit(
        double breadth, double requested, double rawEdgeZone, bool reverse)
    {
        var (source, face, picks, upright) = Stock(breadth, rawEdgeZone, reverse);
        var snapshot = JsonSerializer.Serialize(source);
        var selected = picks.ToArray();
        var sourceBody = BrepConverter.ToKernel(source, validateTopology: true);
        await Assert.That(sourceBody.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        var succeeded = BrepOperations.TryChamferBoxFacePerimeter(source, face, picks, requested,
            out var rejected, out var rejectedFaces, out var refusal);
        await Assert.That(succeeded).IsFalse();
        await Assert.That(rejected).IsNull();
        await Assert.That(rejectedFaces.IsEmpty).IsTrue();
        await Assert.That(refusal.HasValue).IsTrue();
        var hit = refusal!.Value;
        await Assert.That(hit.Face).IsEqualTo(face);
        await Assert.That(hit.Edge).IsEqualTo(picks[0]);
        var midpointEdge = sourceBody.GetEdge(picks[0]);
        var midpoint = midpointEdge.Curve.Evaluate(.5);
        await Assert.That(hit.EdgeMidpoint).IsEqualTo(new Coordinate3(midpoint.X, midpoint.Y, midpoint.Z));
        await Assert.That(hit.FaceDepth).IsEqualTo(breadth / 2);
        await Assert.That(hit.RetrySetback.HasValue).IsTrue();
        var fit = hit.RetrySetback!.Value;
        await Assert.That(fit).IsEqualTo(breadth / 2 - 1000 * rawEdgeZone).Within(1e-12);

        succeeded = BrepOperations.TryChamferBoxFacePerimeter(source, face, picks, fit,
            out var output, out var bevels, out var retryRefusal);
        await Assert.That(succeeded).IsTrue();
        await Assert.That(retryRefusal.HasValue).IsFalse();
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(output!))!;
        exchanged.ValidateTopology(requireMatchingTrimParameters: true);
        var decoded = BrepConverter.ToKernel(exchanged, validateTopology: true);
        await Assert.That(decoded.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(decoded.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((decoded.Faces.Length, decoded.Edges.Length, decoded.Vertices.Length)).IsEqualTo((10, 20, 12));
        await Assert.That(decoded.Tolerance).IsEqualTo(sourceBody.Tolerance);
        var expectedVolume = 100 * breadth - (10 + breadth) * fit * fit + 4 * fit * fit * fit / 3;
        await Assert.That(decoded.GetVolume(1e-10)).IsEqualTo(expectedVolume).Within(1e-8);
        await Assert.That(decoded.GetFaceArea(face, 1e-10)).IsEqualTo((10 - 2 * fit) * (breadth - 2 * fit)).Within(1e-10);

        for (var i = 0; i < source.Faces.Length; i++)
        {
            await Assert.That(exchanged.Faces[i].Plane).IsEqualTo(source.Faces[i].Plane);
            await Assert.That(exchanged.Faces[i].ModeledDomain).IsEqualTo(source.Faces[i].ModeledDomain);
            await Assert.That(exchanged.Faces[i].MassAttribute).IsEqualTo(source.Faces[i].MassAttribute);
            await Assert.That(exchanged.Faces[i].Tolerance).IsEqualTo(source.Faces[i].Tolerance);
        }
        var oldRail = source.Edges[upright.Index];
        var rail = exchanged.Edges.Single(item => item.MassAttribute == oldRail.MassAttribute);
        await Assert.That(rail.Curve).IsEqualTo(oldRail.Curve);
        await Assert.That(rail.IsRayTraversalReversed).IsEqualTo(oldRail.IsRayTraversalReversed);
        await Assert.That(rail.Tolerance).IsEqualTo(oldRail.Tolerance);
        await Assert.That(rail.End - rail.Start).IsEqualTo((10 - fit) / 10).Within(1e-12);
        await Assert.That(rail.Uses.HasValue).IsTrue();
        await Assert.That(rail.Uses!.Value.Select(use => use.Face).SequenceEqual(oldRail.Uses!.Value.Select(use => use.Face))).IsTrue();
        foreach (var use in rail.Uses!.Value)
        {
            var trim = exchanged.Loops[exchanged.Faces[use.Face].Loops[use.LoopIndex]].Trims[use.TrimIndex];
            await Assert.That(trim.ParameterInterval).IsEqualTo(new TrimIntervalRecord(rail.Start, rail.End));
        }

        await Assert.That(bevels.Length).IsEqualTo(picks.Length);
        for (var i = 0; i < bevels.Length; i++)
        {
            var sourceNeighbor = source.Edges[picks[i].Index].Uses!.Value.Single(use => use.Face != face.Index).Face;
            var loop = decoded.GetLoop(decoded.GetFace(bevels[i]).Loops[0]);
            var neighbors = loop.Edges.ToArray().Select(use => decoded.GetRadialEdgeUses(use.Edge).ToArray()
                .Single(occurrence => occurrence.Face != bevels[i]).Face.Index).ToArray();
            await Assert.That(neighbors.Contains(sourceNeighbor) && neighbors.Contains(face.Index)).IsTrue();
        }
        for (var i = 0; i < decoded.Edges.Length; i++)
        {
            var edge = new BrepEdgeId(i);
            var spatial = decoded.GetEdge(edge);
            foreach (var use in decoded.GetRadialEdgeUses(edge).ToArray())
            {
                var support = decoded.GetFace(use.Face);
                var trim = decoded.GetLoop(support.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                await Assert.That((trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd))
                    .IsEqualTo((spatial.Interval.Min, spatial.Interval.Max));
                var parameter = spatial.Interval.Evaluate(.37);
                var uv = trim.ParameterCurve.Evaluate(parameter);
                await Assert.That(support.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(spatial.Curve.Evaluate(parameter)).Length)
                    .IsLessThan(1e-10);
            }
        }
        await Assert.That(picks.SequenceEqual(selected)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }

    /// <summary>Refuses an incomplete perimeter or a selection with a foreign edge without a face-consuming classification.</summary>
    [Test]
    public async Task Should_refuse_without_face_consumption_for_an_incomplete_perimeter()
    {
        var (source, face, picks, upright) = Stock(10, 1e-5, false);
        BrepEdgeId[][] wrong = [picks[..3], [picks[0], picks[1], picks[2], upright]];
        foreach (var selection in wrong)
        {
            var result = BrepOperations.TryChamferBoxFacePerimeter(source, face, selection, 5.01,
                out var output, out var bevels, out var refusal);
            await Assert.That(result).IsFalse();
            await Assert.That(output).IsNull();
            await Assert.That(bevels.IsEmpty).IsTrue();
            await Assert.That(refusal.HasValue).IsFalse();
        }
    }

    private static (BrepRecord Body, BrepFaceId Face, BrepEdgeId[] Edges, BrepEdgeId Upright) Stock(
        double breadth, double firstZone, bool reverse)
    {
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity, 10, breadth, 10)
            .WithTolerance(2e-5).WithFaceMassAttribute(new(1), new(7, .25));
        var top = new BrepFaceId(1);
        var uses = stock.GetLoop(stock.GetFace(top).Loops[0]).Edges.ToArray();
        var chosen = uses.Select(use => use.Edge).ToArray();
        if (reverse)
            Array.Reverse(chosen);
        var upright = new BrepEdgeId(Array.FindIndex(stock.Edges.ToArray(), edge =>
        {
            var line = (LineSegment3d)edge.Curve;
            return line.Start.X == 0 && line.Start.Y == 0 && line.End.X == 0 && line.End.Y == 0;
        }));
        var source = BrepConverter.ToRecordWithRadialUses(stock);
        var id = chosen[0].Index;
        source = source with
        {
            Faces = source.Faces.SetItem(1, source.Faces[1] with { Tolerance = 2e-6 }),
            Edges = source.Edges.SetItem(id, source.Edges[id] with { Tolerance = firstZone })
                .SetItem(upright.Index, source.Edges[upright.Index] with { Tolerance = 3e-6, MassAttribute = new(2, .125) }),
        };
        return (source, top, chosen, upright);
    }
}
