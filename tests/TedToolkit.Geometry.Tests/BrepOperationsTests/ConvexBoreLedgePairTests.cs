// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class ConvexBoreLedgePairTests
{
    /// <summary>Rolls the pair over the retained bore seam with a strict split end in either pick order.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_roll_both_guides_over_the_tangent_cliff_in_result_face_order(bool reverse)
    {
        var input = await ReadStock();
        var snapshot = JsonSerializer.Serialize(input);
        var stock = BrepConverter.ToKernel(input, validateTopology: true);
        var convex = new BrepEdgeRound(Pick(stock, new(12, 25.5, 33)), .5);
        var concave = new BrepEdgeRound(Pick(stock, new(15, 30, 33)), .5);
        BrepEdgeRound[] selection = reverse ? [concave, convex] : [convex, concave];

        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(input, selection, out var output, out var faces, out var refusal);

        await Assert.That(accepted).IsTrue();
        await Assert.That(refusal is null).IsTrue();
        await Assert.That(faces.Select(id => id.Index).SequenceEqual([26, 27, 28])).IsTrue();
        var portable = output!;
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((29, 80, 53));
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(43913.83195727927).Within(4.4e-7);
        await Assert.That(body.GetFace(faces[0]).SurfaceLabel is CylinderFaceLabel { Radius: .5 } held &&
            Math.Abs(held.Frame.ZAxis.Y) > .999999).IsTrue();
        await Assert.That(body.GetFace(faces[1]).SurfaceLabel is TorusFaceLabel { MajorRadius: 1, MinorRadius: .5 }).IsTrue();
        await Assert.That(body.GetFace(faces[2]).SurfaceLabel is CylinderFaceLabel { Radius: .5 } next &&
            Math.Abs(next.Frame.ZAxis.X) > .999999).IsTrue();

        var seam = Pick(stock, new(12, 39, 33));
        var oldSeam = stock.GetEdge(seam);
        var kept = body.GetEdge(seam);
        await Assert.That(kept.Interval).IsEqualTo(oldSeam.Interval);
        await Assert.That(kept.Tolerance).IsEqualTo(oldSeam.Tolerance);
        await Assert.That(kept.StartVertex).IsEqualTo(oldSeam.StartVertex);
        await Assert.That(kept.EndVertex).IsEqualTo(oldSeam.EndVertex);
        var uses = body.GetRadialEdgeUses(seam).ToArray();
        foreach (var oldUse in stock.GetRadialEdgeUses(seam).ToArray())
        {
            var same = uses.Single(use => use.Face == oldUse.Face && use.IsUpper == oldUse.IsUpper);
            var oldTrim = Trim(stock, oldUse);
            var newTrim = Trim(body, same);
            await Assert.That(newTrim.DomainStart).IsEqualTo(oldTrim.DomainStart);
            await Assert.That(newTrim.DomainEnd).IsEqualTo(oldTrim.DomainEnd);
            foreach (var t in new[] { oldSeam.Interval.Min, oldSeam.Interval.Midpoint, oldSeam.Interval.Max })
            {
                await Assert.That(newTrim.Evaluate(t)).IsEqualTo(oldTrim.Evaluate(t));
                await Assert.That(kept.Curve.Evaluate(t)).IsEqualTo(oldSeam.Curve.Evaluate(t));
            }
        }

        var w = kept.EndVertex!.Value;
        var s = new Point3d(12, 29.900051458036433, 33);
        var split = Enumerable.Range(0, body.Vertices.Length).Select(i => new BrepVertexId(i))
            .Single(id => body.GetVertex(id).Point.OffsetFrom(s).Length <= 1e-9);
        var incidences = Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i))
            .Where(id => Uses(body.GetEdge(id), split)).ToArray();
        var span = incidences.Single(id => Uses(body.GetEdge(id), w));
        await Assert.That(incidences.Length).IsEqualTo(3);
        await Assert.That(body.GetRadialEdgeUses(span).ToArray().Select(use => use.Face).Distinct().Count()).IsEqualTo(2);
        foreach (var id in incidences)
            await Assert.That(body.TryBoundEdgeTrimGap(id, 5e-7, out _)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    /// <summary>Refuses oversized or incompatible radii before returning either partial round.</summary>
    [Test]
    [Arguments(.5, 20)]
    [Arguments(20, 20)]
    public async Task Should_leave_the_archive_unchanged_when_the_pair_cannot_fit(double convexRadius, double concaveRadius)
    {
        var input = await ReadStock();
        var stock = BrepConverter.ToKernel(input, validateTopology: true);
        var snapshot = JsonSerializer.Serialize(input);
        BrepEdgeRound[] selection = [new(Pick(stock, new(12, 25.5, 33)), convexRadius), new(Pick(stock, new(15, 30, 33)), concaveRadius)];

        var accepted = BrepOperations.TryRoundSelectedEdges(input, selection, out var result, out var faces);

        await Assert.That(accepted).IsFalse();
        await Assert.That(result is null).IsTrue();
        await Assert.That(faces.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    private static bool Uses(BrepEdge edge, BrepVertexId id) => edge.StartVertex == id || edge.EndVertex == id;

    private static BrepEdgeId Pick(Brep stock, Point3d point) => Enumerable.Range(0, stock.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Single(id => stock.ClosestPointOnEdge(id, point) is { Distance: <= 1e-8, EdgeParameter: { } t } &&
            stock.GetEdge(id).Interval is var range && range.Min < t && t < range.Max);

    private static ICurve3d Trim(Brep body, BrepEdgeUseReference use) =>
        body.GetLoop(body.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;

    private static async Task<BrepRecord> ReadStock()
    {
        const string name = "10876-fillet-ledge-convex-and-concave-edges-at-bore-r0-5.bodies.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", name));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("A82574E69D507AAB95154C943B8E692FF6CAEC8AFA8C5214EF774C6B078E93B5");
        using var gzip = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var json = await JsonDocument.ParseAsync(gzip);
        return BrepConverter.FromSolidCoreRecord(json.RootElement.GetProperty("b255"));
    }
}
