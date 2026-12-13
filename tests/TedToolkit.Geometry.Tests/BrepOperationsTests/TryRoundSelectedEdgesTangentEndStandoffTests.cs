// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Uses the archived stock and analytic volume in SolidCore #20421.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TryRoundSelectedEdgesTangentEndStandoffTests
{
    /// <summary>Rounds both ends of a circular boss-root pair while extending the original cylinder generator.</summary>
    [Test]
    public async Task Should_round_the_paired_boss_root_when_one_end_is_inside_its_tangent_plane()
    {
        const string name = "20421-round-ending-on-a-side-a-hair-inside-its-cylinders-tangent-plane.bodies.json.gz";
        const double expectedVolume = 49687.360001906;
        const double relativeVolumeTolerance = 1e-9;
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", name));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("4925E2682DE9548A4CCDB8B51DA42A7DCF035231619985D8689E909FC2A84ECE");
        using var compressed = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var archive = await JsonDocument.ParseAsync(compressed);
        var stock = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b12"));
        stock.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(stock, validateTopology: true);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var snapshot = JsonSerializer.Serialize(stock);

        BrepEdgeId generatorId = new(1);
        BrepVertexId farId = new(1);
        BrepFaceId cylinderId = new(1);
        BrepFaceId insideCapId = new(3);
        BrepFaceId tangentCapId = new(6);
        var generator = source.GetEdge(generatorId);
        var basis = generator.NativeLineBasis ?? (generator.Curve is LineSegment3d line
            ? line : throw new InvalidOperationException("The archived generator requires an affine line carrier."));
        var far = source.GetVertex(farId);
        await Assert.That(generator.StartVertex == farId && generator.Interval == new ParameterInterval(0, 1)).IsTrue();
        await Assert.That(source.GetRadialEdgeUses(generatorId).ToArray().Select(use => use.Face).ToArray())
            .IsEquivalentTo(new[] { cylinderId, insideCapId });

        var accepted = BrepOperations.TryRoundSelectedEdges(stock, [new(new(4), 2), new(new(2), 2)], out var rounded, out var made);
        await Assert.That(accepted).IsTrue();
        var portable = rounded ?? throw new InvalidOperationException("The paired round must return a solid.");
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(portable, validateTopology: true);

        // The near end moves by the round radius in the original affine clock.
        // At the far end the archived vertex remains slightly off the carrier.
        var held = result.GetEdge(generatorId);
        var expectedClock = new ParameterInterval(generator.Interval.Min, generator.Interval.Max + 2 / basis.End.OffsetFrom(basis.Start).Length);
        await Assert.That(held.StartVertex == farId).IsTrue();
        await Assert.That(result.GetVertex(farId).Point).IsEqualTo(far.Point);
        await Assert.That(result.GetVertex(farId).Tolerance).IsEqualTo(far.Tolerance);
        await Assert.That(held.Interval.Min).IsEqualTo(expectedClock.Min);
        await Assert.That(held.Interval.Max).IsEqualTo(expectedClock.Max).Within(1e-10);
        await Assert.That(held.NativeLineBasis == basis).IsTrue();
        var expectedCarrier = basis.ToBSplineCurve(held.Interval);
        var carrierProved = held.Curve.TryBoundCorrespondenceGap(held.Interval, expectedCarrier, held.Interval, out var carrierGap);
        await Assert.That(carrierProved && carrierGap <= 1e-9).IsTrue();
        await Assert.That(result.GetRadialEdgeUses(generatorId).ToArray().Select(use => use.Face).ToArray())
            .IsEquivalentTo(new[] { cylinderId, insideCapId });
        await Assert.That(result.GetFace(cylinderId).SurfaceLabel).IsEqualTo(source.GetFace(cylinderId).SurfaceLabel);
        var cap = result.GetFace(insideCapId).Plane!;
        var originalCap = source.GetFace(insideCapId).Plane!;
        await Assert.That(cap.Origin).IsEqualTo(originalCap.Origin);
        await Assert.That(cap.AxisU).IsEqualTo(originalCap.AxisU);
        await Assert.That(cap.AxisV).IsEqualTo(originalCap.AxisV);

        var full = result.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((9, 20, 13));
        await Assert.That(result.GetVolume(1e-10)).IsEqualTo(expectedVolume).Within(expectedVolume * relativeVolumeTolerance);
        await Assert.That(made.Length).IsEqualTo(2);
        await Assert.That(result.GetFaceEdgeIds(made[0]).Intersect(result.GetFaceEdgeIds(tangentCapId)).Count()).IsEqualTo(1);
        await Assert.That(result.GetFaceEdgeIds(made[1]).Intersect(result.GetFaceEdgeIds(insideCapId)).Count()).IsEqualTo(1);
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(snapshot);
    }
}
