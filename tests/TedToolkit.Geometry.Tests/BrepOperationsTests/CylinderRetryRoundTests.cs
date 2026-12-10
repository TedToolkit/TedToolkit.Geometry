// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Replays the two successful b27 retries in solidcore-ops/tests/tangent_rollover.rs.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class CylinderRetryRoundTests
{
    /// <summary>Rounds the archived edge through both support branches, closes its oblique ends, and publishes all four generated faces.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_build_the_archived_rollover_at_the_named_retry_and_at_one_point_ninety_four(bool namedRetry)
    {
        var operand = await ReadStock();
        var source = BrepConverter.ToKernel(operand, validateTopology: true);
        var radius = namedRetry ? (2415 - Math.Sqrt(4_131_729)) / 196 - .01 : 1.94;
        var before = source.GetVolume(1e-9);
        var ok = BrepOperations.TryRoundSelectedEdgesWithRefusal(operand, [new(new(28), radius)],
            out var output, out var added, out var refusal);
        await Assert.That(ok).IsTrue();
        await Assert.That(refusal is null).IsTrue();
        await Assert.That(added.Length).IsEqualTo(4);
        await Assert.That(added.SequenceEqual(added.OrderBy(id => id.Index))).IsTrue();
        output!.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(output, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        var after = result.GetVolume(1e-9);
        await Assert.That(after).IsGreaterThan(0).And.IsLessThan(before);

        var newFaces = added.Select(result.GetFace).ToArray();
        await Assert.That(newFaces.Count(face => face.ProceduralBlend is not null)).IsEqualTo(2);
        await Assert.That(newFaces.Count(face => face.Plane is not null)).IsEqualTo(2);
        var fresh = added.ToHashSet();
        var shared = new HashSet<BrepEdgeId>();
        var railOwners = new List<BrepFace>();
        foreach (var id in added)
        {
            var face = result.GetFace(id);
            await Assert.That(face.Loops.Length).IsEqualTo(1);
            await Assert.That(result.GetLoop(face.Loops[0]).Edges.Length)
                .IsEqualTo(face.Plane is null ? 4 : 3);
            foreach (var edge in result.GetFaceEdgeIds(id))
            {
                var uses = result.GetRadialEdgeUses(edge).ToArray();
                await Assert.That(uses.Length).IsEqualTo(2);
                var other = uses.Single(use => use.Face != id).Face;
                if (fresh.Contains(other))
                    shared.Add(edge);
                else if (face.ProceduralBlend is not null)
                    railOwners.Add(result.GetFace(other));
                await Assert.That(result.TryBoundEdgeTrimGap(edge, 1e-6, out _)).IsTrue();
            }
        }

        await Assert.That(shared.Count).IsEqualTo(3);
        await Assert.That(railOwners.Count).IsEqualTo(4);
        await Assert.That(railOwners.Count(face => face.SurfaceLabel is CylinderFaceLabel)).IsEqualTo(1);
        await Assert.That(railOwners.Count(face => face.SurfaceLabel is SphereFaceLabel)).IsEqualTo(2);
        await Assert.That(railOwners.Count(face => face.Plane is not null)).IsEqualTo(1);
        await Assert.That((operand.Faces.Length, operand.Edges.Length, operand.Vertices.Length)).IsEqualTo((12, 29, 19));
    }

    private static async Task<BrepRecord> ReadStock()
    {
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", "atomic_seed2_b27.bodies.json.gz"));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("9FE37A98C25DC56A4BEEF9DA0952286526E8AE5645C3B547D7D0CC32682CF486");
        using var compressed = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var json = await JsonDocument.ParseAsync(compressed);
        return BrepConverter.FromSolidCoreRecord(json.RootElement.GetProperty("b27"));
    }
}
