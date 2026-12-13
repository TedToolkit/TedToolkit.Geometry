// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class DegenerateSplineSheetRoundTests
{
    private const double Reach = 2e-6;
    private const string NativeHash = "DE49134154A296AF64BEF9D6D45C1D111C0F0BA70B025566207DBEC041F430FF";

    /// <summary>Rounds the archived spline sheet from its original pole to the two retained north faces.</summary>
    [Test]
    public async Task Should_keep_the_open_sheet_with_a_degenerate_round_end()
    {
        var input = await ReadStock();
        var snapshot = JsonSerializer.Serialize(input);
        var accepted = BrepOperations.TryRoundSelectedEdges(input, [new(new(2), .5)], out var result, out var faces);
        await Assert.That(accepted).IsTrue();
        await Assert.That(faces.Select(id => id.Index).SequenceEqual([4])).IsTrue();
        var portable = result!;
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var sheet = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(sheet.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(sheet.IsManifoldSolid).IsFalse();
        await Assert.That(sheet.IsOrientedSheet).IsTrue();
        await Assert.That(sheet.GetMaterialCensus()).IsEqualTo((0, 0));
        await Assert.That((sheet.Faces.Length, sheet.Edges.Length, sheet.Vertices.Length)).IsEqualTo((5, 15, 11));
        await Assert.That(sheet.GetVertex(new(5)).Point).IsEqualTo(new Point3d(0, -5, 0));
        await Assert.That(sheet.GetVertex(new(1)).Point.OffsetFrom(new(0, .102715950874481, 4.796678211563847)).Length).IsLessThan(Reach);
        await Assert.That(sheet.GetVertex(new(9)).Point.OffsetFrom(new(-.340497759094711, 0, 4.342192226600282)).Length).IsLessThan(Reach);
        await Assert.That(sheet.GetVertex(new(10)).Point.OffsetFrom(new(.340497759094711, 0, 4.342192226600282)).Length).IsLessThan(Reach);

        for (var i = 0; i < input.Faces.Length; i++)
            await Assert.That(JsonSerializer.Serialize(portable.Faces[i])).IsEqualTo(JsonSerializer.Serialize(input.Faces[i]));
        foreach (var i in new[] { 0, 1, 4, 6, 7, 8, 10, 11 })
            await Assert.That(JsonSerializer.Serialize(portable.Edges[i] with { Uses = null }))
                .IsEqualTo(JsonSerializer.Serialize(input.Edges[i] with { Uses = null }));
        foreach (var i in new[] { 3, 5, 9 })
            await Assert.That(JsonSerializer.Serialize(portable.Edges[i].Curve)).IsEqualTo(JsonSerializer.Serialize(input.Edges[i].Curve));
        await Assert.That(portable.Edges[3].End).IsEqualTo(.9319004481810578).Within(1e-10);
        await Assert.That(portable.Edges[5].Start).IsEqualTo(.02054319017489617).Within(1e-10);
        await Assert.That(portable.Edges[9].Start).IsEqualTo(.06809955181894215).Within(1e-10);
        foreach (var i in new[] { 2, 12, 13, 14 })
            await Assert.That(sheet.TryBoundEdgeTrimGap(new(i), Reach, out var gap) && gap <= Reach).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    /// <summary>Uses the reversed primary side of the retained sheet when orienting the new round.</summary>
    [Test]
    public async Task Should_orient_the_new_face_with_reversed_primary_sides()
    {
        var archive = await ReadStock();
        var input = archive with
        {
            Faces = [.. archive.Faces.Select(face => face with { FirstSideIsReversed = !face.FirstSideIsReversed })],
            Shells = [.. archive.Shells.Select(shell => shell with
            {
                Faces = [.. shell.Faces.Select(side => side with { IsReversed = !side.IsReversed })],
            })],
            Edges = [.. archive.Edges.Select(edge => edge with { Uses = null })],
        };
        var reversed = BrepConverter.ToKernel(input, validateTopology: true);
        await Assert.That(reversed.IsOrientedSheet).IsTrue();
        var accepted = BrepOperations.TryRoundSelectedEdges(input, [new(new(2), .5)], out var result, out var faces);
        await Assert.That(accepted).IsTrue();
        result!.ValidateTopology(requireMatchingTrimParameters: true);
        var sheet = BrepConverter.ToKernel(result!, validateTopology: true);
        await Assert.That(sheet.IsOrientedSheet).IsTrue();
        await Assert.That(sheet.GetFace(faces[0]).FirstSideIsReversed).IsTrue();
        for (var i = 0; i < reversed.Faces.Length; i++)
            await Assert.That(sheet.Faces[i].FirstSideIsReversed).IsEqualTo(reversed.Faces[i].FirstSideIsReversed);
    }

    /// <summary>Refuses a different radius on the archived sheet and preserves the input.</summary>
    [Test]
    public async Task Should_refuse_a_radius_outside_the_certified_sheet_family()
    {
        var input = await ReadStock();
        var snapshot = JsonSerializer.Serialize(input);
        var accepted = BrepOperations.TryRoundSelectedEdges(input, [new(new(2), .75)], out var result, out var faces);
        await Assert.That(accepted).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(faces.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    private static async Task<BrepRecord> ReadStock()
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "degenerate_sheet_round_end.solidcore.smb");
        var bytes = await File.ReadAllBytesAsync(path);
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes))).IsEqualTo(NativeHash);
        return BrepConverter.ToRecordWithRadialUses(LegacyBrepFileReader.Read(bytes, LegacyDatabaseEncoding.Ascii));
    }
}
