// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Replays the trimmed offset sheet from SolidCore's issue_2111_offset_patch_sheet_gaps.rs.

using System.Collections.Immutable;
using System.Security.Cryptography;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class NativeTrimmedSplineOffsetTests
{
    /// <summary>Offsets the native spline sheet with clean lamina edges, shared endpoints and original entity tolerances.</summary>
    [Test]
    [Arguments(.5, false)]
    [Arguments(.75, false)]
    [Arguments(-.75, false)]
    [Arguments(1.0, false)]
    [Arguments(1.5, false)]
    [Arguments(-1.5, false)]
    [Arguments(.5, true)]
    public async Task Should_preserve_trimmed_lamina_corners_when_offsetting_a_spline_sheet(double distance, bool variedZones)
    {
        const string hash = "100C8D860F9B43D313DCDF6E8D0A3A45A652C3365E920CA471977D2C695C9184";
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "issue2111_patch_sheet.smb");
        var bytes = await File.ReadAllBytesAsync(path);
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes))).IsEqualTo(hash);
        var record = BrepConverter.ToRecordWithRadialUses(LegacyBrepFileReader.Read(bytes, LegacyDatabaseEncoding.Ascii));
        if (variedZones)
        {
            record = record with
            {
                Edges = record.Edges.Select((edge, i) => edge with { Tolerance = 5e-5 + 1e-6 * i }).ToImmutableArray(),
                Vertices = record.Vertices.Select((vertex, i) => vertex with { Tolerance = 1e-4 + 1e-5 * i }).ToImmutableArray(),
            };
        }
        var source = BrepConverter.ToKernel(record, validateTopology: true);
        var moved = BrepOperations.OffsetSurfaces(record, [new(0)], distance, source.Tolerance);
        moved.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(moved.Body, validateTopology: true);
        await Assert.That(moved.IsClosed).IsFalse();
        await Assert.That(moved.OpenEdges.Length).IsEqualTo(4);
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((1, 4, 4));
        var full = result.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));

        var originalVertices = source.Vertices.ToArray();
        var sourceOfVertex = new int[result.Vertices.Length];
        for (var i = 0; i < sourceOfVertex.Length; i++)
        {
            var vertex = result.GetVertex(new(i));
            var neighbors = originalVertices.Select((original, j) => (Id: j, Gap: vertex.Point.OffsetFrom(original.Point).Length))
                .OrderBy(candidate => candidate.Gap).ToArray();
            await Assert.That(neighbors[0].Gap).IsEqualTo(Math.Abs(distance)).Within(1e-4);
            await Assert.That(neighbors[1].Gap).IsGreaterThan(Math.Abs(distance) + 1e-3);
            sourceOfVertex[i] = neighbors[0].Id;
            if (variedZones)
                await Assert.That(vertex.Tolerance).IsEqualTo(originalVertices[neighbors[0].Id].Tolerance);
        }
        await Assert.That(sourceOfVertex.Distinct().Count()).IsEqualTo(4);

        var originalEdges = source.Edges.ToArray();
        foreach (var edge in result.Edges.ToArray())
        {
            var start = edge.StartVertex!.Value;
            var end = edge.EndVertex!.Value;
            var original = originalEdges.Single(candidate =>
                candidate.StartVertex is { } a && candidate.EndVertex is { } b &&
                (a.Index == sourceOfVertex[start.Index] && b.Index == sourceOfVertex[end.Index] ||
                 b.Index == sourceOfVertex[start.Index] && a.Index == sourceOfVertex[end.Index]));
            await Assert.That(edge.Interval).IsEqualTo(original.Interval);
            if (variedZones)
                await Assert.That(edge.Tolerance).IsEqualTo(original.Tolerance);
            var from = edge.Curve.Evaluate(edge.Interval.Min, SplineKnotSide.Right);
            var to = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
            await Assert.That(from.OffsetFrom(result.GetVertex(start).Point).Length).IsEqualTo(0).Within(1e-12);
            await Assert.That(to.OffsetFrom(result.GetVertex(end).Point).Length).IsEqualTo(0).Within(1e-12);
        }
        if (!variedZones)
        {
            await Assert.That(moved.Body.Vertices.Min(vertex => vertex.Tolerance)).IsGreaterThanOrEqualTo(record.Vertices.Min(vertex => vertex.Tolerance));
            await Assert.That(moved.Body.Edges.Min(edge => edge.Tolerance)).IsGreaterThanOrEqualTo(record.Edges.Min(edge => edge.Tolerance));
        }
    }
}
