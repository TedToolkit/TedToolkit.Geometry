// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/test_corpus.rs for managed regression tests.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class OpsTestCorpus
{
    internal sealed record Measured(double Volume, double Area, (int Faces, int Edges, int Vertices) Counts);
    private readonly JsonElement _records;
    internal JsonElement Entry { get; }

    private OpsTestCorpus(JsonElement entry, JsonElement records) => (Entry, _records) = (entry, records);

    internal static OpsTestCorpus Open(string name, string entrySha, string archiveSha)
    {
        var entry = ReadEntry(name, entrySha);
        var archive = entry.GetProperty("records").GetString();
        if (archive is null || archive != name + ".bodies.json.gz")
            throw new InvalidDataException($"Unexpected corpus manifest for {name}.");
        using var input = new MemoryStream(Read(archive, archiveSha));
        using var gzip = new GZipStream(input, CompressionMode.Decompress);
        using var records = JsonDocument.Parse(gzip);
        return new(entry, records.RootElement.Clone());
    }

    internal static JsonElement ReadEntry(string name, string sha)
    {
        using var entry = JsonDocument.Parse(Read(name + ".json", sha, isText: true));
        if (entry.RootElement.GetProperty("case").GetString() != name)
            throw new InvalidDataException($"Unexpected corpus manifest for {name}.");
        return entry.RootElement.Clone();
    }

    private static byte[] Read(string file, string sha, bool isText = false)
    {
        var bytes = File.ReadAllBytes(Path.Combine(AppContext.BaseDirectory, "Reference", file));
        var actualHash = isText ? TextFixture.ComputeSha256(bytes) : System.Convert.ToHexString(SHA256.HashData(bytes));
        if (actualHash != sha)
            throw new InvalidDataException($"Incorrect SHA-256 for {file}.");
        return bytes;
    }

    internal (Brep Body, BrepRecordOrder Order) Operand(string name)
    {
        var trusted = Entry.GetProperty("bodies").GetProperty(name).GetProperty("trusted").GetBoolean();
        return Import(BrepConverter.FromSolidCoreRecord(_records.GetProperty(name)), trusted);
    }

    internal static (Brep Body, BrepRecordOrder Order) Import(BrepRecord record, bool trusted)
    {
        const string orderLost = "the healer changed the record's topology, so its record order is not known";
        const string unsupportedOperand = "The corpus healer can preserve record order only for an unsplit axis-aligned box.";
        var (body, order) = BrepConverter.ToKernelWithOrder(record, validateTopology: true);
        if (trusted)
            return (body, order);
        // The pinned convert regressions cover planar straight-sided solids here.
        // Run the supported healer stages and retain order only when every original entity survives.
        if (!record.Faces.All(face => face.Plane is not null && face.Surface is null)
            || !record.Edges.All(edge => edge.Curve is SegmentRecord) || !body.IsManifoldSolid)
            throw new NotSupportedException(unsupportedOperand);
        var degenerate = body.RepairDegenerateEdges();
        if (!degenerate.Edits.IsEmpty)
            throw new NotSupportedException(orderLost);
        if (!degenerate.RefusedEdges.IsEmpty)
            throw new InvalidDataException("The degenerate-edge healer refused an edge.");
        var coincident = degenerate.Body.MergeHealingCoincidentVertices();
        if (!coincident.Merges.IsEmpty)
            throw new NotSupportedException(orderLost);
        if (!coincident.Refusals.IsEmpty)
            throw new InvalidDataException("The coincident-vertex healer refused a vertex pair.");
        if (!IsUnsplitBox(record))
            throw new NotSupportedException(unsupportedOperand);
        var normalized = coincident.Body.NormalizeHealingTolerances().Body;
        if (!normalized.CheckBrep(BrepValidationLevel.Full).IsValid || !normalized.CheckOutwardSolid().IsOutward)
            throw new InvalidDataException("The healed operand failed its solid checks.");
        return (normalized, order);
    }

    private static bool IsUnsplitBox(BrepRecord r)
    {
        if (r.Faces.Length != 6 || r.Loops.Length != 6 || r.Edges.Length != 12 || r.Vertices.Length != 8 ||
            r.Shells.Length != 1 || r.Regions.Length != 2 || !r.Shells[0].WireEdges.IsEmpty || r.Shells[0].Vertex is not null)
            return false;
        var corners = r.Vertices.Select(v => v.Point).ToHashSet();
        if (corners.Count != 8 || corners.Select(p => p.X).Distinct().Count() != 2 ||
            corners.Select(p => p.Y).Distinct().Count() != 2 || corners.Select(p => p.Z).Distinct().Count() != 2)
            return false;
        var sides = new HashSet<(int Axis, double Coordinate)>();
        var segments = new HashSet<(int First, int Last)>();
        foreach (var edge in r.Edges)
        {
            if (edge.StartVertex is not int s || edge.EndVertex is not int t ||
                edge.Curve is not SegmentRecord line || edge.Start != 0 || edge.End != 1 ||
                line.Start != r.Vertices[s].Point || line.End != r.Vertices[t].Point ||
                !segments.Add((Math.Min(s, t), Math.Max(s, t))))
                return false;
            int changes = (line.Start.X != line.End.X ? 1 : 0) + (line.Start.Y != line.End.Y ? 1 : 0) + (line.Start.Z != line.End.Z ? 1 : 0);
            if (changes != 1)
                return false;
        }
        foreach (var face in r.Faces)
        {
            if (face.Plane is not PlaneSurfaceRecord plane || face.Loops.Length != 1)
                return false;
            var trims = r.Loops[face.Loops[0]].Trims;
            if (trims.Length != 4 || trims.Any(t => t.Edge is null || t.ParameterCurve is not SegmentRecord))
                return false;
            var lines = trims.Select(t => (SegmentRecord)r.Edges[t.Edge!.Value].Curve);
            var points = lines.SelectMany(line => new[] { line.Start, line.End }).Distinct().ToArray();
            if (points.Length != 4)
                return false;
            if (plane.AxisU.X == 0 && plane.AxisV.X == 0 && points.All(p => p.X == plane.Origin.X))
                sides.Add((0, plane.Origin.X));
            else if (plane.AxisU.Y == 0 && plane.AxisV.Y == 0 && points.All(p => p.Y == plane.Origin.Y))
                sides.Add((1, plane.Origin.Y));
            else if (plane.AxisU.Z == 0 && plane.AxisV.Z == 0 && points.All(p => p.Z == plane.Origin.Z))
                sides.Add((2, plane.Origin.Z));
            else
                return false;
        }
        return sides.Count == 6;
    }

    internal static Measured Rig(JsonElement entry)
    {
        var rig = entry.GetProperty("rig");
        if (rig.GetProperty("status").GetString() != "pass")
            throw new InvalidDataException("The kernel rig did not pass this case.");
        var measured = rig.GetProperty("measured");
        if (measured.ValueKind != JsonValueKind.Object)
            throw new InvalidDataException("The kernel rig did not record a measurement for this case.");
        return new(measured.GetProperty("volume_mm3").GetDouble(), measured.GetProperty("area_mm2").GetDouble(),
            Counts(measured));
    }

    internal static (int Faces, int Edges, int Vertices) RawCounts(JsonElement entry) =>
        Counts(entry.GetProperty("outcome").GetProperty("raw_counts"));

    private static (int, int, int) Counts(JsonElement counts) => (checked((int)counts.GetProperty("faces").GetUInt32()),
        checked((int)counts.GetProperty("edges").GetUInt32()), checked((int)counts.GetProperty("vertices").GetUInt32()));
}
