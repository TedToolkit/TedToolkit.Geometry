// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's finite extent probes before edge refusal in solidcore-tess/src/mesher/{mod,size,edges}.rs.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class AvailableWireSizingEvidenceTests
{
    private const int SourceEdge = 3;
    private const int GoodWire = 12;
    private const int BadWire = 13;
    private const double Chord = .01;
    private const double Length = 10.3125;
    private static readonly Coordinate3 GoodStart = new(0, 6.125, 4.125);
    private static readonly Coordinate3 GoodEnd = GoodStart with { X = Length };

    [Test]
    [Arguments(1d, 0d, 5)]
    [Arguments(.5d, .5d, 5)]
    [Arguments(0d, double.PositiveInfinity, 6)]
    public async Task Should_use_finite_original_extent_probes_of_a_refused_line(double start, double end, int expected)
    {
        var stock = ReadStock();
        var source = BrepConverter.ToKernel(stock, validateTopology: true);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(stock.Edges[SourceEdge].Curve).IsEqualTo(new SegmentRecord(new(10, 6, 4), new(0, 6, 4)));
        var healthy = WithWires(stock, Good(stock));
        healthy.ValidateTopology(requireMatchingTrimParameters: true);
        var rejected = stock.Edges[SourceEdge] with { Start = start, End = end, Uses = [] };
        var input = WithWires(stock, Good(stock), rejected);
        var samples = ExtentSamples(healthy).ToArray();
        var sourceProbes = LineQuartiles(rejected).ToArray();
        await Assert.That(sourceProbes.Length).IsEqualTo(double.IsFinite(end) ? 3 : 0);
        await Assert.That(ExpectedNodes(samples)).IsEqualTo(6);
        await Assert.That(ExpectedNodes(samples.Concat(sourceProbes))).IsEqualTo(expected);

        var settings = new BrepTessellationOptions(Chord) { UseFaceSizing = true };
        var clean = BrepTessellator.TessellateAvailable(healthy, settings);
        var direct = BrepTessellator.TessellateAvailable(input, settings);
        var prepared = BrepTessellator.PrepareAvailable(input, settings).Evaluate();
        await Assert.That(clean.EdgeVertices[GoodWire].Length).IsEqualTo(6);
        await Assert.That(clean.UnsampledEdges.IsEmpty).IsTrue();
        await Assert.That(prepared.Vertices.SequenceEqual(direct.Vertices)).IsTrue();
        await Assert.That(prepared.Triangles.SequenceEqual(direct.Triangles)).IsTrue();
        await Assert.That(prepared.EdgeVertices.Zip(direct.EdgeVertices).All(pair => pair.First.SequenceEqual(pair.Second))).IsTrue();
        await Assert.That(prepared.UnsampledEdges.SequenceEqual(direct.UnsampledEdges)).IsTrue();
        foreach (var mesh in new[] { direct, prepared })
        {
            await Assert.That(mesh.EdgeVertices.Length).IsEqualTo(BadWire + 1);
            var nodes = mesh.EdgeVertices[GoodWire];
            await Assert.That(nodes.Length).IsEqualTo(expected);
            await Assert.That(mesh.Vertices[nodes[0]]).IsEqualTo(GoodStart);
            await Assert.That(mesh.Vertices[nodes[^1]]).IsEqualTo(GoodEnd);
            for (var i = 0; i < nodes.Length; i++)
            {
                var station = mesh.Vertices[nodes[i]];
                await Assert.That(station.X).IsEqualTo(Length * i / (nodes.Length - 1)).Within(1e-12);
                await Assert.That((station.Y, station.Z)).IsEqualTo((GoodStart.Y, GoodStart.Z));
            }
            await Assert.That(mesh.EdgeVertices[BadWire].IsEmpty).IsTrue();
            var omitting = mesh.UnsampledEdges.Single();
            await Assert.That(omitting.Edge).IsEqualTo(BadWire);
            await Assert.That(omitting.Reason).Contains("must be finite and increasing");
            await Assert.That(mesh.EdgeFaces[GoodWire].IsEmpty && mesh.EdgeFaces[BadWire].IsEmpty).IsTrue();
            await Assert.That(mesh.UnmeshedFaces.IsEmpty).IsTrue();
            await Assert.That(mesh.Triangles.SequenceEqual(clean.Triangles)).IsTrue();
            await Assert.That(mesh.CountFacesWithTriangles()).IsEqualTo(6);
            await Assert.That(mesh.IsManifoldSolid()).IsTrue();
            await Assert.That(mesh.GetSurfaceArea()).IsEqualTo(248d).Within(1e-9);
            await Assert.That(mesh.GetSignedVolume()).IsEqualTo(240d).Within(1e-9);
        }
    }

    [Test]
    public async Task Should_keep_the_strict_shared_edge_and_quality_wire_refusal_paths()
    {
        var stock = ReadStock();
        var originalEdge = stock.Edges[SourceEdge];
        var descending = originalEdge with { Start = 1, End = 0 };
        var independent = WithWires(stock, Good(stock), descending with { Uses = [] });
        var healthy = WithWires(stock, Good(stock));
        var attached = healthy with { Edges = healthy.Edges.SetItem(SourceEdge, descending) };
        var ownerIds = originalEdge.Uses!.Value.Select(use => use.Face).Order().ToArray();
        var settings = new BrepTessellationOptions(Chord) { UseFaceSizing = true };
        var specification = new BrepMeshSpecification(Chord);
        var modelSize = Math.Sqrt(152);
        foreach (var mesh in new[] { BrepTessellator.TessellateAvailable(attached, settings),
                     BrepTessellator.PrepareAvailable(attached, settings).Evaluate() })
        {
            await Assert.That(mesh.EdgeVertices[SourceEdge].IsEmpty).IsTrue();
            await Assert.That(mesh.UnmeshedFaces.Select(face => face.Face).SequenceEqual(ownerIds)).IsTrue();
            await Assert.That(mesh.UnmeshedFaces.All(face => face.Edge == SourceEdge)).IsTrue();
            await Assert.That(mesh.UnsampledEdges.IsEmpty).IsTrue();
            await Assert.That(mesh.CountFacesWithTriangles()).IsEqualTo(4);
        }
        await Assert.That(() => BrepTessellator.TessellateAll(independent, settings)).Throws<ArgumentException>();
        await Assert.That(() => BrepTessellator.CreateMesh(attached, specification, modelSize)).Throws<ArgumentException>();
        var quality = BrepTessellator.PrepareQualityMesh(independent, specification, modelSize).Evaluate();
        await Assert.That(quality.EdgeVertices[GoodWire].Length).IsEqualTo(5);
        await Assert.That(quality.EdgeVertices[BadWire].IsEmpty).IsTrue();
        await Assert.That(quality.UnsampledEdges.Single().Edge).IsEqualTo(BadWire);
        await Assert.That(quality.IsManifoldSolid()).IsTrue();
        await Assert.That(quality.GetSignedVolume()).IsEqualTo(240d).Within(1e-9);
    }

    private static EdgeRecord Good(BrepRecord stock) => new(new SegmentRecord(GoodStart, GoodEnd), 0, 1,
        stock.Vertices.Length, stock.Vertices.Length + 1, false, null) { Uses = [] };

    private static BrepRecord WithWires(BrepRecord stock, params EdgeRecord[] wires)
    {
        var exterior = Enumerable.Range(0, stock.Regions.Length).Single(i => stock.Regions[i].IsExterior);
        return stock with
        {
            Vertices = [.. stock.Vertices, new(GoodStart, null), new(GoodEnd, null)],
            Edges = [.. stock.Edges, .. wires],
            Shells = [.. stock.Shells, new ShellRecord([], [.. Enumerable.Range(GoodWire, wires.Length)])],
            Regions = stock.Regions.SetItem(exterior, stock.Regions[exterior] with
            {
                Shells = [.. stock.Regions[exterior].Shells, new(stock.Shells.Length, false)],
            }),
        };
    }

    private static IEnumerable<Coordinate3> ExtentSamples(BrepRecord record) =>
        record.Vertices.Select(vertex => vertex.Point).Concat(record.Edges.SelectMany(LineQuartiles));

    private static IEnumerable<Coordinate3> LineQuartiles(EdgeRecord edge)
    {
        if (edge.Curve is not SegmentRecord line)
            throw new InvalidDataException("The saved box sizing witness requires bare line carriers.");
        for (var i = 1; i < 4; i++)
        {
            var t = edge.Start + (edge.End - edge.Start) * i / 4;
            if (double.IsFinite(t))
                yield return new(double.Lerp(line.Start.X, line.End.X, t), double.Lerp(line.Start.Y, line.End.Y, t),
                    double.Lerp(line.Start.Z, line.End.Z, t));
        }
    }

    private static int ExpectedNodes(IEnumerable<Coordinate3> values)
    {
        var points = values.ToArray();
        var center = new Coordinate3(points.Average(p => p.X), points.Average(p => p.Y), points.Average(p => p.Z));
        var extent = 2 * points.Max(p => new Vector3d(p.X - center.X, p.Y - center.Y, p.Z - center.Z).Length);
        return 1 + (int)Math.Ceiling(Length / Math.Max(Chord, extent * .2));
    }

    private static BrepRecord ReadStock()
    {
        const string hash = "6934EA2B26B3D1B0B3F0224615FF3A93E51368D593558F031004A5ACFF52FDDB";
        using var input = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", "box_10x6x4.json.gz"));
        if (System.Convert.ToHexString(SHA256.HashData(input)) != hash)
            throw new InvalidDataException("The Tess box differs from the pin.");
        input.Position = 0;
        using var zip = new GZipStream(input, CompressionMode.Decompress);
        using var document = JsonDocument.Parse(zip);
        return BrepConverter.FromSolidCoreRecord(document.RootElement);
    }
}
