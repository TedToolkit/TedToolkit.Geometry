using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class MaterialPartTests
{
    private const string Fixture = "material_parts";
    private const string Reference = "TEDTOOLKIT_MATERIAL_PARTS_REFERENCE";

    [Test]
    [Arguments("stock", 448d)]
    [Arguments("island", 8d)]
    [Arguments("nested", 456d)]
    [Arguments("nested-reversed", 456d)]
    [Arguments("empty", 0d)]
    [Arguments("owned-lower", null)]
    public async Task Should_match_native_material_parts_and_keep_incidence(string name, double? volume)
    {
        var (json, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, name == "owned-lower" ? "owned-body" : "nested-body");
        var source = SolidCoreBrepReference.ReadMaterialBody(json, includeRadialUses: true);
        int[] regions = name switch
        {
            "island" => [2],
            "nested" => [1, 2],
            "nested-reversed" => [2, 1],
            "empty" => [],
            _ => [1],
        };
        source.ValidateTopology(requireMatchingTrimParameters: true);

        var result = source.ExtractMaterialRegions(regions);

        if (regions.Length == 0)
        {
            await CompareEmpty(result, native[name], source.Tolerance);
            return;
        }
        await Compare(result, [source], native[name]);
        if (volume is double expected)
            await Assert.That(BrepOperations.Measure(result.Record).Volume).IsEqualTo(expected).Within(1e-8);
        if (name == "owned-lower")
        {
            await Assert.That(result.Record.Shells.Count(shell => shell.Vertex.HasValue)).IsEqualTo(1);
            await Assert.That(result.Record.Shells.Count(shell => !shell.WireEdges.IsEmpty)).IsEqualTo(1);
            await Assert.That(result.Record.Shells.Count(shell => shell.Faces is { Length: 2 } sides &&
                sides[0].Face == sides[1].Face && sides[0].IsReversed != sides[1].IsReversed)).IsEqualTo(1);
        }
    }

    [Test]
    [Arguments("compound")]
    [Arguments("compound-reversed")]
    [Arguments("compound-empty")]
    [Arguments("compound-wire-only")]
    public async Task Should_match_native_compounds_and_flatten_source_indices(string name)
    {
        var native = await SolidCoreReference.ReadObservations(Fixture, Reference);
        string[] names = name switch
        {
            "compound" => ["wire-body", "stock-body", "apart-body"],
            "compound-reversed" => ["apart-body", "stock-body", "wire-body"],
            "compound-wire-only" => ["wire-body"],
            _ => [],
        };
        var inputs = new List<BrepRecord>();
        foreach (var key in names)
        {
            var (json, _) = await SolidCoreReference.ReadRecord(Fixture, Reference, key);
            inputs.Add(SolidCoreBrepReference.ReadMaterialBody(json, includeRadialUses: true));
        }

        var result = BrepRecord.CreateMaterialCompound(inputs);

        if (names.Length <= 1)
        {
            await CompareEmpty(result, native[name], inputs.SingleOrDefault()?.Tolerance);
            return;
        }
        await Compare(result, inputs, native[name]);
        await Assert.That(result.Record.Shells.All(shell => shell.WireEdges.IsEmpty)).IsTrue();
        await Assert.That(BrepOperations.Measure(result.Record).Volume).IsEqualTo(472d).Within(1e-8);
    }

    [Test]
    public async Task Should_refuse_native_invalid_material_selections()
    {
        var (json, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, "nested-body");
        var source = SolidCoreBrepReference.ReadMaterialBody(json, includeRadialUses: true);
        var cavity = Enumerable.Range(0, source.Regions.Length).Single(i => source.Regions[i].IsVoid);
        int[][] invalid = [[0], [cavity], [1, 1], [99]];
        for (var i = 0; i < invalid.Length; i++)
        {
            await Assert.That(native["invalid-selections"][i]).IsEqualTo(1d);
            await Assert.That(() => source.ExtractMaterialRegions(invalid[i])).Throws<ArgumentException>();
        }
    }

    [Test]
    public async Task Should_remove_the_other_cells_uses_from_a_shared_edge()
    {
        var (json, _) = await SolidCoreReference.ReadRecord("record_queries", "TEDTOOLKIT_RECORD_QUERIES_REFERENCE", "edge-body");
        var source = SolidCoreBrepReference.ReadMaterialBody(json, includeRadialUses: true);
        var shared = Enumerable.Range(0, source.Edges.Length).Single(i => source.Edges[i].Uses is { Length: 4 });

        var first = source.ExtractMaterialRegions([1]);
        var both = source.ExtractMaterialRegions([1, 2]);

        await Assert.That(first.Record.Edges[first.SourceEdges.IndexOf(shared)].Uses!.Value.Length).IsEqualTo(2);
        await Assert.That(both.Record.Edges[both.SourceEdges.IndexOf(shared)].Uses!.Value.Length).IsEqualTo(4);
        await Assert.That(both.Record.GetMaterialRegionContacts().Single().Kind).IsEqualTo(MaterialContactKind.Edge);
        await Assert.That(BrepConverter.ToKernel(first.Record).IsManifoldSolid).IsTrue();
    }

    private static async Task Compare(BrepRecordPart part, IReadOnlyList<BrepRecord> inputs, double[] expected)
    {
        var record = part.Record;
        var position = 0;
        await Assert.That(record.Tolerance.GetValueOrDefault()).IsEqualTo(expected[position++] * .5);
        await Assert.That(record.Shells.Length).IsEqualTo(ReadInt());
        await Assert.That(record.Regions.Length).IsEqualTo(ReadInt());
        await Assert.That(record.Regions[0].IsExterior).IsTrue();
        foreach (var region in record.Regions)
        {
            await Assert.That(region.IsVoid).IsEqualTo(ReadInt() == 1);
            await Assert.That(region.Shells.Select(use => use.Shell).SequenceEqual(ReadIndices())).IsTrue();
        }
        await Assert.That(part.SourceFaces.SequenceEqual(ReadIndices())).IsTrue();
        await Assert.That(part.SourceEdges.Order().SequenceEqual(ReadIndices().Order())).IsTrue();
        await Assert.That(part.SourceVertices.Order().SequenceEqual(ReadIndices().Order())).IsTrue();
        var nativeVolume = expected[position++];
        if (nativeVolume >= 0)
            await Assert.That(BrepOperations.Measure(record).Volume).IsEqualTo(nativeVolume).Within(1e-8);
        await Assert.That(position).IsEqualTo(expected.Length);

        var faces = inputs.SelectMany(body => body.Faces).ToArray();
        var vertices = inputs.SelectMany(body => body.Vertices).ToArray();
        var edges = new List<(EdgeRecord Edge, int FaceOffset, int VertexOffset)>();
        var (faceOffset, vertexOffset) = (0, 0);
        foreach (var body in inputs)
        {
            edges.AddRange(body.Edges.Select(edge => (edge, faceOffset, vertexOffset)));
            faceOffset += body.Faces.Length;
            vertexOffset += body.Vertices.Length;
        }
        await Assert.That(record.Vertices.SequenceEqual(part.SourceVertices.Select(i => vertices[i]))).IsTrue();
        await Assert.That(record.Faces.Zip(part.SourceFaces).All(pair =>
            pair.First.Surface == faces[pair.Second].Surface && pair.First.Plane == faces[pair.Second].Plane)).IsTrue();
        var keptFaces = part.SourceFaces.Select((source, index) => (source, index)).ToDictionary(pair => pair.source, pair => pair.index);
        for (var index = 0; index < record.Edges.Length; index++)
        {
            var result = record.Edges[index];
            var (source, f0, v0) = edges[part.SourceEdges[index]];
            await Assert.That(result.Curve == source.Curve && result.Start == source.Start && result.End == source.End).IsTrue();
            await Assert.That(result.StartVertex is int start && part.SourceVertices[start] == source.StartVertex + v0).IsTrue();
            await Assert.That(result.EndVertex is int end && part.SourceVertices[end] == source.EndVertex + v0).IsTrue();
            var radial = source.Uses!.Value.Where(use => keptFaces.ContainsKey(use.Face + f0))
                .Select(use => use with { Face = keptFaces[use.Face + f0] }).ToArray();
            var cycle = result.Uses!.Value;
            await Assert.That(cycle.Length).IsEqualTo(radial.Length);
            if (!cycle.IsEmpty)
            {
                var anchor = Array.IndexOf(radial, cycle[0]);
                await Assert.That(anchor).IsGreaterThanOrEqualTo(0);
                await Assert.That(cycle.SequenceEqual(radial.Skip(anchor).Concat(radial.Take(anchor)))).IsTrue();
            }
        }

        var restored = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(JsonSerializer.Serialize(restored.CanonicalizeTopology())).IsEqualTo(JsonSerializer.Serialize(restored));

        int ReadInt() => (int)expected[position++];
        int[] ReadIndices() => Enumerable.Range(0, ReadInt()).Select(_ => ReadInt()).ToArray();
    }

    private static async Task CompareEmpty(BrepRecordPart result, double[] native, double? tolerance)
    {
        await Assert.That(native.SequenceEqual([1d])).IsTrue();
        result.Record.ValidateTopology();
        await Assert.That(result.Record.Regions.Single().IsExterior).IsTrue();
        await Assert.That(result.Record.Tolerance).IsEqualTo(tolerance);
        await Assert.That(result.Record.Shells.IsEmpty && result.SourceFaces.IsEmpty &&
            result.SourceEdges.IsEmpty && result.SourceVertices.IsEmpty).IsTrue();
    }
}
