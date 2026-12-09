using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class CanonicalPartTests
{
    /// <summary>Verifies the canonical maps, radial walk, and lower-dimensional forms of a compact part.</summary>
    [Test]
    public async Task Should_keep_reachable_shells_and_map_their_topology()
    {
        var source = SheetWireAndPointWithOrphan();
        var part = source.CreateCanonicalPart();
        var record = part.Record;

        // SolidCore solidcore-record/src/brep/part.rs::{canonical,renumbered} walks the backwards
        // face first for its edges, then the wire. Point loop and shell vertices follow the edges.
        await Assert.That(part.SourceFaces.SequenceEqual(new[] { 1 })).IsTrue();
        await Assert.That(part.SourceEdges.SequenceEqual(new[] { 7, 6, 5, 4, 8 })).IsTrue();
        await Assert.That(part.SourceVertices.SequenceEqual(new[] { 7, 4, 6, 5, 8, 9, 10, 11 })).IsTrue();
        await Assert.That(record.Faces.Length).IsEqualTo(1);
        await Assert.That(record.Edges.Length).IsEqualTo(5);
        await Assert.That(record.Vertices.Length).IsEqualTo(8);
        await Assert.That(record.Loops.Length).IsEqualTo(2);
        await Assert.That(record.Shells.Length).IsEqualTo(3);
        await Assert.That(record.Regions.Single().IsExterior).IsTrue();
        await Assert.That(record.Regions[0].Shells.SequenceEqual(new ShellUseRecord[] { new(0, false), new(1, false), new(2, false) }))
            .IsTrue();
        await Assert.That(record.Shells[0].WireEdges.Single()).IsEqualTo(4);
        await Assert.That(record.Shells[1].Faces.Single()).IsEqualTo(new FaceUseRecord(0, true));
        await Assert.That(record.Loops[1].Vertex.GetValueOrDefault(-1)).IsEqualTo(6);
        await Assert.That(record.Shells[2].Vertex.GetValueOrDefault(-1)).IsEqualTo(7);
        for (var index = 0; index < 4; index++)
            await Assert.That(record.Edges[index].Uses!.Value.Single()).IsEqualTo(new EdgeUseReferenceRecord(0, 0, 3 - index, false));
        await Assert.That(record.Edges[4].Uses is { IsEmpty: true }).IsTrue();
        await Assert.That(record.Tolerance).IsEqualTo(source.Tolerance);
        record.ValidateTopology(requireMatchingTrimParameters: true);

        var legacy = source.CanonicalizeTopology();
        await Assert.That(legacy.Faces.Length).IsEqualTo(2);
        await Assert.That(legacy.Shells[2].Vertex.GetValueOrDefault(-1)).IsEqualTo(11);
        await Assert.That(legacy.Edges.All(edge => edge.Uses is null)).IsTrue();
        await Assert.That(source.ExtractMaterialRegions(source.GetMaterialRegionIndices()).Record.Shells.IsEmpty).IsTrue();
    }

    /// <summary>Verifies that an unlisted point shell and a discarded face use cannot affect the retained wire.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_validate_wire_ownership_after_dropping_unreachable_topology(bool orphanUsesWire)
    {
        var source = SheetWireAndPointWithOrphan(Frame3d.Identity.Translate(new(2, 0, 0)));
        source = source with
        {
            Vertices = source.Vertices.Add(new(new(6, 6, 6), null) { Tolerance = 1e-7 }),
            Shells = source.Shells.Add(ShellRecord.FromVertex(12)),
        };
        if (orphanUsesWire)
        {
            // The orphan's first side is the retained wire, with the same endpoints and UV interval.
            // Join its two neighboring orphan edges to the wire's original vertex indices.
            var loop = source.Loops[0];
            source = source with
            {
                Edges = source.Edges.SetItem(1, source.Edges[1] with { StartVertex = 9 })
                    .SetItem(3, source.Edges[3] with { EndVertex = 8 })
                    .SetItem(8, source.Edges[8] with { Uses = [new(0, 0, 0, false)] }),
                Loops = source.Loops.SetItem(0, loop with { Trims = loop.Trims.SetItem(0, loop.Trims[0] with { Edge = 8 }) }),
            };
        }

        var part = source.CreateCanonicalPart();
        await Assert.That(part.SourceFaces.SequenceEqual(new[] { 1 })).IsTrue();
        await Assert.That(part.SourceEdges.SequenceEqual(new[] { 7, 6, 5, 4, 8 })).IsTrue();
        await Assert.That(part.SourceVertices.SequenceEqual(new[] { 7, 4, 6, 5, 8, 9, 10, 11 })).IsTrue();
        await Assert.That(part.Record.Shells.Length).IsEqualTo(3);
        var retainedWire = part.Record.Shells[0].WireEdges.Single();
        await Assert.That(retainedWire).IsEqualTo(4);
        await Assert.That(part.Record.Edges[retainedWire].Uses is { IsEmpty: true }).IsTrue();
        part.Record.ValidateTopology(requireMatchingTrimParameters: true);

        await Assert.That(() => source.CanonicalizeTopology()).Throws<ArgumentException>()
            .WithMessageMatching(orphanUsesWire ? "*wire edge cannot also be used by a face trim*" : "*unused shell*");
        if (orphanUsesWire)
        {
            var attached = source with
            {
                Shells = source.Shells.Add(new([new(0, false)], [])),
                Regions = [source.Regions[0] with { Shells = source.Regions[0].Shells.Add(new(4, false)) }],
            };
            await Assert.That(() => attached.CreateCanonicalPart()).Throws<ArgumentException>()
                .WithMessageMatching("*wire edge cannot also be used by a face trim*");
        }
    }

    /// <summary>Verifies that complete surviving radial cycles are rotated and inconsistent cycles are walked.</summary>
    [Test]
    [Arguments("authored", true)]
    [Arguments("missing", false)]
    [Arguments("default", false)]
    [Arguments("duplicate", false)]
    [Arguments("wrong side", false)]
    public async Task Should_rebuild_radial_uses_when_the_authored_cycle_does_not_fit(string provenance, bool keepOrder)
    {
        var source = RadialTopologyTests.JoinedSheets([new(1, 0), new(0, -1), new(0, 1), new(-1, 0)]);
        EdgeUseReferenceRecord Use(int face) => new(face, 0, 0, false);
        ImmutableArray<EdgeUseReferenceRecord>? cycle = provenance switch
        {
            "authored" => [Use(3), Use(0), Use(2), Use(1)],
            "missing" => null,
            "default" => default(ImmutableArray<EdgeUseReferenceRecord>),
            "duplicate" => [Use(3), Use(0), Use(2), Use(2)],
            "wrong side" => [Use(3), Use(0), Use(2), Use(1) with { IsUpper = true }],
            _ => throw new ArgumentOutOfRangeException(nameof(provenance)),
        };
        source = source with
        {
            Edges = source.Edges.SetItem(0, source.Edges[0] with { Uses = cycle }),
            Shells = [source.Shells[0] with { Faces = [new(2, false), new(0, false), new(1, false)] }],
        };

        var part = source.CreateCanonicalPart();
        await Assert.That(part.SourceFaces.SequenceEqual(new[] { 2, 0, 1 })).IsTrue();
        var shared = part.Record.Edges[part.SourceEdges.IndexOf(0)];
        EdgeUseReferenceRecord[] expected = keepOrder ? [Use(0), Use(2), Use(1)] : [Use(0), Use(1), Use(2)];
        await Assert.That(shared.Uses!.Value.SequenceEqual(expected)).IsTrue();
        part.Record.ValidateTopology(requireMatchingTrimParameters: true);
    }

    /// <summary>Verifies that canonicalization preserves all region and shell relationships, including cavity regions.</summary>
    [Test]
    public async Task Should_keep_material_and_void_regions_with_their_shells()
    {
        var (json, _) = await SolidCoreReference.ReadRecord("material_parts", "TEDTOOLKIT_MATERIAL_PARTS_REFERENCE", "nested-body");
        var source = SolidCoreBrepReference.ReadMaterialBody(json, includeRadialUses: true);
        var part = source.CreateCanonicalPart();

        // Use the saved body as input geometry and derive region expectations from the source record.
        await Assert.That(part.Record.Regions.Select(region => (region.IsExterior, region.IsVoid, region.Shells.Length))
            .SequenceEqual(source.Regions.Select(region => (region.IsExterior, region.IsVoid, region.Shells.Length)))).IsTrue();
        await Assert.That(part.Record.Regions.Any(region => region.IsVoid)).IsTrue();
        await Assert.That(part.Record.Shells.Length).IsEqualTo(source.Shells.Length);
        await Assert.That(part.SourceFaces.Order().SequenceEqual(Enumerable.Range(0, source.Faces.Length))).IsTrue();
        for (var index = 0; index < source.Regions.Length; index++)
        {
            var before = source.Regions[index].Shells;
            var after = part.Record.Regions[index].Shells;
            for (var use = 0; use < before.Length; use++)
            {
                await Assert.That(after[use].IsReversed).IsEqualTo(before[use].IsReversed);
                var walked = part.Record.Shells[after[use].Shell].Faces.Select(face => face with { Face = part.SourceFaces[face.Face] });
                await Assert.That(walked.SequenceEqual(source.Shells[before[use].Shell].Faces)).IsTrue();
            }
        }
        part.Record.ValidateTopology(requireMatchingTrimParameters: true);
    }

    /// <summary>Verifies refusal of a retained trim whose interval differs from the edge interval.</summary>
    [Test]
    public async Task Should_reject_a_retained_trim_with_a_different_interval()
    {
        var source = RadialTopologyTests.JoinedSheets([new(1, 0)]);
        var loop = source.Loops[0];
        source = source with { Loops = [loop with { Trims = loop.Trims.SetItem(0, loop.Trims[0] with { ParameterInterval = new(0, .5) }) }] };
        source.ValidateTopology();

        await Assert.That(() => source.CreateCanonicalPart()).Throws<ArgumentException>();
    }

    /// <summary>Verifies that reachable invalid references raise the standard topology index error.</summary>
    [Test]
    [Arguments("shell")]
    [Arguments("face")]
    [Arguments("loop")]
    [Arguments("face edge")]
    [Arguments("wire edge")]
    [Arguments("edge vertex")]
    [Arguments("point shell")]
    [Arguments("vertex loop")]
    [Arguments("singular trim")]
    public async Task Should_reject_a_reachable_reference_outside_its_table(string reference)
    {
        const int missing = 99;
        var source = SheetWireAndPointWithOrphan();
        var loop = source.Loops[1];
        var invalid = reference switch
        {
            "shell" => source with { Regions = [source.Regions[0] with { Shells = [new(missing, false)] }] },
            "face" => source with { Shells = source.Shells.SetItem(1, new([new(missing, true)], [])) },
            "loop" => source with { Faces = source.Faces.SetItem(1, source.Faces[1] with { Loops = [missing] }) },
            "face edge" => source with { Loops = source.Loops.SetItem(1, loop with { Trims = [loop.Trims[0] with { Edge = missing }] }) },
            "wire edge" => source with { Shells = source.Shells.SetItem(2, new([], [missing])) },
            "edge vertex" => source with { Edges = source.Edges.SetItem(8, source.Edges[8] with { StartVertex = missing }) },
            "point shell" => source with { Shells = source.Shells.SetItem(0, ShellRecord.FromVertex(missing)) },
            "vertex loop" => source with { Loops = source.Loops.SetItem(2, LoopRecord.FromVertex(missing)) },
            "singular trim" => source with
                { Loops = source.Loops.SetItem(1, loop with { Trims = [loop.Trims[0] with { Edge = null, SingularVertex = missing }] }) },
            _ => throw new ArgumentOutOfRangeException(nameof(reference)),
        };

        await Assert.That(() => invalid.CreateCanonicalPart()).Throws<ArgumentException>().WithMessageMatching("*topology index is out of range*");
    }

    /// <summary>Verifies refusal of an exterior region with no retained shell.</summary>
    [Test]
    public async Task Should_reject_an_empty_canonical_part()
    {
        var source = new BrepRecord(BrepRecord.CurrentVersion, [], [], [], [], [], [new(true, false, [])]);
        source.ValidateTopology();

        await Assert.That(() => source.CreateCanonicalPart()).Throws<ArgumentException>();
    }

    private static BrepRecord SheetWireAndPointWithOrphan(Frame3d? orphanFrame = null)
    {
        // Adapt the authored geometry in solidcore-record/src/brep/tests.rs::sheet_with_lower_forms.
        const double zone = 1e-7;
        var sheet = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1));
        var orphan = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(orphanFrame ?? Frame3d.Identity.Translate(new(0, 0, 10)), 1, 1));
        Coordinate3 a = new(2, 0, 0), b = new(3, 0, 0);
        VertexRecord[] lowerVertices = [new(a, null), new(b, null), new(new(.5, .5, 0), null), new(new(5, 5, 5), null)];
        var wire = new EdgeRecord(new SegmentRecord(a, b), 0, 1, 8, 9, false, null) { Tolerance = zone };
        return new(BrepRecord.CurrentVersion,
            [.. orphan.Vertices.Concat(sheet.Vertices).Concat(lowerVertices).Select(vertex => vertex with { Tolerance = zone })],
            [.. orphan.Edges.Select(edge => edge with { Tolerance = zone }), .. sheet.Edges.Select(edge => edge with
                { StartVertex = edge.StartVertex + 4, EndVertex = edge.EndVertex + 4, Tolerance = zone }), wire],
            [orphan.Loops[0], new([.. sheet.Loops[0].Trims.Select(trim => trim with { Edge = trim.Edge + 4 })]), LoopRecord.FromVertex(10)],
            [orphan.Faces[0] with { Tolerance = zone }, sheet.Faces[0] with { Loops = [1, 2], Tolerance = zone }],
            [ShellRecord.FromVertex(11), new([new(1, true)], []), new([], [8])],
            [new(true, false, [new(2, false), new(1, false), new(0, false)])]) { Tolerance = zone };
    }
}
