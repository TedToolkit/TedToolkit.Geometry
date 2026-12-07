using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class LowerTopologyTests
{
    [Test]
    public async Task Should_round_trip_measure_and_mesh_the_sheet_with_lower_forms()
    {
        var rust = await SolidCoreReference.ReadObservations("lower_topology", "TEDTOOLKIT_LOWER_TOPOLOGY_SOLIDCORE_REFERENCE");
        var record = SheetWithLowerForms();
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body.Copy()))).IsEqualTo(json);
        double[] counts = [body.Vertices.Length, body.Edges.Length, body.Faces.Length, body.Loops.Length, body.Shells.Length];
        await Assert.That(rust["structure"].AsSpan(0, 5).SequenceEqual(counts)).IsTrue();
        await Assert.That(rust["structure"][5]).IsEqualTo(1d);
        await Assert.That(rust["mixed-import-refused"].Single()).IsEqualTo(1d);

        var loop = body.GetLoop(new(1));
        await Assert.That(loop.Vertex).IsEqualTo(new BrepVertexId(6));
        await Assert.That(loop.TrimCount).IsEqualTo(0);
        await Assert.That(body.GetShell(new(1)).WireEdges.ToArray().Single()).IsEqualTo(new BrepEdgeId(4));
        await Assert.That(body.GetShell(new(2)).Vertex).IsEqualTo(new BrepVertexId(7));
        await Assert.That(body.IsManifoldSolid).IsFalse();

        var measurements = BrepOperations.Measure(record);
        await Assert.That(measurements).IsEqualTo(new BrepMeasurements(1, 0, 0, 0));
        await GeometryAssert.Close(measurements.SurfaceArea, rust["sheet-area"].Single(), "SolidCore sheet area");
        await GeometryAssert.Close(body.GetEdgeLength(new(4)), 1, "wire length");
        var bounds = body.GetBounds(BrepBoundsMode.Tight);
        await Assert.That(bounds.Max).IsEqualTo(new Point3d(5, 5, 5));

        var attributed = body.WithEdgeMassAttribute(new(4), new(1, .25))
            .WithVertexMassAttribute(new(6), new(1, 2)).WithVertexMassAttribute(new(7), new(1, .5));
        var volume = BrepOperations.Measure(BrepConverter.ToRecord(attributed)).Volume;
        await GeometryAssert.Close(volume, Math.PI * (1d / 16 + 1d / 6), "wire and isolated vertex volume");

        var mesh = BrepTessellator.TessellateAll(record);
        await Assert.That(mesh.Triangles.Length).IsEqualTo((int)rust["mesh"][1]);
        await Assert.That(mesh.Vertices.Length).IsEqualTo((int)rust["mesh"][0] + 2);
        await Assert.That(mesh.EdgeVertices.Length).IsEqualTo((int)rust["wire"][0]);
        await Assert.That(mesh.EdgeVertices[4].Length).IsEqualTo((int)rust["wire"][1]);
        await Assert.That(mesh.EdgeVertices[4].AsSpan().SequenceEqual(
            new[] { mesh.TopologicalVertices[4]!.Value, mesh.TopologicalVertices[5]!.Value })).IsTrue();
        await Assert.That(mesh.Vertices[mesh.TopologicalVertices[6]!.Value]).IsEqualTo(new Coordinate3(.5, .5, 0));
        await Assert.That(mesh.Vertices[mesh.TopologicalVertices[7]!.Value]).IsEqualTo(new Coordinate3(5, 5, 5));
        double signedArea = 0;
        foreach (var triangle in mesh.Triangles)
        {
            var (a, b, c) = (mesh.Vertices[triangle.A], mesh.Vertices[triangle.B], mesh.Vertices[triangle.C]);
            signedArea += ((b.X - a.X) * (c.Y - a.Y) - (c.X - a.X) * (b.Y - a.Y)) / 2;
        }
        await Assert.That(signedArea).IsEqualTo(1d);
        await GeometryAssert.Close(signedArea, rust["mesh"][5], "SolidCore sheet mesh area");
        await Assert.That(BrepTessellator.Tessellate(record).Triangles.Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_reject_invalid_lower_topology_references_and_membership()
    {
        var rust = await SolidCoreReference.ReadObservations("lower_topology", "TEDTOOLKIT_LOWER_TOPOLOGY_SOLIDCORE_REFERENCE");
        var record = SheetWithLowerForms();
        BrepRecord[] invalid =
        [
            record with { Faces = [record.Faces[0] with { Loops = [1, 0] }] },
            record with { Shells = record.Shells.SetItem(1, new([], [0])) },
            record with { Shells = record.Shells.SetItem(2, ShellRecord.FromVertex(8)) },
            record with { Regions = record.Regions.Add(new(false, false, [new(2, true)])) },
            record with { Loops = record.Loops.SetItem(1, LoopRecord.FromVertex(8)) },
            record with { Loops = record.Loops.SetItem(0, record.Loops[0] with { Vertex = 6 }) },
            record with { Shells = record.Shells.SetItem(2, record.Shells[2] with { WireEdges = [4] }) },
        ];
        for (var i = 0; i < invalid.Length; i++)
        {
            if (i < rust["invalid"].Length)
                await Assert.That(rust["invalid"][i]).IsEqualTo(1d);
            var candidate = invalid[i];
            Func<Brep> import = () => BrepConverter.ToKernel(candidate);
            await Assert.That(import).Throws<ArgumentException>();
        }
    }

    [Test]
    public async Task Should_keep_lower_topology_through_reflection_and_shell_reassembly()
    {
        var source = BrepConverter.ToKernel(SheetWithLowerForms());
        var mirrored = BrepConverter.ToKernel(BrepConverter.ToRecord(source.Scale(new(-1, 1, 1))));
        await Assert.That(mirrored.GetVertex(mirrored.GetLoop(new(1)).Vertex!.Value).Point).IsEqualTo(new Point3d(-.5, .5, 0));
        await Assert.That(mirrored.GetVertex(mirrored.GetShell(new(2)).Vertex!.Value).Point).IsEqualTo(new Point3d(-5, 5, 5));

        var neighbor = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity.Translate(new(1, 0, 0)), 1, 1);
        var stitched = BrepStitcher.IntoShell([source, neighbor], 1e-6);
        await Assert.That(stitched.StitchedEdgeCount).IsGreaterThan(0);
        var portable = BrepConverter.ToRecord(stitched.Body);
        var restored = BrepConverter.ToKernel(portable);
        var loop = restored.Loops.ToArray().Single(item => item.Vertex.HasValue);
        var shell = restored.Shells.ToArray().Single(item => item.Vertex.HasValue);
        await Assert.That(restored.GetVertex(loop.Vertex!.Value).Point).IsEqualTo(new Point3d(.5, .5, 0));
        await Assert.That(restored.GetVertex(shell.Vertex!.Value).Point).IsEqualTo(new Point3d(5, 5, 5));
        await Assert.That(restored.Shells.ToArray().Sum(item => item.WireEdges.Length)).IsEqualTo(1);
        await GeometryAssert.Close(restored.GetSurfaceArea(), 2, "adjacent sheets after stitching");
        await Assert.That(BrepTessellator.TessellateAll(portable).Triangles.Length).IsEqualTo(4);
    }

    [Test]
    public async Task Should_promote_an_isolated_vertex_shell_to_a_wire_when_swept()
    {
        var record = new BrepRecord(BrepRecord.CurrentVersion, [new(new(5, 5, 5), null)], [], [], [],
            [ShellRecord.FromVertex(0)], [new(true, false, [new(0, false)])]);
        var point = BrepConverter.ToKernel(record);
        var mesh = BrepTessellator.TessellateAll(record);
        await Assert.That(mesh.TopologicalVertices.Single()).IsEqualTo(0);
        await Assert.That(mesh.Triangles.Length).IsEqualTo(0);
        var wire = BrepPrimitives.CreateNonManifoldLinearSweep(point, new(point, vertices: [new(0)]), new(0, 0, 1), 2);
        var portable = BrepConverter.ToRecord(wire);
        portable.ValidateStructure();
        await Assert.That(portable.Shells.Single().Vertex).IsNull();
        await Assert.That(portable.Shells.Single().WireEdges.Single()).IsEqualTo(0);
        await GeometryAssert.Close(wire.GetEdgeLength(new(0)), 2, "swept wire length");
    }

    private static BrepRecord SheetWithLowerForms()
    {
        var source = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1));
        Coordinate3 start = new(2, 0, 0), end = new(3, 0, 0);
        return source with
        {
            Vertices = [.. source.Vertices, new(start, null), new(end, null), new(new(.5, .5, 0), null), new(new(5, 5, 5), null)],
            Edges = [.. source.Edges, new(new SegmentRecord(start, end), 0, 1, 4, 5, false, null)],
            Loops = [.. source.Loops, LoopRecord.FromVertex(6)],
            Faces = [source.Faces[0] with { Loops = [0, 1] }],
            Shells = [.. source.Shells, new([], [4]), ShellRecord.FromVertex(7)],
            Regions = [source.Regions[0] with { Shells = [new(0, false), new(1, false), new(2, false)] }],
        };
    }
}
