using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class ShellTopologyTests
{
    [Test]
    public async Task Should_round_trip_and_mesh_a_closed_tetrahedron_with_or_without_a_cavity()
    {
        var rust = await ReadRust();
        foreach (var hollow in new[] { false, true })
        {
            var key = hollow ? "void" : "closed";
            var solid = Tetrahedron(hollow);
            var kernel = BrepConverter.ToKernel(solid, validateTopology: true);
            var record = BrepConverter.ToRecordWithRadialUses(kernel).CanonicalizeTopology();
            var json = JsonSerializer.Serialize(record);
            var restored = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
            await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(restored))).IsEqualTo(json);
            await Assert.That(restored.IsManifoldSolid).IsTrue();
            await Assert.That(restored.GetMaterialCensus()).IsEqualTo((1, hollow ? 1 : 0));

            var native = rust[$"{key}-body"];
            double[] counts = [record.Vertices.Length, record.Edges.Length, record.Faces.Length, record.Shells.Length, record.Regions.Length];
            await Assert.That(counts.AsSpan().SequenceEqual(native.AsSpan(0, 5))).IsTrue();
            await Assert.That(native[5]).IsEqualTo(1d);
            var measurements = BrepOperations.Measure(record);
            var area = (3 + Math.Sqrt(3)) / 2 * (hollow ? 1.01 : 1);
            var volume = (hollow ? .999 : 1) / 6;
            await GeometryAssert.Close(measurements.SurfaceArea, area, "boundary area of tetrahedron");
            await GeometryAssert.Close(measurements.Volume, volume, "tetrahedron material volume");
            await GeometryAssert.Close(measurements.SurfaceArea, native[6], key + " SolidCore area");
            await GeometryAssert.Close(measurements.Volume, native[7], key + " SolidCore volume");

            var mesh = BrepTessellator.Tessellate(record);
            var geometry = HollowCylinderTests.MeasureMesh(mesh);
            double[] meshCounts = [mesh.Vertices.Length, mesh.Triangles.Length, geometry.OpenEdges, geometry.InvalidEdges, geometry.Euler];
            await Assert.That(meshCounts.AsSpan().SequenceEqual(rust[$"{key}-mesh"].AsSpan(0, 5))).IsTrue();
            await Assert.That(geometry.OpenEdges).IsEqualTo(0);
            await Assert.That(geometry.InvalidEdges).IsEqualTo(0);
            await GeometryAssert.Close(geometry.Area, area, "triangle mesh area");
            await GeometryAssert.Close(geometry.Volume, volume, "oriented mesh volume subtracts the cavity");
        }
    }

    [Test]
    public async Task Should_reject_the_native_loop_and_shell_incidence_defects()
    {
        var rust = await ReadRust();
        var sheet = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1));
        var loop = sheet.Loops[0];
        var closed = Tetrahedron(false);
        var hollow = Tetrahedron(true);
        var face = closed.Shells[0].Faces[0];
        var shell = closed.Shells[0] with { Faces = closed.Shells[0].Faces.Add(face with { IsReversed = !face.IsReversed }) };
        BrepRecord[] defects =
        [
            sheet with { Loops = [loop with { Trims = [loop.Trims[0], loop.Trims[2], loop.Trims[1], loop.Trims[3]] }] },
            sheet with { Loops = [loop with { Trims = loop.Trims.SetItem(1, loop.Trims[1] with { IsReversed = true }) }] },
            sheet with { Loops = [loop with { Trims = loop.Trims.RemoveAt(3) }] },
            sheet with { Regions = sheet.Regions.Add(new(false, false, [new(0, true)])) },
            closed with { Regions = [closed.Regions[0]] },
            closed with { Regions = closed.Regions.Add(new(false, true, [])) },
            hollow with { Regions = hollow.Regions.SetItem(2, hollow.Regions[2] with { Shells = [new(1, false), new(1, true)] }) },
            hollow with { Regions = [hollow.Regions[0], hollow.Regions[1] with { Shells = [new(0, true)] }] },
            closed with { Shells = [shell] },
            closed with { Shells = [shell with { Faces = shell.Faces.Add(face) }] },
            closed with { Edges = closed.Edges.SetItem(0, closed.Edges[0] with { End = 0 }) },
            closed with { Regions = [closed.Regions[0] with { Shells = [new(0, false), new(0, true)] }] },
            sheet with { Vertices = sheet.Vertices.Add(sheet.Vertices[1]), Edges = sheet.Edges.SetItem(0, sheet.Edges[0] with { EndVertex = 4 }) },
        ];
        for (var i = 0; i < defects.Length; i++)
        {
            if (i < rust["invalid"].Length)
                await Assert.That(rust["invalid"][i]).IsEqualTo(1d);
            var record = defects[i];
            Func<Brep> import = () => BrepConverter.ToKernel(record, validateTopology: true);
            await Assert.That(import).Throws<ArgumentException>();
        }
    }

    [Test]
    public async Task Should_keep_open_sheet_sides_in_their_belonging_shells()
    {
        var source = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1));
        source.ValidateTopology();
        var separate = source with
        {
            Shells = [new([new(0, false)], []), new([new(0, true)], [])],
            Regions = [new(true, false, [new(0, false), new(1, false)])],
        };
        var reflected = BrepConverter.ToRecord(BrepConverter.ToKernel(separate, validateTopology: true));
        await Assert.That(JsonSerializer.Serialize(reflected)).IsEqualTo(JsonSerializer.Serialize(separate));
        await GeometryAssert.Close(BrepOperations.Measure(reflected).SurfaceArea, 1, "each face measured once");

        var untrimmed = source with { Faces = [source.Faces[0] with { Loops = [] }] };
        await Assert.That(BrepConverter.ToKernel(untrimmed).Faces.Length).IsEqualTo(1);
        Func<Brep> import = () => BrepConverter.ToKernel(untrimmed, validateTopology: true);
        await Assert.That(import).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_mesh_solids_with_and_without_a_cavity_as_closed_surfaces()
    {
        var outer = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var inner = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(3, 3, 3)), 4, 4, 4);
        var assembly = BrepStitcher.OrientTrimmedSurfaces([outer, inner], unifyOnly: true).Body;
        var record = BrepConverter.ToRecord(assembly);
        var exterior = record.Regions[0];
        var material = record.Regions[1];
        var voidRegion = record.Regions[2];
        var hollow = record with
        {
            Regions =
            [
                exterior with { Shells = [exterior.Shells[0]] },
                material with { Shells = [material.Shells[0], exterior.Shells[1]] },
                voidRegion with { IsVoid = true },
            ],
        };
        foreach (var solid in new[] { BrepConverter.ToRecord(outer), hollow })
        {
            var body = BrepConverter.ToKernel(solid, validateTopology: true);
            var portable = BrepConverter.ToRecordWithRadialUses(body).CanonicalizeTopology();
            portable.ValidateTopology();
            var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(portable));
            await Assert.That(mesh.OpenEdges).IsEqualTo(0);
            await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        }
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadRust() =>
        SolidCoreReference.ReadObservations("shell_topology", "TEDTOOLKIT_SHELL_TOPOLOGY_SOLIDCORE_REFERENCE");

    private static BrepRecord Tetrahedron(bool hollow)
    {
        var vertices = new List<VertexRecord>();
        var edges = new List<EdgeRecord>();
        var loops = new List<LoopRecord>();
        var faces = new List<FaceRecord>();
        var shells = new List<ShellRecord>();
        Coordinate3[] corners = [default, new(1, 0, 0), new(0, 1, 0), new(0, 0, 1)];
        int[][] cycles = [[0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2]];
        AddShell(corners, reverse: false);
        if (hollow)
            AddShell(corners.Select(p => new Coordinate3(.2 + .1 * p.X, .2 + .1 * p.Y, .2 + .1 * p.Z)).ToArray(), reverse: true);
        RegionRecord[] regions = hollow
            ? [new(true, false, [new(0, false)]), new(false, false, [new(0, true), new(1, true)]), new(false, true, [new(1, false)])]
            : [new(true, false, [new(0, false)]), new(false, false, [new(0, true)])];
        return new(BrepRecord.CurrentVersion, [.. vertices], [.. edges], [.. loops], [.. faces], [.. shells], [.. regions]);

        void AddShell(Coordinate3[] points, bool reverse)
        {
            var offset = vertices.Count;
            vertices.AddRange(points.Select(point => new VertexRecord(point, null)));
            var lookup = new Dictionary<(int Start, int End), int>();
            var sides = new List<FaceUseRecord>();
            Coordinate2[] uv = [new(0, 0), new(1, 0), new(0, 1)];
            foreach (var original in cycles)
            {
                var cycle = reverse ? original.Reverse().ToArray() : original;
                var trims = new TrimRecord[3];
                for (var i = 0; i < trims.Length; i++)
                {
                    var j = (i + 1) % trims.Length;
                    var (a, b) = (cycle[i], cycle[j]);
                    var edgeReversed = lookup.TryGetValue((b, a), out var edge);
                    if (!edgeReversed)
                    {
                        edge = edges.Count;
                        lookup.Add((a, b), edge);
                        edges.Add(new(new SegmentRecord(points[a], points[b]), 0, 1, offset + a, offset + b, false, null));
                    }
                    var (start, end) = edgeReversed ? (uv[j], uv[i]) : (uv[i], uv[j]);
                    trims[i] = new(edge, null, edgeReversed, new SplineCurve2dRecord(1, [start, end], [0, 0, 1, 1]));
                }
                var plane = new PlaneThroughPointsRecord(points[cycle[0]], points[cycle[1]], points[cycle[2]]);
                sides.Add(new(faces.Count, false));
                faces.Add(FaceRecord.FromPlane(plane, new(0, 0, 1, 1), [loops.Count]));
                loops.Add(new([.. trims]));
            }
            shells.Add(new([.. sides], []));
        }
    }
}
