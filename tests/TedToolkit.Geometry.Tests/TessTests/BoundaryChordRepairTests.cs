using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class BoundaryChordRepairTests
{
    [Test]
    [Arguments("near-end-crossings")]
    [Arguments("endpoint-touch")]
    [Arguments("coincident-spatial")]
    [Arguments("collinear-overlap")]
    [Arguments("self-crossing")]
    [Arguments("wrapped-cylinder")]
    [Arguments("lifted-cylinder")]
    [Arguments("regular-cylinder")]
    [Arguments("collapsed-cone")]
    public async Task Should_match_pinned_directed_chord_events_in_the_boundary_chart(string name)
    {
        var observations = await SolidCoreReference.ReadObservations("boundary_chord_events", "TEDTOOLKIT_BOUNDARY_CHORD_EVENTS_REFERENCE");
        var row = observations[name];
        var index = 0;
        var kind = ReadInt();
        var u = Next();
        var v = Next();
        var positions = new List<Coordinate3>();
        var chords = new List<BoundaryChordIntersections.Chord>();
        var loopStarts = new int[ReadInt()];
        for (var loop = 0; loop < loopStarts.Length; loop++)
        {
            var start = positions.Count;
            loopStarts[loop] = start;
            var points = new Point2d[ReadInt()];
            for (var i = 0; i < points.Length; i++)
            {
                points[i] = new(Next(), Next());
                positions.Add(new(Next(), Next(), Next()));
            }
            for (var i = 0; i < points.Length; i++)
            {
                var next = (i + 1) % points.Length;
                chords.Add(new(points[i], points[next], start + i, start + next));
            }
        }

        var distinctQueries = new HashSet<Point2d>();
        var actual = BoundaryChordIntersections.Find(chords, positions, u, v, AtPole, unwrapEnds: true).ToArray();

        await Assert.That(actual.Length).IsEqualTo(ReadInt());
        foreach (var item in actual)
        {
            var at = loopStarts[ReadInt()] + ReadInt();
            var other = loopStarts[ReadInt()] + ReadInt();
            var end = ReadInt();
            await Assert.That(item.At).IsEqualTo(at);
            await Assert.That(item.Other).IsEqualTo(other);
            await Assert.That(item.OtherEnd).IsEqualTo(end < 0 ? null : end);
            await Assert.That(item.Fraction).IsEqualTo(Next()).Within(4e-14);
        }
        await Assert.That(index).IsEqualTo(row.Length);

        int ReadInt() => (int)Next();
        double Next() => row[index++];
        bool AtPole(Point2d point)
        {
            if (!distinctQueries.Add(point))
                throw new InvalidOperationException("A boundary node was classified more than once.");
            return kind == 2 && point.X == 0;
        }
    }

    [Test]
    public async Task Should_insert_crossing_samples_and_preserve_a_hole_found_by_the_rust_planner()
    {
        var native = await SolidCoreReference.ReadObservations("mesh_refinement", "TEDTOOLKIT_MESH_REFINEMENT_SOLIDCORE_REFERENCE");
        var settings = new BrepTessellationOptions(1.05);
        var mesh = BrepTessellator.TessellateAll(Sheet(), settings);
        var arc = mesh.EdgeVertices[0];
        var expected = native["crossing-chords-arc"];
        await Assert.That(arc.Length).IsEqualTo(4);
        await Assert.That(arc.Length).IsEqualTo(expected.Length / 2);
        for (var i = 0; i < arc.Length; i++)
        {
            var p = mesh.Vertices[arc[i]];
            await Assert.That(p.X).IsEqualTo(expected[2 * i]).Within(1e-12);
            await Assert.That(p.Y).IsEqualTo(expected[2 * i + 1]).Within(1e-12);
        }
        var measures = HollowCylinderTests.MeasureMesh(mesh);
        var expectedMesh = native["crossing-chords-sheet"];
        await Assert.That(measures.OpenEdges).IsEqualTo((int)expectedMesh[2]);
        await Assert.That(measures.InvalidEdges).IsEqualTo(0);
        await Assert.That(measures.Euler).IsEqualTo(0);
        await Assert.That(measures.Area).IsEqualTo(expectedMesh[5]).Within(1e-12);
        await Assert.That(measures.Area).IsEqualTo(12.9578125).Within(1e-12);
    }

    [Test]
    public async Task Should_use_each_recovered_span_on_both_faces_of_a_reversed_edge()
    {
        var mesh = BrepTessellator.TessellateAll(Sheet(joined: true, reverseArc: true), new BrepTessellationOptions(1.05));
        var edge = mesh.EdgeVertices[0];
        double[] x = [4, 2.5, 1.5, 0];
        await Assert.That(edge.Select(i => mesh.Vertices[i].X).SequenceEqual(x)).IsTrue();
        for (var i = 1; i < edge.Length; i++)
        {
            var (a, b) = (edge[i - 1], edge[i]);
            var owners = mesh.Triangles.Where(t => Contains(t, a) && Contains(t, b)).Select(t => t.Face).Order().ToArray();
            await Assert.That(owners.AsSpan().SequenceEqual([0, 1])).IsTrue().Because($"shared arc span {i}");
        }
        var measures = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(measures.InvalidEdges).IsEqualTo(0);
        await Assert.That(measures.Euler).IsEqualTo(0);
        await Assert.That(measures.Area).IsEqualTo(19.2).Within(1e-12);

        static bool Contains(MeshTriangle t, int index) => t.A == index || t.B == index || t.C == index;
    }

    [Test]
    public async Task Should_recover_the_crossing_cap_chords_of_the_pinned_thin_lune_prism()
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "thin_lune_prism.json.gz");
        var bytes = await File.ReadAllBytesAsync(path);
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("9B66748A3D3E54F3B3D465ECF1EEE5C3B16755B5CF2D27DCB3E44E79B4A56080");
        using var compressed = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var native = await JsonDocument.ParseAsync(compressed);
        var record = BrepConverter.FromSolidCoreRecord(native.RootElement);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(.747436617264272).Within(1e-10);

        // The local size field starts the outer arcs with nine samples and the inner arcs with fifteen.
        var options = new BrepTessellationOptions(.1)
        {
            MaximumEdgeLengthAt = p => p.X > .4 && double.Hypot(p.X, p.Y) < 2.44 ? .4 : double.PositiveInfinity,
        };
        var mesh = BrepTessellator.TessellateAll(record, options);
        await Assert.That(mesh.GetFacesWithTriangles(4).All(covered => covered)).IsTrue();
        foreach (var (edge, initialCount) in new[] { (1, 9), (3, 9), (4, 15), (5, 15) })
        {
            var samples = mesh.EdgeVertices[edge];
            await Assert.That(samples.Length).IsGreaterThan(initialCount);
            var expected = body.GetRadialEdgeUses(new(edge)).ToArray().Select(use => use.Face.Index).Order().ToArray();
            for (var i = 1; i < samples.Length; i++)
            {
                var (a, b) = (samples[i - 1], samples[i]);
                var owners = mesh.Triangles.Where(t => Contains(t, a) && Contains(t, b)).Select(t => t.Face).Order();
                await Assert.That(owners.SequenceEqual(expected)).IsTrue().Because($"arc {edge}, span {i}");
            }
        }

        var measures = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(measures.OpenEdges).IsEqualTo(0);
        await Assert.That(measures.InvalidEdges).IsEqualTo(0);
        await Assert.That(measures.Euler).IsEqualTo(2);
        await Assert.That(measures.Volume).IsEqualTo(.747436617264272).Within(.05);

        static bool Contains(MeshTriangle t, int index) => t.A == index || t.B == index || t.C == index;
    }

    [Test]
    public async Task Should_keep_a_split_when_the_endpoint_touch_is_less_than_one_millionth_along_the_arc()
    {
        var mesh = BrepTessellator.TessellateAll(Sheet(nearEndTouch: true), new BrepTessellationOptions(1.05));
        double[] x = [0, NearEndX, 2.5, 4];
        await Assert.That(mesh.EdgeVertices[0].Select(i => mesh.Vertices[i].X).SequenceEqual(x)).IsTrue();
        var p = mesh.Vertices[mesh.EdgeVertices[0][1]];
        await Assert.That(p.Y).IsLessThan(0);
        await Assert.That(mesh.EdgeVertices[4].Length).IsEqualTo(2);
        var measures = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(measures.OpenEdges).IsEqualTo(10);
        await Assert.That(measures.InvalidEdges).IsEqualTo(0);
        await Assert.That(measures.Euler).IsEqualTo(0);
    }

    [Test]
    public async Task Should_locate_the_crossing_and_an_endpoint_touch_near_a_chord_end()
    {
        const double nearEnd = 1d / (1 << 20);
        BoundaryChordIntersections.Chord target = new(new(0, 0), new(1, 0), 0, 1);
        BoundaryChordIntersections.Chord crossing = new(new(nearEnd, -1), new(nearEnd, 1), 2, 3);
        Coordinate3[] positions = [new(0, 0, 0), new(1, 0, 0), new(nearEnd, -1, 0), new(nearEnd, 1, 0)];
        var hits = BoundaryChordIntersections.Find([target, crossing], positions).ToArray();
        await Assert.That(hits.AsSpan().SequenceEqual([new(0, 1, null, nearEnd), new(1, 0, null, .5)])).IsTrue();

        var touch = crossing with { A = new(nearEnd, 0) };
        hits = BoundaryChordIntersections.Find([target, touch], positions).ToArray();
        await Assert.That(hits.AsSpan().SequenceEqual([new(0, 1, 0, nearEnd)])).IsTrue();
        hits = BoundaryChordIntersections.Find([target, touch with { Start = 0 }], positions).ToArray();
        await Assert.That(hits).IsEmpty().Because("UV rounding at a shared spatial node does not make a crossing");
        var collinear = crossing with { A = new(nearEnd, 0), B = new(2, 0) };
        await Assert.That(BoundaryChordIntersections.Find([target, collinear], positions).ToArray()).IsEmpty();
    }

    [Test]
    public async Task Should_report_one_crossing_with_a_periodic_copy_and_ignore_pole_chords()
    {
        BoundaryChordIntersections.Chord target = new(new(.75, 0), new(1.25, 0), 0, 1);
        BoundaryChordIntersections.Chord crossing = new(new(.125, -1), new(.125, 1), 2, 3);
        Coordinate3[] positions = [new(.75, 0, 0), new(1.25, 0, 0), new(.125, -1, 0), new(.125, 1, 0)];
        var hits = BoundaryChordIntersections.Find([target, crossing], positions, uPeriod: 1, vPeriod: 8).ToArray();
        await Assert.That(hits.AsSpan().SequenceEqual([new(0, 1, null, .75), new(1, 0, null, .5)])).IsTrue();
        hits = BoundaryChordIntersections.Find([target, crossing], positions, uPeriod: 1, atPole: p => p == crossing.A).ToArray();
        await Assert.That(hits).IsEmpty();
    }

    private const double NearEndX = 4d / (1 << 20);

    private static BrepRecord Sheet(bool joined = false, bool reverseArc = false, bool nearEndTouch = false)
    {
        var holeStart = nearEndTouch ? NearEndX : 1.5;
        var holeBottom = nearEndTouch ? 0 : -.4;
        Coordinate2[] uv = [new(0, 0), new(4, 0), new(4, 3), new(0, 3), new(holeStart, holeBottom), new(holeStart, .4),
            new(2.5, .4), new(2.5, holeBottom), new(0, -2), new(4, -2)];
        var points = uv.Select(p => new Coordinate3(p.X, p.Y, 0)).ToArray();
        var (a, b) = reverseArc ? (1, 0) : (0, 1);
        var arc = new SplineCurveRecord(2, [points[a], new(2, -1.5, 0), points[b]], [0, 0, 0, 1, 1, 1], []);
        var arcUv = new SplineCurve2dRecord(2, [uv[a], new(2, -1.5), uv[b]], [0, 0, 0, 1, 1, 1]);
        List<EdgeRecord> edges = [new(arc, 0, 1, a, b, false, null)];
        List<LoopRecord> loops = [new([new(0, null, reverseArc, arcUv), AddLine(1, 2), AddLine(2, 3), AddLine(3, 0)]),
            new([AddLine(4, 5), AddLine(5, 6), AddLine(6, 7), AddLine(7, 4)])];
        PlaneSurfaceRecord plane = new(default, new(1, 0, 0), new(0, 1, 0));
        List<FaceRecord> faces = [FaceRecord.FromPlane(plane, new(0, -2, 4, 3), [0, 1])];
        if (joined)
        {
            loops.Add(new([new(0, null, !reverseArc, arcUv), AddLine(0, 8), AddLine(8, 9), AddLine(9, 1)]));
            faces.Add(FaceRecord.FromPlane(plane, new(0, -2, 4, 0), [2]));
        }
        var record = new BrepRecord(BrepRecord.CurrentVersion,
            [.. points.Take(joined ? 10 : 8).Select(p => new VertexRecord(p, null))], [.. edges], [.. loops], [.. faces],
            [new([.. Enumerable.Range(0, faces.Count).Select(i => new FaceUseRecord(i, false))], [])],
            [new(true, false, [new(0, false)])]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;

        TrimRecord AddLine(int start, int end)
        {
            var id = edges.Count;
            edges.Add(new(new SegmentRecord(points[start], points[end]), 0, 1, start, end, false, null));
            return new(id, null, false, new SplineCurve2dRecord(1, [uv[start], uv[end]], [0, 0, 1, 1]));
        }
    }
}
