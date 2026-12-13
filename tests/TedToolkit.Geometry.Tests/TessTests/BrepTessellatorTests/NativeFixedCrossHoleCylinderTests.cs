using System.Collections.Immutable;
using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests.BrepTessellatorTests;

internal sealed class NativeFixedCrossHoleCylinderTests
{
    /// <summary>Keeps the fixed and adaptive traces of the native transverse bore on both faces of its closed mesh.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_native_cross_hole_open_and_share_its_rim_samples(bool adaptive)
    {
        const int segments = 128;
        const int budget = 2048;
        const double chord = .01;
        const string name = "cylinder_with_cross_hole.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", name));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("0843E7AF61078BE44AB3EC031D966562A4512A276C7CD07143B8944D795B0FE3");
        using var stream = new MemoryStream(bytes);
        using var gzip = new GZipStream(stream, CompressionMode.Decompress);
        using var json = JsonDocument.Parse(gzip);
        var record = BrepConverter.FromSolidCoreRecord(json.RootElement);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var settings = new BrepTessellationOptions(chord) { MaximumInteriorPointsPerFace = budget };
        var mesh = adaptive
            ? BrepTessellator.TessellateAll(record, settings)
            : BrepTessellator.TessellateAll(record, curvedEdgeSegments: segments);
        var boundaryOnly = adaptive
            ? BrepTessellator.TessellateAll(record, new BrepTessellationOptions(chord) { MaximumInteriorPointsPerFace = 0 })
            : null;
        if (boundaryOnly is not null)
        {
            var added = mesh.Vertices.Length - boundaryOnly.Vertices.Length;
            await Assert.That(added).IsGreaterThan(0);
            await Assert.That(added).IsLessThanOrEqualTo(budget);
            var withRecoveryFlag = BrepTessellator.TessellateAll(record,
                new BrepTessellationOptions(chord) { MaximumInteriorPointsPerFace = budget, RecoverCrossingFaces = true });
            await Assert.That(mesh.Vertices.SequenceEqual(withRecoveryFlag.Vertices)).IsTrue();
            await Assert.That(mesh.Triangles.SequenceEqual(withRecoveryFlag.Triangles)).IsTrue();
            await Assert.That(mesh.EdgeVertices.Length).IsEqualTo(withRecoveryFlag.EdgeVertices.Length);
            await Assert.That(mesh.EdgeVertices.Zip(withRecoveryFlag.EdgeVertices, (a, b) => a.SequenceEqual(b)).All(same => same)).IsTrue();
        }

        await Assert.That(mesh.GetFacesWithTriangles(record.Faces.Length).All(covered => covered)).IsTrue();
        var measures = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That((measures.OpenEdges, measures.InvalidEdges, measures.Euler)).IsEqualTo((0, 0, 0));
        // The transverse R1 bore cuts between 2π√3 and 4π from the R2 × 6 pin.
        await Assert.That(measures.Volume).IsGreaterThan(20 * Math.PI);
        await Assert.That(measures.Volume).IsLessThan((24 - 2 * Math.Sqrt(3)) * Math.PI);

        var directed = new Dictionary<(int A, int B, int Face), int>();
        foreach (var triangle in mesh.Triangles)
        {
            Add(triangle.A, triangle.B, triangle.Face);
            Add(triangle.B, triangle.C, triangle.Face);
            Add(triangle.C, triangle.A, triangle.Face);
        }
        foreach (var edgeId in new[] { 3, 4 })
        {
            var id = new BrepEdgeId(edgeId);
            var edge = body.GetEdge(id);
            var rim = mesh.EdgeVertices[edgeId];
            if (boundaryOnly is { } baseline)
            {
                var held = baseline.EdgeVertices[edgeId];
                await Assert.That(rim.SequenceEqual(held)).IsTrue();
                await Assert.That(rim.Select(index => mesh.Vertices[index]).SequenceEqual(held.Select(index => baseline.Vertices[index]))).IsTrue();
            }
            else
                await Assert.That(rim.Length).IsEqualTo(segments + 1);
            await Assert.That(rim[0]).IsEqualTo(rim[^1]);
            await Assert.That(rim.Distinct().Count()).IsEqualTo(rim.Length - 1);
            var incidence = true;
            var lift = 0d;
            for (var i = 0; i < rim.Length; i++)
            {
                if (boundaryOnly is null)
                {
                    var at = mesh.Vertices[rim[i]];
                    var expected = edge.Curve.Evaluate(edge.Interval.Evaluate(i / (double)segments),
                        i == segments ? SplineKnotSide.Left : SplineKnotSide.Right);
                    lift = Math.Max(lift, expected.OffsetFrom(new Point3d(at.X, at.Y, at.Z)).Length);
                }
                if (i == 0)
                    continue;
                var a = rim[i - 1];
                var b = rim[i];
                var outer = directed.GetValueOrDefault((a, b, 0)) - directed.GetValueOrDefault((b, a, 0));
                var bore = directed.GetValueOrDefault((a, b, 3)) - directed.GetValueOrDefault((b, a, 3));
                incidence &= Math.Abs(outer) == 1 && outer + bore == 0;
            }
            if (boundaryOnly is null)
                await Assert.That(lift).IsLessThanOrEqualTo(1e-6 + edge.Tolerance);
            else
                await CheckAdaptiveStations(id, edge, rim);
            await Assert.That(incidence).IsTrue();
        }

        async Task CheckAdaptiveStations(BrepEdgeId id, BrepEdge edge, ImmutableArray<int> rim)
        {
            var start = body.GetVertex(edge.StartVertex!.Value).Point;
            var end = body.GetVertex(edge.EndVertex!.Value).Point;
            var stations = AdaptiveEdgeSampling.Sample(edge, settings, start, end, double.PositiveInfinity, id.Index,
                linear: false, out var limit);
            await Assert.That(limit.HasValue).IsFalse();
            await Assert.That(stations.Length).IsEqualTo(rim.Length);
            await Assert.That(stations.Select(station => station.Point).SequenceEqual(rim.Select(Held))).IsTrue();

            var uses = body.GetRadialEdgeUses(id).ToArray();
            await Assert.That(uses.Select(use => use.Face.Index).Order().SequenceEqual(new[] { 0, 3 })).IsTrue();
            foreach (var use in uses)
            {
                var face = body.GetFace(use.Face);
                var authored = body.GetLoopTrim(new(use.Face, false), face.Loops[use.LoopIndex], use.TrimIndex) with { IsReversed = false };
                var maximumLift = 0d;
                for (var i = 0; i < stations.Length; i++)
                {
                    var uv = body.EvaluateParameterTrim(authored, stations[i].Fraction);
                    var lifted = face.Surface.Evaluate(uv.X, uv.Y);
                    maximumLift = Math.Max(maximumLift, lifted.OffsetFrom(Held(rim[i])).Length);
                }
                await Assert.That(maximumLift).IsLessThanOrEqualTo(1e-6 + edge.Tolerance);
            }

            Point3d Held(int index)
            {
                var point = mesh.Vertices[index];
                return new(point.X, point.Y, point.Z);
            }
        }

        void Add(int a, int b, int face)
        {
            var key = (a, b, face);
            directed[key] = directed.GetValueOrDefault(key) + 1;
        }
    }
}
