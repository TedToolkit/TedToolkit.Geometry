using System.Collections.Immutable;
using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests.BrepTessellatorTests;

internal sealed class NativeFixedCylindricalThreadPatchTests
{
    /// <summary>Keeps the three authored trim sides of each cylindrical thread end in a fixed mesh.</summary>
    [Test]
    [Arguments(17, 15, 95, 94)]
    [Arguments(62, 17, 158, 179)]
    public async Task Should_keep_the_held_cylindrical_thread_patch_edges(int face, int arc, int generator, int helix)
    {
        const string fixture = "smlib_thread_in_bore.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", fixture));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("76DA3EFA5613CECAB6B45FF4CC94C892039DC2D6F3861BA954C7284B26E33D48");
        using var gzip = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var document = JsonDocument.Parse(gzip);
        var source = BrepConverter.FromSolidCoreRecord(document.RootElement);
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var authored = source.Faces[face];
        var loop = source.Loops[authored.Loops.Single()];
        var edgeIds = loop.Trims.Select(trim => trim.Edge!.Value).ToArray();
        await Assert.That(edgeIds.SequenceEqual(new[] { arc, generator, helix })).IsTrue();
        var sheet = ReadSheet(source, authored, loop, edgeIds);
        sheet.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(sheet, validateTopology: true);
        var faceId = new BrepFaceId(0);
        var support = body.GetFace(faceId);
        var cylinder = (CylinderFaceLabel)support.SurfaceLabel!;
        var actual = BrepTessellator.TessellateAll(sheet, curvedEdgeSegments: 16);
        var adaptive = BrepTessellator.TessellateAll(sheet, new BrepTessellationOptions(.01));
        var measures = HollowCylinderTests.MeasureMesh(actual);
        await Assert.That((measures.OpenEdges, measures.InvalidEdges, measures.Euler)).IsEqualTo((33, 0, 1));
        await Assert.That(actual.GetFacesWithTriangles(1).Single()).IsTrue();

        // The R4 root strip rises by a sixteenth of a unit over one sixteenth of a turn.
        await Assert.That(actual.GetSurfaceArea()).IsEqualTo(4 * (Math.Tau / 16) * (.0625 / 2)).Within(4e-5);
        var open = new Dictionary<(int A, int B), int>();
        var expectedSign = RadialWinding(adaptive, adaptive.Triangles[0]).First;
        var winding = actual.Triangles.All(triangle => RadialWinding(actual, triangle) == (expectedSign, expectedSign, expectedSign));
        var maxRadialError = 0d;
        foreach (var triangle in actual.Triangles)
        {
            Side(triangle.A, triangle.B);
            Side(triangle.B, triangle.C);
            Side(triangle.C, triangle.A);
            var a = Point(actual, triangle.A);
            var b = Point(actual, triangle.B);
            var c = Point(actual, triangle.C);
            var ab = a.Midpoint(b);
            maxRadialError = Math.Max(maxRadialError, new[] { ab, b.Midpoint(c), c.Midpoint(a),
                ab.Along(c.OffsetFrom(ab), 1d / 3) }.Max(point => Math.Abs(Radial(point) - cylinder.Radius)));
        }
        await Assert.That(expectedSign != 0 && winding).IsTrue();
        await Assert.That(maxRadialError).IsLessThanOrEqualTo(.01);

        var held = true;
        var maxSpatialGap = 0d;
        var maxLiftGap = 0d;
        var chart = support.Surface.ActiveSurfaceBounds;
        for (var i = 0; i < edgeIds.Length; i++)
        {
            var edge = body.GetEdge(new(i));
            var use = body.GetLoop(support.Loops[0]).GetTrim(i) with { IsReversed = false };
            var samples = actual.EdgeVertices[i];
            var spanCount = i == 1 ? 1 : 16;
            await Assert.That(samples.Length).IsEqualTo(spanCount + 1);
            for (var j = 0; j < samples.Length; j++)
            {
                var fraction = j / (double)spanCount;
                var observed = Point(actual, samples[j]);
                var expected = edge.Curve.Evaluate(edge.Interval.Evaluate(fraction), j == spanCount ? SplineKnotSide.Left : SplineKnotSide.Right);
                var uv = body.EvaluateParameterTrim(use, fraction);
                var lifted = support.Surface.Evaluate(chart.U.Clamp(uv.X), chart.V.Clamp(uv.Y));
                maxSpatialGap = Math.Max(maxSpatialGap, expected.OffsetFrom(observed).Length);
                maxLiftGap = Math.Max(maxLiftGap, lifted.OffsetFrom(observed).Length);
                if (j > 0)
                    held &= open.GetValueOrDefault(Key(samples[j - 1], samples[j])) == 1;
            }
        }
        await Assert.That(held).IsTrue();
        await Assert.That(maxSpatialGap).IsLessThanOrEqualTo(1e-10);
        await Assert.That(maxLiftGap).IsLessThanOrEqualTo(body.Tolerance);

        void Side(int a, int b)
        {
            var key = Key(a, b);
            open[key] = open.GetValueOrDefault(key) + 1;
        }

        double Radial(Point3d point) => point.OffsetFrom(cylinder.Frame.Origin).Cross(cylinder.Frame.ZAxis).Length;

        (int First, int Second, int Third) RadialWinding(BrepMesh mesh, MeshTriangle triangle)
        {
            var a = Point(mesh, triangle.A);
            var b = Point(mesh, triangle.B);
            var c = Point(mesh, triangle.C);
            var axis = cylinder.Frame.ZAxis;
            var normal = b.OffsetFrom(a).Cross(c.OffsetFrom(a));
            return (SignAt(a), SignAt(b), SignAt(c));

            int SignAt(Point3d point)
            {
                var offset = point.OffsetFrom(cylinder.Frame.Origin);
                return Math.Sign(normal.Dot(offset.Subtract(axis.Scale(offset.Dot(axis)))));
            }
        }

        static (int A, int B) Key(int a, int b) => (Math.Min(a, b), Math.Max(a, b));
    }

    private static BrepRecord ReadSheet(BrepRecord source, FaceRecord face, LoopRecord loop, int[] edgeIds)
    {
        var vertexIds = edgeIds.SelectMany(edge => new[] { source.Edges[edge].StartVertex!.Value,
            source.Edges[edge].EndVertex!.Value }).Distinct().ToArray();
        var edges = edgeIds.Select((id, index) => source.Edges[id] with
        {
            StartVertex = Array.IndexOf(vertexIds, source.Edges[id].StartVertex!.Value),
            EndVertex = Array.IndexOf(vertexIds, source.Edges[id].EndVertex!.Value),
            Uses = ImmutableArray.Create(new EdgeUseReferenceRecord(0, 0, index, loop.Trims[index].IsReversed)),
        }).ToImmutableArray();
        var boundary = loop with { Trims = [.. loop.Trims.Select((trim, index) => trim with { Edge = index })] };
        return new(BrepRecord.CurrentVersion, [.. vertexIds.Select(id => source.Vertices[id])], edges, [boundary],
            [face with { Loops = [0] }], [new([new(0, false)], [])], [new(true, false, [new(0, false)])])
        {
            Tolerance = source.Tolerance,
        };
    }

    private static Point3d Point(BrepMesh mesh, int index)
    {
        var point = mesh.Vertices[index];
        return new(point.X, point.Y, point.Z);
    }
}
