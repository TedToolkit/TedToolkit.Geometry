using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests.BrepTessellatorTests;

internal sealed class NativeNearPolePolylineTests
{
    /// <summary>Meshes both folded sides with the original crease and the shared pole.</summary>
    [Test]
    [Arguments("1e-6", 0)]
    [Arguments("1e-6", 3)]
    [Arguments("1e-6", 4)]
    [Arguments("1e-6", 128)]
    [Arguments("3e-7", 0)]
    [Arguments("3e-7", 3)]
    public async Task Should_keep_both_sectors_and_the_original_base_corner(string poleBand, int fixedSegments)
    {
        var record = Pyramid(poleBand);
        var mesh = fixedSegments == 0 ? BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.01)) :
            BrepTessellator.TessellateAll(record, curvedEdgeSegments: fixedSegments);
        await Assert.That(mesh.UnmeshedFaces.IsEmpty && mesh.UnsampledEdges.IsEmpty).IsTrue();
        var baseIndices = mesh.EdgeVertices[1];
        var corner = baseIndices.Single(i => mesh.Vertices[i] == new Coordinate3(0, 1, 0));
        var apex = mesh.TopologicalVertices[1]!.Value;
        await Assert.That(mesh.Vertices[apex]).IsEqualTo(new Coordinate3(0, 0, 1));
        await Assert.That(mesh.EdgeVertices[0][^1] == apex && mesh.EdgeVertices[2][^1] == apex).IsTrue();
        if (fixedSegments > 0)
        {
            var stations = Enumerable.Range(0, fixedSegments + 1).Select(i => 2d * i / fixedSegments).Append(1d).Distinct().Order();
            var expected = stations.Select(t => new Coordinate3(1 - t, t <= 1 ? t : 2 - t, 0));
            await Assert.That(baseIndices.Select(i => mesh.Vertices[i]).SequenceEqual(expected)).IsTrue();
        }

        var sides = mesh.Triangles.SelectMany(t => new[] { (t.A, t.B), (t.B, t.C), (t.C, t.A) }).ToLookup(side => side);
        await Assert.That(sides[(corner, apex)].Count()).IsEqualTo(1);
        await Assert.That(sides[(apex, corner)].Count()).IsEqualTo(1);
        for (var edge = 0; edge < mesh.EdgeVertices.Length; edge++)
        {
            var boundary = (edge == 0 ? mesh.EdgeVertices[edge].Reverse() : mesh.EdgeVertices[edge]).ToArray();
            await Assert.That(boundary.Zip(boundary.Skip(1)).All(pair =>
                sides[pair].Count() == 1 && !sides[(pair.Second, pair.First)].Any())).IsTrue();
        }
        var normals = mesh.Triangles.Select(t => Difference(mesh.Vertices[t.B], mesh.Vertices[t.A])
            .Cross(Difference(mesh.Vertices[t.C], mesh.Vertices[t.A]))).ToArray();
        await Assert.That(normals.All(normal => normal.Z > 0 && normal.Y > 0)).IsTrue();
        await Assert.That(normals.Sum(normal => normal.Length / 2)).IsEqualTo(Math.Sqrt(3)).Within(1e-10);
    }

    /// <summary>Reports the native winding refusal when the top cannot fit in the held vertex zone.</summary>
    [Test]
    public async Task Should_refuse_the_winding_chart_outside_the_pole_zone()
    {
        var record = Pyramid("1e-8");
        var options = new BrepTessellationOptions(.01);
        await Assert.That(() => BrepTessellator.TessellateAll(record, options)).Throws<NotSupportedException>()
            .WithMessageMatching("*face 0*winds around the surface*held vertex tolerance*");
        await Assert.That(() => BrepTessellator.TessellateAll(record, curvedEdgeSegments: 3)).Throws<NotSupportedException>()
            .WithMessageMatching("*face 0*winds around the surface*held vertex tolerance*");
        var available = BrepTessellator.TessellateAvailable(WithDisjointTriangle(record), options);
        await Assert.That(!available.Triangles.IsEmpty && available.Triangles.All(t => t.Face == 1)).IsTrue();
        var refusal = available.UnmeshedFaces.Single();
        await Assert.That(refusal.Face).IsEqualTo(0);
        await Assert.That(refusal.Reason).Contains("winds around the surface");
    }

    /// <summary>Caps the native full isocurve collapse reach by the caller's chord tolerance.</summary>
    [Test]
    public async Task Should_refuse_when_the_chord_cannot_collapse_the_closed_top()
    {
        var record = Pyramid("1e-6");
        await Assert.That(() => BrepTessellator.TessellateAll(record, new BrepTessellationOptions(1.5e-7)))
            .Throws<NotSupportedException>().WithMessageMatching("*face 0*winds around the surface*");
    }

    /// <summary>Leaves the same cropped geometry on a nonclosed authored chart to the ordinary adaptive fill.</summary>
    [Test]
    public async Task Should_leave_a_nonclosed_source_chart_with_the_ordinary_adaptive_fill()
    {
        var record = Pyramid("1e-8");
        var face = record.Faces[0];
        var form = face.Surface!;
        var controls = form.Controls.SetItem(8, new(1.25, 0, 0)).SetItem(9, new(1.25e-7, 0, 1));
        var nonclosed = record with { Faces = [face with { Surface = form with { Controls = controls } }] };
        var mesh = BrepTessellator.TessellateAll(nonclosed, new BrepTessellationOptions(.01));
        await Assert.That(!mesh.Triangles.IsEmpty && mesh.UnmeshedFaces.IsEmpty).IsTrue();
    }

    private static Vector3d Difference(Coordinate3 b, Coordinate3 a) => new(b.X - a.X, b.Y - a.Y, b.Z - a.Z);

    private static BrepRecord WithDisjointTriangle(BrepRecord record)
    {
        Coordinate3[] points = [new(4, 0, 0), new(5, 0, 0), new(4, 1, 0)];
        var edges = Enumerable.Range(0, points.Length).Select(i =>
            new EdgeRecord(new SegmentRecord(points[i], points[(i + 1) % points.Length]), 0, 1, 3 + i,
                3 + (i + 1) % points.Length, false, null));
        var trims = Enumerable.Range(0, points.Length).Select(i =>
        {
            var a = points[i];
            var b = points[(i + 1) % points.Length];
            return new TrimRecord(3 + i, null, false, new SplineCurve2dRecord(1, [new(a.X - 4, a.Y), new(b.X - 4, b.Y)], [0, 0, 1, 1]));
        });
        return record with
        {
            Vertices = [.. record.Vertices, .. points.Select(point => new VertexRecord(point, null))],
            Edges = [.. record.Edges, .. edges],
            Loops = [.. record.Loops, new([.. trims])],
            Faces = [.. record.Faces, FaceRecord.FromPlane(new PlaneSurfaceRecord(points[0], new(1, 0, 0), new(0, 1, 0)),
                new(0, 0, 1, 1), [1])],
            Shells = [.. record.Shells, new([new(1, false)], [])],
            Regions = [record.Regions[0] with { Shells = [.. record.Regions[0].Shells, new(1, false)] }],
        };
    }

    private static BrepRecord Pyramid(string nativePoleBand)
    {
        using var native = JsonDocument.Parse(NativeRecord(nativePoleBand));
        var record = BrepConverter.FromSolidCoreRecord(native.RootElement);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;
    }

    // Native pyramid_past_a_near_pole geometry with canonical vertex IDs and radial occurrences.
    private static string NativeRecord(string poleBand) => $$$"""
        {
          "version":5,"tolerance":1e-7,"regions":[{"shells":[0],"void":false}],
          "shells":[{"kind":"faces","faces":[{"face":0,"forward":true}],"wires":[]}],
          "faces":[{"surface":{"kind":"spline","u_knots":[0,0,1,2,3,4,4],"v_knots":[0,0,1,1],
            "points":[[[1,0,0],[1e-7,0,1]],[[0,1,0],[0,1e-7,1]],[[-1,0,0],[-1e-7,0,1]],[[0,-1,0],[0,-1e-7,1]],[[1,0,0],[1e-7,0,1]]]},
            "domain":[[0,2],[0,1]],"loops":[{"kind":"edges","edges":[
              {"edge":0,"forward":false,"pcurve":{"kind":"spline","knots":[0,0,1,1],"points":[[0,0],[0,1]]}},
              {"edge":1,"forward":true,"pcurve":{"kind":"spline","knots":[0,0,2,2],"points":[[0,0],[2,0]]}},
              {"edge":2,"forward":true,"pcurve":{"kind":"spline","knots":[0,0,1,1],"points":[[2,0],[2,1]]}}
            ]}]}],
          "edges":[
            {"curve":{"kind":"line","start":[1,0,0],"end":[1e-7,0,1]},"interval":[0,1],"vertices":[0,1],"tolerance":1e-6,"uses":[{"face":0,"loop":0,"position":0,"upper":true}]},
            {"curve":{"kind":"polyline","points":[[1,0,0],[0,1,0],[-1,0,0]]},"interval":[0,2],"vertices":[0,2],"tolerance":1e-6,"uses":[{"face":0,"loop":0,"position":1,"upper":false}]},
            {"curve":{"kind":"line","start":[-1,0,0],"end":[-1e-7,0,1]},"interval":[0,1],"vertices":[2,1],"tolerance":1e-6,"uses":[{"face":0,"loop":0,"position":2,"upper":false}]}
          ],
          "vertices":[{"point":[1,0,0],"tolerance":1e-7},{"point":[0,0,1],"tolerance":{{{poleBand}}} },{"point":[-1,0,0],"tolerance":1e-7}]
        }
        """;
}
