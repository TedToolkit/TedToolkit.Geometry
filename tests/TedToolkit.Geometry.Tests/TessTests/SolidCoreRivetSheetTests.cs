using System.IO.Compression;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class SolidCoreRivetSheetTests
{
    [Test]
    public async Task Should_keep_the_pinned_rivet_sheet_closed_after_shaping_moves_boundary_chords()
    {
        var record = ReadRivetSheet();
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var native = await SolidCoreReference.ReadObservations("rivet_sheet", "TEDTOOLKIT_RIVET_SHEET_SOLIDCORE_REFERENCE");
        var spec = native["rivet-spec"];
        var topology = native["rivet-topology"];
        await Assert.That(record.Vertices.Length).IsEqualTo((int)topology[0]);
        await Assert.That(record.Edges.Length).IsEqualTo((int)topology[1]);
        await Assert.That(record.Faces.Length).IsEqualTo((int)topology[2]);

        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var sites = body.Vertices.ToArray().Select(v => v.Point).ToList();
        foreach (var edge in body.Edges)
            for (var quarter = 1; quarter < 4; quarter++)
                sites.Add(edge.Curve.Evaluate(edge.Interval.Evaluate(quarter / 4d)));
        var extent = double.Hypot(double.Hypot(sites.Max(p => p.X) - sites.Min(p => p.X), sites.Max(p => p.Y) - sites.Min(p => p.Y)),
            sites.Max(p => p.Z) - sites.Min(p => p.Z));
        await Assert.That(extent).IsEqualTo(spec[0]).Within(1e-12);

        var baseline = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(spec[1])
        {
            UseFaceSizing = true,
            RefineSurfaceInterior = true,
        });
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(spec[1])
        {
            UseFaceSizing = true,
            MinimumTriangleAngleRadians = spec[2] * Math.PI / 180,
            IncludeCornerNormals = true,
        });
        await Assert.That(mesh.EdgeVertices.Zip(baseline.EdgeVertices).Any(pair => pair.First.Length > pair.Second.Length)).IsTrue();
        await Assert.That(native["rivet-edge-samples"].Chunk(2).Any(pair => pair[1] > pair[0])).IsTrue();

        var nativeMesh = native["rivet-sheet"];
        var measured = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(measured.OpenEdges).IsEqualTo(0);
        await Assert.That(measured.OpenEdges).IsEqualTo((int)nativeMesh[2]);
        await Assert.That(measured.InvalidEdges).IsEqualTo(0);
        await Assert.That(measured.Euler).IsEqualTo((int)nativeMesh[4]);
        await Assert.That(measured.Area).IsEqualTo(nativeMesh[5]).Within(.04);
        await Assert.That(measured.Volume).IsEqualTo(nativeMesh[6]).Within(.001);
        await Assert.That(mesh.Triangles.Select(t => t.Face).Distinct().Count()).IsEqualTo(record.Faces.Length);

        for (var i = 0; i < mesh.Triangles.Length; i++)
        {
            var triangle = mesh.Triangles[i];
            var a = mesh.Vertices[triangle.A];
            var b = mesh.Vertices[triangle.B];
            var c = mesh.Vertices[triangle.C];
            var facet = Cross(Subtract(b, a), Subtract(c, a));
            var center = new Coordinate3((a.X + b.X + c.X) / 3, (a.Y + b.Y + c.Y) / 3, (a.Z + b.Z + c.Z) / 3);
            var outward = Normal(record.Faces[triangle.Face], center);
            var sign = record.Shells[0].Faces.Single(side => side.Face == triangle.Face).IsReversed ? 1 : -1;
            await Assert.That(sign * Dot(facet, outward)).IsGreaterThan(0).Because($"triangle on face {triangle.Face}");
            var corners = mesh.CornerNormals[i];
            await Assert.That(corners.A.HasValue && corners.B.HasValue && corners.C.HasValue).IsTrue();
            var na = corners.A.GetValueOrDefault();
            var nb = corners.B.GetValueOrDefault();
            var nc = corners.C.GetValueOrDefault();
            await Assert.That(Dot(facet, new(na.X + nb.X + nc.X, na.Y + nb.Y + nc.Y, na.Z + nb.Z + nc.Z))).IsGreaterThan(0);
        }

        for (var i = 0; i < mesh.EdgeVertices.Length; i++)
        {
            var samples = mesh.EdgeVertices[i];
            var expected = record.Edges[i].Uses!.Value.Select(use => use.Face).Order().ToArray();
            for (var j = 1; j < samples.Length; j++)
            {
                var a = samples[j - 1];
                var b = samples[j];
                var owners = mesh.Triangles.Where(t => Contains(t, a) && Contains(t, b)).Select(t => t.Face).Order().ToArray();
                await Assert.That(owners.AsSpan().SequenceEqual(expected)).IsTrue().Because($"edge {i}, span {j}");
            }
        }

        static bool Contains(MeshTriangle t, int i) => t.A == i || t.B == i || t.C == i;
    }

    private static Coordinate3 Normal(FaceRecord face, Coordinate3 point)
    {
        if (face.Plane is PlaneSurfaceRecord plane)
            return Cross(plane.AxisU, plane.AxisV);
        var cylinder = (CylinderSurfaceRecord)face.SurfaceLabel!;
        var axis = Cross(cylinder.Frame.XAxis, cylinder.Frame.YAxis);
        var offset = Subtract(point, cylinder.Frame.Origin);
        var along = Dot(axis, offset) / Dot(axis, axis);
        return new(offset.X - along * axis.X, offset.Y - along * axis.Y, offset.Z - along * axis.Z);
    }

    private static Coordinate3 Subtract(Coordinate3 a, Coordinate3 b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);

    private static Coordinate3 Cross(Coordinate3 a, Coordinate3 b) =>
        new(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);

    private static double Dot(Coordinate3 a, Coordinate3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;

    // This fixture reader adapts the pinned native record's forms and authored topology.
    private static BrepRecord ReadRivetSheet()
    {
        using var file = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", "rig_rivet_flush_heads_sheet.json.gz"));
        using var gzip = new GZipStream(file, CompressionMode.Decompress);
        using var json = JsonDocument.Parse(gzip);
        return SolidCoreBrepReference.Read(json.RootElement);
    }
}
