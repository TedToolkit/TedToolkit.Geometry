using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class NativeCoilUpperHalfTessellationTests
{
    /// <summary>Welds the original upper coil's two seam copies and both cap rims at the pinned mesh presets.</summary>
    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_keep_the_upper_coil_caps_and_the_contiguous_wall(bool display, bool available)
    {
        const double size = 56.88734855968879;
        using var file = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", "smlib_coil_upper_half.json.gz"));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(file)))
            .IsEqualTo("B7FC0C984E5DF766E191B22C8287A1A6E7CDAD95673D2C175DA6890E8DC580E5");
        file.Position = 0;
        using var gzip = new GZipStream(file, CompressionMode.Decompress);
        using var json = JsonDocument.Parse(gzip);
        var record = BrepConverter.FromSolidCoreRecord(json.RootElement);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var preset = display ? MeshTolerance.ForDisplaySize(size) : MeshTolerance.ForExportSize(size);
        var options = new BrepTessellationOptions(preset.Chord, preset.FacetAngleRadians)
        {
            UseFaceSizing = true,
            UseStructuredFaceGrids = true,
            IncludeCornerNormals = true,
        };
        var mesh = available ? BrepTessellator.TessellateAvailable(record, options) : BrepTessellator.TessellateAll(record, options);
        await Assert.That(mesh.UnmeshedFaces.IsEmpty && mesh.UnsampledEdges.IsEmpty && mesh.FaceRefinementLimits.IsEmpty).IsTrue();
        await Assert.That(mesh.GetFacesWithTriangles(3).All(covered => covered)).IsTrue();
        await Assert.That(mesh.IsManifoldSolid()).IsTrue();

        var incidence = mesh.Triangles.SelectMany(t => new[] { (t.A, t.B, t.Face), (t.B, t.C, t.Face), (t.C, t.A, t.Face) })
            .ToLookup(side => Key(side.Item1, side.Item2));
        for (var i = 0; i < record.Edges.Length; i++)
        {
            var edge = body.GetEdge(new(i));
            var samples = mesh.EdgeVertices[i];
            var owners = record.Edges[i].Uses!.Value.Select(use => use.Face).Order().ToArray();
            await Assert.That(samples.Length).IsGreaterThan(2);
            await Assert.That((int?)samples[0]).IsEqualTo(mesh.TopologicalVertices[edge.StartVertex!.Value.Index]);
            await Assert.That((int?)samples[^1]).IsEqualTo(mesh.TopologicalVertices[edge.EndVertex!.Value.Index]);
            var midpoint = edge.Curve.Evaluate(edge.Interval.Midpoint);
            await Assert.That(samples.Any(index => Position(index).OffsetFrom(midpoint).Length < 1e-8)).IsTrue();
            await Assert.That(samples.Zip(samples.Skip(1)).All(side =>
            {
                var uses = incidence[Key(side.First, side.Second)].ToArray();
                return uses.Select(use => use.Face).Order().SequenceEqual(owners) && uses[0].Item1 == uses[1].Item2;
            })).IsTrue().Because($"E{i} retains both directed incidences of every held span.");
        }

        await Assert.That(mesh.CornerNormals.Length).IsEqualTo(mesh.Triangles.Length);
        var oriented = 0;
        foreach (var (triangle, normals) in mesh.Triangles.Zip(mesh.CornerNormals))
        {
            if (normals is not { A: { } a, B: { } b, C: { } c })
                continue;
            var origin = Position(triangle.A);
            var cross = Position(triangle.B).OffsetFrom(origin).Cross(Position(triangle.C).OffsetFrom(origin));
            if (cross.Dot(new(a.X + b.X + c.X, a.Y + b.Y + c.Y, a.Z + b.Z + c.Z)) > 0)
                oriented++;
        }
        await Assert.That(oriented).IsEqualTo(mesh.Triangles.Length);

        foreach (var group in mesh.Triangles.GroupBy(t => t.Face))
        {
            var face = body.GetFace(new(group.Key));
            var projector = new SurfaceProjector((ISurface3d?)face.Plane ?? face.Surface);
            var triangles = group.ToArray();
            var samples = triangles.Where((_, index) => index % Math.Max(1, (triangles.Length + 23) / 24) == 0);
            await Assert.That(samples.All(t =>
            {
                var a = Position(t.A);
                var b = Position(t.B);
                var c = Position(t.C);
                var center = new Point3d((a.X + b.X + c.X) / 3, (a.Y + b.Y + c.Y) / 3, (a.Z + b.Z + c.Z) / 3);
                return projector.TryProject(center, out _, 1.05 * preset.Chord);
            })).IsTrue().Because($"F{group.Key} has bounded sampled facet centroids on its original support.");
        }

        Point3d Position(int index)
        {
            var p = mesh.Vertices[index];
            return new(p.X, p.Y, p.Z);
        }

        static (int, int) Key(int a, int b) => a < b ? (a, b) : (b, a);
    }
}
