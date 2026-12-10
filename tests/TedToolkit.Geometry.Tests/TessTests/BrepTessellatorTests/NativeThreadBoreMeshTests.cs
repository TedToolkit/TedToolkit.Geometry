using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests.BrepTessellatorTests;

internal sealed class NativeThreadBoreMeshTests
{
    /// <summary>Meshes every face of the native threaded bore within the block and its display tolerances.</summary>
    [Test]
    [Arguments(.1)]
    [Arguments(.01)]
    public async Task Should_mesh_the_native_thread_inside_the_whole_block(double chord)
    {
        const string fixture = "smlib_thread_in_bore.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", fixture));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("76DA3EFA5613CECAB6B45FF4CC94C892039DC2D6F3861BA954C7284B26E33D48");
        using var gzip = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var document = JsonDocument.Parse(gzip);
        var source = BrepConverter.FromSolidCoreRecord(document.RootElement);
        source.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That((source.Faces.Length, source.Edges.Length, source.Vertices.Length)).IsEqualTo((81, 197, 118));

        var body = BrepConverter.ToKernel(source, validateTopology: true);
        var supports = body.Faces.ToArray();
        await Assert.That(supports.Count(face => face.Plane is not null)).IsEqualTo(6);
        await Assert.That(supports.Count(face => face is { Plane: null, SurfaceLabel: CylinderFaceLabel })).IsEqualTo(33);
        var plan = BrepTessellator.Prepare(source, new BrepTessellationOptions(chord, MeshTolerance.DisplayAngleRadians));
        var mesh = plan.Evaluate();
        var measures = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That((measures.OpenEdges, measures.InvalidEdges, measures.Euler)).IsEqualTo((0, 0, 0));
        await Assert.That(measures.Volume).IsEqualTo(3567.1757).Within(.002 * 3567.1757);
        await Assert.That(plan.GetFacesWithTriangles().All(covered => covered)).IsTrue();
        await Assert.That(mesh.EdgeVertices.All(edge => edge.Length >= 2)).IsTrue();
        await Assert.That(mesh.Vertices.All(point => Math.Abs(point.X) <= 10 + 1e-6 && Math.Abs(point.Y) <= 10 + 1e-6 &&
            point.Z >= -1e-6 && point.Z <= 10 + 1e-6)).IsTrue();

        var faces = mesh.Triangles.Select((triangle, index) => (triangle.Face, Index: index)).ToLookup(item => item.Face, item => item.Index);
        var worst = faces.Select(group => (group.Key, Ratio: AreaAllowanceRatio(supports[group.Key], plan, mesh, group, chord)))
            .MaxBy(face => face.Ratio);
        await Assert.That(worst.Ratio).IsLessThanOrEqualTo(1)
            .Because($"The largest area allowance ratio occurred on source face {worst.Key}.");
        var minimumAspect = mesh.Triangles.Min(triangle =>
        {
            var a = ReadPoint(mesh, triangle.A);
            var b = ReadPoint(mesh, triangle.B);
            var c = ReadPoint(mesh, triangle.C);
            var longest = Math.Max(a.OffsetFrom(b).LengthSquared,
                Math.Max(b.OffsetFrom(c).LengthSquared, c.OffsetFrom(a).LengthSquared));
            return b.OffsetFrom(a).Cross(c.OffsetFrom(a)).Length / longest;
        });
        await Assert.That(minimumAspect).IsGreaterThan(1e-6);
        var maxCentroid = mesh.Triangles.Max(triangle =>
        {
            var middle = ReadPoint(mesh, triangle.A).Midpoint(ReadPoint(mesh, triangle.B));
            var centroid = middle.Along(ReadPoint(mesh, triangle.C).OffsetFrom(middle), 1d / 3);
            return AnalyticDeparture(supports[triangle.Face], centroid);
        });
        await Assert.That(maxCentroid).IsLessThanOrEqualTo(1.05 * chord);
    }

    private static double AreaAllowanceRatio(BrepFace face, BrepTessellationPlan plan, BrepMesh mesh,
        IEnumerable<int> indices, double chord)
    {
        var addresses = new Dictionary<(int Vertex, Point2d Uv), int>();
        var sides = new Dictionary<(int A, int B), (int Count, double Length)>();
        var spline = face.Surface;
        var domain = spline.ActiveSurfaceBounds;
        var closedU = face.Plane is null && spline.IsClosed(SurfaceParameterAxis.U);
        var closedV = face.Plane is null && spline.IsClosed(SurfaceParameterAxis.V);
        var flat = 0d;
        var lifted = 0d;
        foreach (var index in indices)
        {
            var (i, j, k, _) = mesh.Triangles[index];
            var (a, b, c) = plan.GetCornerParameters(index);
            var p = ReadPoint(mesh, i);
            var q = ReadPoint(mesh, j);
            var r = ReadPoint(mesh, k);
            var ai = ReadAddress(i, a);
            var bi = ReadAddress(j, b);
            var ci = ReadAddress(k, c);
            CountSide(ai, bi, p, q);
            CountSide(bi, ci, q, r);
            CountSide(ci, ai, r, p);
            flat += q.OffsetFrom(p).Cross(r.OffsetFrom(p)).Length / 2;

            var uvArea = Math.Abs(b.OffsetFrom(a).Cross(c.OffsetFrom(a))) / 2;
            if (!(uvArea > 0 && double.IsFinite(uvArea)))
                throw new ArithmeticException($"Triangle {index} has no finite chart area.");
            if (face.Plane is { } plane)
            {
                lifted += uvArea * plane.AxisU.Cross(plane.AxisV).Length;
                continue;
            }

            // SolidCraft's assert_faces_lie_flat integrates the 16 equal-area subtriangles at their centroids.
            for (var row = 0; row < 4; row++)
                for (var column = 0; column < 4 - row; column++)
                {
                    Sample((row + 1d / 3) / 4, (column + 1d / 3) / 4);
                    if (row + column + 1 < 4)
                        Sample((row + 2d / 3) / 4, (column + 2d / 3) / 4);
                }

            void Sample(double uWeight, double vWeight)
            {
                var u = a.X + (b.X - a.X) * uWeight + (c.X - a.X) * vWeight;
                var v = a.Y + (b.Y - a.Y) * uWeight + (c.Y - a.Y) * vWeight;
                var (_, du, dv) = spline.EvaluateWithDerivatives(Wrap(u, domain.U, closedU), Wrap(v, domain.V, closedV));
                var jacobian = du.Cross(dv).Length;
                if (!(jacobian > 0 && double.IsFinite(jacobian)))
                    throw new ArithmeticException($"Triangle {index} has a degenerate quadrature site.");
                lifted += uvArea * jacobian / 16;
            }
        }

        var boundary = sides.Values.Where(side => side.Count == 1).Sum(side => side.Length);
        var allowance = .05 * lifted + (2d / 3) * boundary * chord;
        var ratio = Math.Abs(flat - lifted) / allowance;
        return allowance > 0 && double.IsFinite(ratio) ? ratio : throw new ArithmeticException("The face area ratio is unmeasured.");

        int ReadAddress(int vertex, Point2d uv)
        {
            // Retain separate authored UV addresses on both sides of a welded seam.
            if (!addresses.TryGetValue((vertex, uv), out var address))
                addresses.Add((vertex, uv), address = addresses.Count);
            return address;
        }

        void CountSide(int a, int b, Point3d p, Point3d q)
        {
            var key = (Math.Min(a, b), Math.Max(a, b));
            sides[key] = (sides.GetValueOrDefault(key).Count + 1, q.OffsetFrom(p).Length);
        }
    }

    private static double AnalyticDeparture(BrepFace face, Point3d point)
    {
        if (face.Plane is { } plane)
        {
            var normal = plane.AxisU.Cross(plane.AxisV);
            return Math.Abs(normal.Dot(point.OffsetFrom(plane.Origin)) / normal.Length);
        }
        if (face.SurfaceLabel is CylinderFaceLabel cylinder)
            return Math.Abs(point.OffsetFrom(cylinder.Frame.Origin).Cross(cylinder.Frame.ZAxis).Length - cylinder.Radius);
        return 0;
    }

    private static double Wrap(double value, ParameterInterval range, bool closed)
    {
        if (!closed || range.Contains(value))
            return value;
        var offset = (value - range.Min) % range.Length;
        return range.Clamp(range.Min + (offset < 0 ? offset + range.Length : offset));
    }

    private static Point3d ReadPoint(BrepMesh mesh, int index)
    {
        var point = mesh.Vertices[index];
        return new(point.X, point.Y, point.Z);
    }
}
