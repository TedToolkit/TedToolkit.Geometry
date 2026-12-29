using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class ThinCurvedStructuredStripTests
{
    private const double Width = 12;
    private const double Curvature = 1d / 128;
    private const double Side = 1;

    [Test]
    [Arguments(.5, .5, false, false)]
    [Arguments(.5, .001, false, false)]
    [Arguments(1.125, .5, true, false)]
    [Arguments(2d, .5, true, true)]
    public async Task Should_skip_artificial_collars_only_on_a_curved_strip_without_seed_clearance(
        double height, double chord, bool hasVGrid, bool hasSeed)
    {
        var record = SheetWithRectangularHole(height);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var support = BrepConverter.ToKernel(record, validateTopology: true).GetFace(new(0)).Surface;
        var domain = new Bounds2d(0, 0, Width, height);
        await Assert.That(SurfaceGridSubdivision.Divide(support, SurfaceParameterAxis.U, domain, new MeshTolerance(chord), Side)
            .Parameters.Length).IsGreaterThan(2);
        await Assert.That(SurfaceGridSubdivision.Divide(support, SurfaceParameterAxis.V, domain, new MeshTolerance(chord), Side)
            .Parameters.Length > 2).IsEqualTo(hasVGrid);

        // The first lattice row can pass through either wide end pocket when its vertical clearance allows it.
        var firstRow = Math.Sqrt(3) / 2;
        await Assert.That(height - firstRow >= Side / 2).IsEqualTo(hasSeed);

        var mesh = BrepTessellator.TessellateAll(record,
            new BrepTessellationOptions(chord, maximumEdgeLength: Side) { UseStructuredFaceGrids = true });
        var boundary = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(chord, maximumEdgeLength: Side));
        var fixedVertices = mesh.EdgeVertices.SelectMany(edge => edge).ToHashSet();
        var extras = mesh.Vertices.Where((_, i) => !fixedVertices.Contains(i)).ToArray();
        if (chord == .5)
        {
            // This chord is wider than the maximum possible sag of the whole graph, so none of these extras are sag samples.
            var artificialCut = extras.Any(p => p.X is > 0 and < 3 && Math.Abs(p.Y - p.X * height / 12) < 1e-12);
            // mesher/mod.rs::plan_or_fill tries the trimmed grid at height 1.125, but skips patch cuts.
            await Assert.That(artificialCut).IsEqualTo(hasSeed);
            if (!hasVGrid && !hasSeed)
                await Assert.That(extras).IsEmpty();
        }

        await Assert.That(mesh.UnmeshedFaces).IsEmpty();
        await Assert.That(mesh.CountFacesWithTriangles()).IsEqualTo(1);
        await Assert.That(mesh.EdgeVertices.Length).IsEqualTo(boundary.EdgeVertices.Length);
        var authored = new HashSet<(int A, int B)>();
        for (var i = 0; i < mesh.EdgeVertices.Length; i++)
        {
            var edge = mesh.EdgeVertices[i];
            var originalSamples = boundary.EdgeVertices[i].Select(index => boundary.Vertices[index]);
            await Assert.That(edge.Select(index => mesh.Vertices[index]).SequenceEqual(originalSamples)).IsTrue();
            for (var j = 1; j < edge.Length; j++)
                authored.Add(Key(edge[j - 1], edge[j]));
        }

        var incidence = new Dictionary<(int A, int B), (int Count, int Direction)>();
        var area = 0d;
        var allPositive = true;
        var largestSag = 0d;
        foreach (var triangle in mesh.Triangles)
        {
            var (a, b, c) = (mesh.Vertices[triangle.A], mesh.Vertices[triangle.B], mesh.Vertices[triangle.C]);
            var twice = (b.X - a.X) * (c.Y - a.Y) - (b.Y - a.Y) * (c.X - a.X);
            area += .5 * twice;
            allPositive &= twice > 0;
            Measure((a.X + b.X + c.X) / 3, (a.Z + b.Z + c.Z) / 3);
            Measure((a.X + b.X) / 2, (a.Z + b.Z) / 2);
            Measure((a.X + c.X) / 2, (a.Z + c.Z) / 2);
            Measure((b.X + c.X) / 2, (b.Z + c.Z) / 2);
            Use(triangle.A, triangle.B);
            Use(triangle.B, triangle.C);
            Use(triangle.C, triangle.A);
        }

        await Assert.That(allPositive).IsTrue();
        await Assert.That(area).IsEqualTo(9 * height).Within(1e-10);
        await Assert.That(mesh.Vertices.Max(p => Math.Abs(p.Z - Curvature * p.X * p.X))).IsLessThan(1e-12);
        await Assert.That(largestSag).IsLessThanOrEqualTo(chord + 1e-12);
        await Assert.That(authored.All(side => incidence.GetValueOrDefault(side).Count == 1)).IsTrue();
        await Assert.That(incidence.All(use => authored.Contains(use.Key) || use.Value == (2, 0))).IsTrue();

        void Measure(double x, double z) => largestSag = Math.Max(largestSag, Math.Abs(z - Curvature * x * x));

        void Use(int a, int b)
        {
            var side = Key(a, b);
            var (count, direction) = incidence.GetValueOrDefault(side);
            incidence[side] = (count + 1, direction + (a < b ? 1 : -1));
        }

        static (int, int) Key(int a, int b) => a < b ? (a, b) : (b, a);
    }

    private static BrepRecord SheetWithRectangularHole(double height)
    {
        // Exact graph z = x²/128. The outer ring and clockwise hole use the same affine UV charts as their edge curves.
        Coordinate2[] uv = [
            new(0, 0), new(Width, 0), new(Width, height), new(0, height),
            new(3, height / 4), new(3, 3 * height / 4), new(9, 3 * height / 4), new(9, height / 4),
        ];
        var points = Array.ConvertAll(uv, p => new VertexRecord(new(p.X, p.Y, Curvature * p.X * p.X), null));
        var edges = new EdgeRecord[uv.Length];
        var trims = new TrimRecord[uv.Length];
        for (var i = 0; i < uv.Length; i++)
        {
            var next = i is 3 or 7 ? i - 3 : i + 1;
            var (a, b) = (points[i].Point, points[next].Point);
            var middle = new Coordinate3(.5 * (a.X + b.X), .5 * (a.Y + b.Y), Curvature * a.X * b.X);
            edges[i] = new(new SplineCurveRecord(2, [a, middle, b], [0, 0, 0, 1, 1, 1], []), 0, 1, i, next, false, null);
            trims[i] = new(i, null, false, new SplineCurve2dRecord(1, [uv[i], uv[next]], [0, 0, 1, 1]));
        }

        var far = Curvature * Width * Width;
        var support = new SplineSurfaceRecord(2, 1,
            [new(0, 0, 0), new(0, height, 0), new(Width / 2, 0, 0), new(Width / 2, height, 0),
                new(Width, 0, far), new(Width, height, far)],
            [0, 0, 0, Width, Width, Width], [0, 0, height, height], []);
        return new(BrepRecord.CurrentVersion, [.. points], [.. edges], [new([.. trims[..4]]), new([.. trims[4..]])],
            [new FaceRecord(support, [0, 1], false, null)], [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
    }
}
