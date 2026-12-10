using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests.BrepTessellatorTests;

internal sealed class NativeFixedSphericalCapTests
{
    /// <summary>Keeps the split equator and retraced seam while filling the original spherical cap.</summary>
    [Test]
    [Arguments(4)]
    [Arguments(128)]
    public async Task Should_mesh_the_native_hemisphere_with_held_fixed_edge_samples(int segments)
    {
        var source = await ReadHemisphere();
        await Assert.That((source.Faces.Length, source.Edges.Length, source.Vertices.Length)).IsEqualTo((2, 3, 3));
        var body = BrepConverter.ToKernel(source, validateTopology: true);

        var mesh = BrepTessellator.TessellateAll(source, curvedEdgeSegments: segments);
        var measures = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(mesh.GetFacesWithTriangles(source.Faces.Length).All(found => found)).IsTrue();
        await Assert.That((measures.OpenEdges, measures.InvalidEdges, measures.Euler)).IsEqualTo((0, 0, 2));
        await Assert.That(mesh.Vertices.All(point => point.Z >= -12 - 1e-12 && point.Z <= 1e-12)).IsTrue();
        var poles = mesh.Vertices.Count(point => Math.Abs(point.Z + 12) <= 1e-12 && double.Hypot(point.X, point.Y) <= 1e-12);
        await Assert.That(poles).IsEqualTo(1);

        var ownedSides = new Dictionary<(int First, int Second), (int Count, int Direction)>();
        var area = 0d;
        var minOutward = double.PositiveInfinity;
        foreach (var triangle in mesh.Triangles.Where(triangle => triangle.Face == 0))
        {
            var p = Point(triangle.A);
            var normal = Point(triangle.B).OffsetFrom(p).Cross(Point(triangle.C).OffsetFrom(p));
            minOutward = Math.Min(minOutward, normal.Dot(p.OffsetFrom(default)));
            area += normal.Length / 2;
            AddSide(triangle.A, triangle.B);
            AddSide(triangle.B, triangle.C);
            AddSide(triangle.C, triangle.A);
        }
        await Assert.That(minOutward).IsGreaterThan(0);
        await Assert.That(area).IsEqualTo(288 * Math.PI).Within(segments == 4 ? 125 : 5);
        await Assert.That(measures.Volume).IsEqualTo(1152 * Math.PI).Within(segments == 4 ? 650 : 25);
        await Assert.That(ownedSides.Values.Count(value => value.Count == 1)).IsEqualTo(2 * segments);

        var maxGap = 0d;
        var heldIncidence = true;
        for (var i = 0; i < 3; i++)
        {
            var edgeId = new BrepEdgeId(i);
            var edge = body.GetEdge(edgeId);
            var indices = mesh.EdgeVertices[i];
            await Assert.That(indices.Length).IsEqualTo(segments + 1);
            for (var j = 0; j < indices.Length; j++)
            {
                var expected = edge.Curve.Evaluate(edge.Interval.Evaluate(j / (double)segments),
                    j == segments ? SplineKnotSide.Left : SplineKnotSide.Right);
                maxGap = Math.Max(maxGap, expected.OffsetFrom(Point(indices[j])).Length);
                if (j == 0)
                    continue;
                var use = ownedSides.GetValueOrDefault(Key(indices[j - 1], indices[j]));
                heldIncidence &= i == 2 ? use == (2, 0) : use.Count == 1;
            }
        }
        await Assert.That(heldIncidence).IsTrue();
        await Assert.That(maxGap).IsLessThanOrEqualTo(1e-10);
        if (segments == 4)
        {
            var limit = mesh.FaceRefinementLimits.Single(item => item.Face == 0);
            await Assert.That(limit.Reason.HasFlag(FaceRefinementLimitReason.FixedBoundary)).IsTrue();
            await Assert.That(limit.IsWithinChordTolerance == false).IsTrue();
            await Assert.That(limit.MaximumCriterionRatio).IsGreaterThan(1);
        }

        Point3d Point(int index)
        {
            var point = mesh.Vertices[index];
            return new(point.X, point.Y, point.Z);
        }

        void AddSide(int a, int b)
        {
            var key = Key(a, b);
            var (count, direction) = ownedSides.GetValueOrDefault(key);
            ownedSides[key] = (count + 1, direction + (a < b ? 1 : -1));
        }

        static (int First, int Second) Key(int a, int b) => (Math.Min(a, b), Math.Max(a, b));
    }

    /// <summary>Refines the native hemisphere to the requested chord without moving the original adaptive edge samples.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refine_the_native_hemisphere_when_the_boundary_mesh_exceeds_the_requested_chord(bool available)
    {
        const double chord = .01;
        const double radius = 12;
        var source = await ReadHemisphere();
        var budgetControl = Tessellate(new BrepTessellationOptions(chord)
        {
            MaximumInteriorPointsPerFace = 1,
        });
        var mesh = Tessellate(new BrepTessellationOptions(chord));

        var heldCount = budgetControl.EdgeVertices.SelectMany(vertices => vertices).Distinct().Count();
        await Assert.That(budgetControl.Vertices.Length).IsEqualTo(heldCount);
        await Assert.That(mesh.Vertices.Length).IsGreaterThan(heldCount);
        var indices = mesh.EdgeVertices;
        await Assert.That(Enumerable.Range(0, indices.Length).All(i =>
            indices[i].Select(index => mesh.Vertices[index]).SequenceEqual(
                budgetControl.EdgeVertices[i].Select(index => budgetControl.Vertices[index])))).IsTrue();

        await Assert.That(mesh.GetFacesWithTriangles(source.Faces.Length).All(found => found)).IsTrue();
        var measures = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That((measures.OpenEdges, measures.InvalidEdges, measures.Euler)).IsEqualTo((0, 0, 2));
        await Assert.That(measures.Volume).IsEqualTo(1152 * Math.PI).Within(6);
        await Assert.That(mesh.GetSurfaceArea()).IsEqualTo(432 * Math.PI).Within(2);
        await Assert.That(mesh.Vertices.All(point => point.Z >= -radius - 1e-12 && point.Z <= 1e-12)).IsTrue();
        await Assert.That(mesh.Vertices.Count(point => Math.Abs(point.Z + radius) <= 1e-12 && double.Hypot(point.X, point.Y) <= 1e-12))
            .IsEqualTo(1);

        var area = 0d;
        var maximumDeparture = 0d;
        var minimumOutward = double.PositiveInfinity;
        foreach (var triangle in mesh.Triangles.Where(triangle => triangle.Face == 0))
        {
            var facet = new Triangle3d(Point(triangle.A), Point(triangle.B), Point(triangle.C));
            area += Math.Sqrt(facet.AreaSquared);
            var normal = facet.Second.OffsetFrom(facet.First).Cross(facet.Third.OffsetFrom(facet.First));
            minimumOutward = Math.Min(minimumOutward, normal.Dot(facet.First.OffsetFrom(default)));
            maximumDeparture = Math.Max(maximumDeparture, radius - facet.ClosestPointTo(default).Distance);
            maximumDeparture = Math.Max(maximumDeparture, Math.Max(facet.First.OffsetFrom(default).Length,
                Math.Max(facet.Second.OffsetFrom(default).Length, facet.Third.OffsetFrom(default).Length)) - radius);
        }
        await Assert.That(minimumOutward).IsGreaterThan(0);
        await Assert.That(maximumDeparture).IsLessThanOrEqualTo(chord);
        await Assert.That(area).IsEqualTo(288 * Math.PI).Within(1);
        await Assert.That(mesh.FaceRefinementLimits.IsEmpty && mesh.EdgeSamplingLimits.IsEmpty).IsTrue();
        await Assert.That(mesh.UnmeshedFaces.IsEmpty && mesh.UnsampledEdges.IsEmpty).IsTrue();

        BrepMesh Tessellate(BrepTessellationOptions options) => available
            ? BrepTessellator.TessellateAvailable(source, options)
            : BrepTessellator.TessellateAll(source, options);

        Point3d Point(int index)
        {
            var point = mesh.Vertices[index];
            return new(point.X, point.Y, point.Z);
        }
    }

    [Test]
    public async Task Should_keep_the_available_dome_boundary_fill_when_the_disk_trim_is_refused()
    {
        var source = await ReadHemisphere();
        const int disk = 1;
        var loopId = source.Faces[disk].Loops.Single();
        var loop = source.Loops[loopId];
        var trim = loop.Trims[0];
        var spline = (HomogeneousSplineCurve2dRecord)trim.ParameterCurve;
        const double shift = .125;
        var movedTrim = trim with
        {
            ParameterCurve = spline with { Knots = [.. spline.Knots.Select(knot => knot + shift)] },
            ParameterInterval = trim.ParameterInterval is { } range ? new(range.Start + shift, range.End + shift) : null,
        };
        source = source with { Loops = source.Loops.SetItem(loopId, loop with { Trims = loop.Trims.SetItem(0, movedTrim) }) };
        var baseline = BrepTessellator.TessellateAvailable(source, new BrepTessellationOptions(.01)
        {
            MaximumInteriorPointsPerFace = 1,
        });
        var mesh = BrepTessellator.TessellateAvailable(source, new BrepTessellationOptions(.01));
        var refusal = mesh.UnmeshedFaces.Single();
        await Assert.That((refusal.Face, refusal.Edge)).IsEqualTo((disk, trim.Edge));
        await Assert.That(refusal.Reason.Contains("UV trim spans", StringComparison.Ordinal)).IsTrue();
        await Assert.That(mesh.UnsampledEdges.IsEmpty).IsTrue();
        await Assert.That(mesh.Triangles.All(triangle => triangle.Face == 0) && mesh.Triangles.Length > 0).IsTrue();
        await Assert.That(mesh.Vertices.SequenceEqual(baseline.Vertices) && mesh.Triangles.SequenceEqual(baseline.Triangles)).IsTrue();
    }

    private static async Task<BrepRecord> ReadHemisphere()
    {
        // The pinned iso.rs half-sphere test uses the same cap, rim and south pole.
        const string fixture = "smlib_half_sphere.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", fixture));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("4E453B8568A6AAC3BC7B124E9FE02DF1AA1F7FA6769D24E1FE865F3493129D38");
        using var gzip = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var document = JsonDocument.Parse(gzip);
        var source = BrepConverter.FromSolidCoreRecord(document.RootElement);
        source.ValidateTopology(requireMatchingTrimParameters: true);
        return source;
    }
}
