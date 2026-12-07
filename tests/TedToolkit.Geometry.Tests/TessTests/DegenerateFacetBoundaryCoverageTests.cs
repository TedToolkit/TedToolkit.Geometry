using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;
using static TedToolkit.Geometry.Tess.PlanarTriangulation;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class DegenerateFacetBoundaryCoverageTests
{
    private static BrepTessellationOptions SheetOptions => new(10)
    {
        UseStructuredFaceGrids = true,
        MaximumInteriorPointsPerFace = 0,
        IncludeCornerNormals = true,
    };

    /// <summary>Requires exact surviving triangle incidence on the quotient boundary after an adjacent corner collapse.</summary>
    [Test]
    [Arguments(1, false)]
    [Arguments(2, true)]
    [Arguments(4, false)]
    public async Task Should_distinguish_deficient_exact_and_surplus_reduced_coverage(int triangleCount, bool valid)
    {
        // Quotient of the boundary ring [0, 1, 2, 3], identifying adjacent nodes 0 and 1.
        int[] sampleRoots = [0, 0, 2, 3, 4];
        int[] chartRoots = [0, 0, 2, 3, 4];
        Dictionary<Side, int> expected = new() { [Side.Of(0, 2)] = 1, [Side.Of(2, 3)] = 1, [Side.Of(0, 3)] = 1 };
        // The first triangle collapses. The second exactly covers the boundary. The remaining
        // triangles give the already covered side from root 0 to 3 two extra incidences.
        ChartTriangle[] triangles = [new(0, 1, 4), new(1, 2, 3), new(0, 3, 4), new(1, 3, 4)];
        var matches = BrepTessellator.HasExactReducedBoundaryIncidence(sampleRoots, chartRoots, triangles[..triangleCount], expected);
        await Assert.That(matches).IsEqualTo(valid);
    }

    /// <summary>Checks the unique chart triangulation and nonzero supports at its four boundary stations.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_have_a_well_defined_chart_and_the_same_two_triangles(bool weldedCorners)
    {
        var record = Sheet(weldedCorners);
        var kernel = BrepConverter.ToKernel(record, validateTopology: true);
        var surface = kernel.GetFace(new(0)).Surface;
        var chart = Chart().Select(p => new Point2d(p.X, p.Y)).ToList();
        var triangles = PlanarTriangulation.Triangulate(chart, [[0, 1, 2, 3]]);
        await Assert.That(triangles).IsNotNull();
        if (triangles is null)
            return;
        await Assert.That(triangles.Length).IsEqualTo(2);
        var diagonal = PlanarTriangulation.Side.Of(0, 2);
        await Assert.That(triangles.All(t => t.GetSide(0) == diagonal || t.GetSide(1) == diagonal || t.GetSide(2) == diagonal)).IsTrue();

        foreach (var p in chart)
        {
            var station = surface.EvaluateWithDerivatives(p.X, p.Y);
            await Assert.That(station.DerivativeU.Cross(station.DerivativeV).Length).IsGreaterThan(.2);
        }
        var a = surface.Evaluate(chart[0].X, chart[0].Y);
        var c = surface.Evaluate(chart[2].X, chart[2].Y);
        await Assert.That(a.OffsetFrom(c).Length).IsEqualTo(weldedCorners ? 0d : .25);
    }

    /// <summary>Retains every long authored side when the diagonal has distinct spatial endpoints.</summary>
    [Test]
    public async Task Should_keep_all_sampled_edges_of_the_regular_lift()
    {
        var mesh = BrepTessellator.TessellateAll(Sheet(weldedCorners: false), SheetOptions);
        await Assert.That(mesh.Triangles.Length).IsGreaterThan(0);
        await Assert.That(mesh.CornerNormals.Length).IsEqualTo(mesh.Triangles.Length);
        foreach (var samples in mesh.EdgeVertices)
        {
            await Assert.That(samples.Length).IsGreaterThanOrEqualTo(2);
            for (var i = 1; i < samples.Length; i++)
            {
                var first = samples[i - 1];
                var last = samples[i];
                await CheckSampleSegment(mesh, first, last);
                await Assert.That(mesh.Triangles.Count(t => HasSide(t, first, last) || HasSide(t, last, first))).IsEqualTo(1);
            }
        }
    }

    /// <summary>Refuses the face when spatial reduction erases all triangles that covered its long boundary.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_the_sheet_when_its_only_facets_collapse(bool available)
    {
        var record = Sheet(weldedCorners: true);
        Func<BrepMesh> build = available
            ? () => BrepTessellator.TessellateAvailable(record, SheetOptions)
            : () => BrepTessellator.TessellateAll(record, SheetOptions);
        await Assert.That(build).Throws<NotSupportedException>().WithMessageMatching("*face 0*boundary after facet reduction*");
    }

    /// <summary>Reports the refused face and keeps the other sheet, corner normals, and original edge-address slots.</summary>
    [Test]
    public async Task Should_preserve_an_independent_sheet_and_the_sampled_refused_edges()
    {
        var record = Sheet(weldedCorners: true, independentSheet: true);
        var mesh = BrepTessellator.TessellateAvailable(record, SheetOptions);
        var control = BrepTessellator.TessellateAvailable(Sheet(weldedCorners: false, independentSheet: true), SheetOptions);

        await Assert.That(mesh.UnmeshedFaces.Single().Face).IsEqualTo(0);
        await Assert.That(mesh.UnmeshedFaces[0].Edge).IsNull();
        await Assert.That(mesh.UnsampledEdges.IsEmpty).IsTrue();
        await Assert.That(mesh.EdgeVertices.Length).IsEqualTo(8);
        for (var i = 0; i < 4; i++)
        {
            var samples = mesh.EdgeVertices[i];
            var edge = record.Edges[i];
            var start = edge.StartVertex!.Value;
            var end = edge.EndVertex!.Value;
            await Assert.That(samples.Length).IsGreaterThanOrEqualTo(2);
            for (var j = 1; j < samples.Length; j++)
                await CheckSampleSegment(mesh, samples[j - 1], samples[j]);
            await Assert.That(mesh.TopologicalVertices[start]).IsEqualTo((int?)samples[0]);
            await Assert.That(mesh.TopologicalVertices[end]).IsEqualTo((int?)samples[^1]);
            await Assert.That(mesh.Vertices[samples[0]]).IsEqualTo(record.Vertices[start].Point);
            await Assert.That(mesh.Vertices[samples[^1]]).IsEqualTo(record.Vertices[end].Point);
            var length = Point(mesh.Vertices[samples[0]]).OffsetFrom(Point(mesh.Vertices[samples[^1]])).Length;
            await Assert.That(length).IsGreaterThanOrEqualTo(1d);
        }
        await Assert.That(control.UnmeshedFaces.IsEmpty).IsTrue();
        await Assert.That(mesh.Triangles.All(t => t.Face == 1)).IsTrue();
        await Assert.That(mesh.CornerNormals.Length).IsEqualTo(mesh.Triangles.Length);
        await Assert.That(IndependentFacets(mesh).SequenceEqual(IndependentFacets(control))).IsTrue();
        await Assert.That(HollowCylinderTests.MeasureMesh(mesh).Area).IsEqualTo(4d).Within(1e-12);

        static IEnumerable<(Coordinate3 A, Coordinate3 B, Coordinate3 C, MeshTriangleNormals Normals)> IndependentFacets(BrepMesh source) =>
            source.Triangles.Select((t, i) => (Triangle: t, Index: i)).Where(item => item.Triangle.Face == 1)
                .Select(item => (source.Vertices[item.Triangle.A], source.Vertices[item.Triangle.B],
                    source.Vertices[item.Triangle.C], source.CornerNormals[item.Index]));
    }

    /// <summary>Retains a closed mesh for the collapsed poles of a sphere and the periodic seam of a cylinder.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_legitimate_pole_and_seam_chart_copies(bool sphere)
    {
        var body = sphere ? BrepPrimitives.CreateSphere(Frame3d.Identity, 10) : BrepPrimitives.CreateCylinder(Frame3d.Identity, 4, 7);
        var record = BrepConverter.ToRecord(body);
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.01, maximumEdgeLength: 2)
        {
            MinimumTriangleAngleRadians = 25 * Math.PI / 180,
        });
        var measures = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(mesh.CountFacesWithTriangles()).IsEqualTo(record.Faces.Length);
        await Assert.That(measures.OpenEdges).IsEqualTo(0);
        await Assert.That(measures.InvalidEdges).IsEqualTo(0);
        await Assert.That(measures.Volume).IsGreaterThan(0d);
    }

    private static bool HasSide(MeshTriangle t, int a, int b) =>
        t.A == a && t.B == b || t.B == a && t.C == b || t.C == a && t.A == b;

    private static async Task CheckSampleSegment(BrepMesh mesh, int first, int last)
    {
        await Assert.That((uint)first < mesh.Vertices.Length && (uint)last < mesh.Vertices.Length).IsTrue();
        await Assert.That(first).IsNotEqualTo(last);
        var length = Point(mesh.Vertices[first]).OffsetFrom(Point(mesh.Vertices[last])).Length;
        await Assert.That(double.IsFinite(length) && length > 0).IsTrue();
    }

    private static Coordinate2[] Chart() => [new(0, 0), new(1, 0), new(.25, .25), new(0, 1)];

    private static Point3d Point(Coordinate3 p) => new(p.X, p.Y, p.Z);

    private static BrepRecord Sheet(bool weldedCorners, bool independentSheet = false)
    {
        // The degree 2 by 1 surface is (u - 4uv, v - 4uv, u(u - 1/4) + rise*u).
        // With rise zero its concave chart's only diagonal joins A and C at (0,0,0).
        var rise = weldedCorners ? 0d : 1d;
        var surface = new SplineSurfaceRecord(2, 1,
        [
            new(0, 0, 0), new(0, 1, 0),
            new(.5, 0, .5 * rise - .125), new(-1.5, -1, .5 * rise - .125),
            new(1, 0, rise + .75), new(-3, -3, rise + .75),
        ], [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], []);
        var edges = new List<EdgeRecord>();
        var vertices = new List<VertexRecord>();
        var indices = new Dictionary<Coordinate3, int>();
        var loops = new List<LoopRecord> { AddLoop(Chart(), Lift, quadratic: true) };
        var faces = new List<FaceRecord> { new(surface, [0], false, null) };
        if (independentSheet)
        {
            loops.Add(AddLoop([new(0, 0), new(2, 0), new(2, 2), new(0, 2)], p => new(p.X + 10, p.Y, 0), quadratic: false));
            faces.Add(FaceRecord.FromPlane(new PlaneSurfaceRecord(new(10, 0, 0), new(1, 0, 0), new(0, 1, 0)),
                new(0, 0, 2, 2), [1]));
        }
        var shells = Enumerable.Range(0, faces.Count).Select(i => new ShellRecord([new(i, false)], [])).ToArray();
        var region = new RegionRecord(true, false, [.. Enumerable.Range(0, shells.Length).Select(i => new ShellUseRecord(i, false))]);
        var record = new BrepRecord(BrepRecord.CurrentVersion, [.. vertices], [.. edges], [.. loops], [.. faces], [.. shells], [region]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;

        Coordinate3 Lift(Coordinate2 uv) => new(uv.X * (1 - 4 * uv.Y), uv.Y * (1 - 4 * uv.X), uv.X * (uv.X - .25 + rise));

        LoopRecord AddLoop(Coordinate2[] uv, Func<Coordinate2, Coordinate3> lift, bool quadratic)
        {
            var trims = new TrimRecord[uv.Length];
            for (var i = 0; i < uv.Length; i++)
            {
                var from = uv[i];
                var to = uv[(i + 1) % uv.Length];
                var a = lift(from);
                var b = lift(to);
                var index = edges.Count;
                CurveRecord curve = new SegmentRecord(a, b);
                if (quadratic)
                {
                    var mid = lift(new((from.X + to.X) / 2, (from.Y + to.Y) / 2));
                    Coordinate3 control = new(2 * mid.X - (a.X + b.X) / 2, 2 * mid.Y - (a.Y + b.Y) / 2, 2 * mid.Z - (a.Z + b.Z) / 2);
                    curve = new SplineCurveRecord(2, [a, control, b], [0, 0, 0, 1, 1, 1], []);
                }
                edges.Add(new(curve, 0, 1, Index(a), Index(b), false, null));
                trims[i] = new(index, null, false, new SplineCurve2dRecord(1, [from, to], [0, 0, 1, 1]));
            }
            return new([.. trims]);
        }

        int Index(Coordinate3 point)
        {
            if (indices.TryGetValue(point, out var index))
                return index;
            index = vertices.Count;
            indices.Add(point, index);
            vertices.Add(new(point, null));
            return index;
        }
    }
}
