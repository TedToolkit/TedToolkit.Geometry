using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class DistinctFixedPositionsCoverageTests
{
    private static BrepTessellationOptions Options(bool structured) => new(10)
    {
        UseStructuredFaceGrids = structured,
        MaximumInteriorPointsPerFace = 0,
        IncludeCornerNormals = true,
    };

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_the_fold_after_its_fixed_corner_facets_collapse(bool structured)
    {
        var record = Fold(raised: false);
        await Assert.That(record.Edges[0].StartVertex).IsNotEqualTo(record.Edges[1].EndVertex);
        await Assert.That(record.Vertices[0].Point).IsEqualTo(record.Vertices[2].Point);
        await Assert.That(() => BrepTessellator.TessellateAll(record, Options(structured))).Throws<NotSupportedException>()
            .WithMessageMatching("*face 0*boundary after reducing coincident fixed samples*");
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_independent_sheet_and_both_fixed_sample_indices(bool structured)
    {
        var record = Fold(raised: false, independentSheet: true);
        var mesh = BrepTessellator.TessellateAvailable(record, Options(structured));
        var control = BrepTessellator.TessellateAll(Fold(raised: true, independentSheet: true), Options(structured));
        var refusal = mesh.UnmeshedFaces.Single();
        await Assert.That(refusal.Face).IsEqualTo(0);
        await Assert.That(refusal.Edge).IsNull();
        await Assert.That(refusal.Reason.Contains("after reducing coincident fixed samples", StringComparison.Ordinal)).IsTrue();
        await Assert.That(mesh.UnsampledEdges.IsEmpty).IsTrue();
        await Assert.That(mesh.EdgeVertices.Length).IsEqualTo(record.Edges.Length);
        var a = mesh.TopologicalVertices[0];
        var c = mesh.TopologicalVertices[2];
        await Assert.That(a).IsNotNull();
        await Assert.That(c).IsNotNull();
        await Assert.That(a).IsNotEqualTo(c);
        await Assert.That(mesh.Vertices[a!.Value]).IsEqualTo(mesh.Vertices[c!.Value]);
        for (var i = 0; i < 4; i++)
        {
            var edge = record.Edges[i];
            var samples = mesh.EdgeVertices[i];
            await Assert.That(samples.Length).IsEqualTo(2);
            await Assert.That(mesh.TopologicalVertices[edge.StartVertex!.Value]).IsEqualTo((int?)samples[0]);
            await Assert.That(mesh.TopologicalVertices[edge.EndVertex!.Value]).IsEqualTo((int?)samples[1]);
            await Assert.That(mesh.Vertices[samples[0]]).IsNotEqualTo(mesh.Vertices[samples[1]]);
        }
        await Assert.That(mesh.Triangles.All(t => t.Face == 1)).IsTrue();
        await Assert.That(mesh.CornerNormals.Length).IsEqualTo(mesh.Triangles.Length);
        await Assert.That(IndependentFacets(mesh).SequenceEqual(IndependentFacets(control))).IsTrue();
        await Assert.That(HollowCylinderTests.MeasureMesh(mesh).Area).IsEqualTo(4d).Within(1e-12);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_cover_the_authored_boundary_when_the_fixed_corner_is_raised(bool structured)
    {
        var mesh = BrepTessellator.TessellateAll(Fold(raised: true), Options(structured));
        await Assert.That(mesh.Triangles.Length).IsEqualTo(2);
        await Assert.That(mesh.CornerNormals.Length).IsEqualTo(mesh.Triangles.Length);
        foreach (var samples in mesh.EdgeVertices)
        {
            await Assert.That(samples.Length).IsEqualTo(2);
            await Assert.That(mesh.Triangles.Count(t => HasCorner(t, samples[0]) && HasCorner(t, samples[1]))).IsEqualTo(1);
        }

        static bool HasCorner(MeshTriangle t, int corner) => t.A == corner || t.B == corner || t.C == corner;
    }

    /// <summary>Checks the fixed-position loss on the chosen strip before curvature refinement or another layout can hide it.</summary>
    [Test]
    public async Task Should_refuse_a_chosen_strip_with_coincident_fixed_corners_before_sag()
    {
        const double transverse = 1d / 64;
        var form = new SplineSurfaceRecord(2, 1,
        [
            new(0, 0, 0), new(1, 0, 0),
            new(.5, 0, .25), new(.5, .5 * transverse, .25),
            new(1, 0, 0), new(0, transverse, 0),
        ], [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], []);
        var record = Sheet(form, [new(0, 0), new(1, 0), new(1 - Math.ScaleB(1, -32), 1), new(0, 1)], Lift);
        await Assert.That(record.Vertices[1].Point).IsEqualTo(record.Vertices[3].Point);
        await Assert.That(record.Edges[0].EndVertex).IsNotEqualTo(record.Edges[2].EndVertex);

        // The skew makes A-C the strictly Delaunay diagonal, while the structured strip classifies it as a tie.
        var adaptive = BrepTessellator.TessellateAll(record, StripOptions(structured: false));
        var a = adaptive.TopologicalVertices[0]!.Value;
        var c = adaptive.TopologicalVertices[2]!.Value;
        await Assert.That(adaptive.EdgeVertices.All(samples => samples.Length == 2)).IsTrue();
        await Assert.That(adaptive.Triangles.Length).IsEqualTo(2);
        await Assert.That(adaptive.Triangles.Count(t => Has(t, a) && Has(t, c))).IsEqualTo(2);

        // The mid-V U-iso reverses its Z direction through a tiny Y advance. Its turn requires a U strip.
        await Assert.That(() => BrepTessellator.TessellateAll(record, StripOptions(structured: true)))
            .Throws<NotSupportedException>().WithMessageMatching("*face 0*boundary after reducing coincident fixed samples*");

        Coordinate3 Lift(Coordinate2 uv) => new(uv.X + uv.Y - 2 * uv.X * uv.Y, transverse * uv.X * uv.Y,
            .5 * uv.X * (1 - uv.X));

        static BrepTessellationOptions StripOptions(bool structured) => new(.2)
        {
            UseStructuredFaceGrids = structured,
            MaximumInteriorPointsPerFace = 4,
        };

        static bool Has(MeshTriangle triangle, int corner) => triangle.A == corner || triangle.B == corner || triangle.C == corner;
    }

    [Test]
    public async Task Should_keep_the_ordinary_uniform_rectangle()
    {
        var sheet = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 3, 2);
        var mesh = BrepTessellator.TessellateAll(BrepConverter.ToRecord(sheet), curvedEdgeSegments: 16);
        var measure = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(mesh.Triangles.Length).IsEqualTo(2);
        await Assert.That(measure.Area).IsEqualTo(6d).Within(1e-12);
        await Assert.That(measure.OpenEdges).IsEqualTo(4);
    }

    [Test]
    public async Task Should_keep_the_periodic_cylinder_closed()
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 4, 7);
        var record = BrepConverter.ToRecord(cylinder);
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.01, maximumEdgeLength: 2)
        {
            UseStructuredFaceGrids = true,
        });
        var measure = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(mesh.CountFacesWithTriangles()).IsEqualTo(record.Faces.Length);
        await Assert.That(measure.OpenEdges).IsEqualTo(0);
        await Assert.That(measure.InvalidEdges).IsEqualTo(0);
        await Assert.That(measure.Volume).IsGreaterThan(0d);
    }

    private static IEnumerable<(Coordinate3 A, Coordinate3 B, Coordinate3 C, MeshTriangleNormals Normals)> IndependentFacets(BrepMesh mesh) =>
        mesh.Triangles.Select((t, i) => (Triangle: t, Index: i)).Where(item => item.Triangle.Face == 1)
            .Select(item => (mesh.Vertices[item.Triangle.A], mesh.Vertices[item.Triangle.B], mesh.Vertices[item.Triangle.C],
                mesh.CornerNormals[item.Index]));

    private static BrepRecord Fold(bool raised, bool independentSheet = false)
    {
        // The concave chart has one diagonal A-C. Its corners are distinct topological
        // vertices and coincide on the degree-two-by-one support when rise is zero.
        const double c = .375;
        var rise = raised ? 1d : 0d;
        var form = new SplineSurfaceRecord(2, 1,
        [
            new(0, 0, 0), new(0, 3, 0),
            new(1.5, 0, .5 * (rise - c)), new(-2.5, -1, .5 * (rise - c)),
            new(3, 0, rise + .625), new(-5, -5, rise + .625),
        ], [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], []);
        return Sheet(form, [new(0, 0), new(1, 0), new(c, c), new(0, 1)], Lift, independentSheet);

        Coordinate3 Lift(Coordinate2 uv) => new(uv.X * (3 - 8 * uv.Y), uv.Y * (3 - 8 * uv.X), uv.X * (uv.X - c + rise));
    }

    private static BrepRecord Sheet(SplineSurfaceRecord form, Coordinate2[] chart, Func<Coordinate2, Coordinate3> lift,
        bool independentSheet = false)
    {
        var vertices = new List<VertexRecord>();
        var edges = new List<EdgeRecord>();
        var loops = new List<LoopRecord> { AddLoop(chart, lift, quadratic: true) };
        var faces = new List<FaceRecord> { new(form, [0], false, null) };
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

        LoopRecord AddLoop(Coordinate2[] chart, Func<Coordinate2, Coordinate3> lift, bool quadratic)
        {
            var start = vertices.Count;
            foreach (var uv in chart)
                vertices.Add(new(lift(uv), null));
            var trims = new TrimRecord[chart.Length];
            for (var i = 0; i < trims.Length; i++)
            {
                var next = (i + 1) % chart.Length;
                var from = chart[i];
                var to = chart[next];
                var a = vertices[start + i].Point;
                var b = vertices[start + next].Point;
                CurveRecord curve = new SegmentRecord(a, b);
                if (quadratic)
                {
                    var mid = lift(new((from.X + to.X) * .5, (from.Y + to.Y) * .5));
                    var control = new Coordinate3(2 * mid.X - (a.X + b.X) * .5, 2 * mid.Y - (a.Y + b.Y) * .5,
                        2 * mid.Z - (a.Z + b.Z) * .5);
                    curve = new SplineCurveRecord(2, [a, control, b], [0, 0, 0, 1, 1, 1], []);
                }
                trims[i] = new(edges.Count, null, false, new SplineCurve2dRecord(1, [from, to], [0, 0, 1, 1]));
                edges.Add(new(curve, 0, 1, start + i, start + next, false, null));
            }
            return new([.. trims]);
        }
    }
}
