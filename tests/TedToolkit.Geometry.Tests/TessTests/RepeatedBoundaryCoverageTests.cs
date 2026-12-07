using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;
using static TedToolkit.Geometry.Tess.PlanarTriangulation;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class RepeatedBoundaryCoverageTests
{
    /// <summary>Gives each sampled segment exactly one incident triangle on a single authored rectangle.</summary>
    [Test]
    public async Task Should_keep_every_side_of_a_single_rectangle()
    {
        var mesh = BrepTessellator.TessellateAll(Sheet(1));
        await Assert.That(HollowCylinderTests.MeasureMesh(mesh).Area).IsEqualTo(32d).Within(1e-12);
        await Assert.That(mesh.EdgeVertices.Length).IsEqualTo(4);
        foreach (var samples in mesh.EdgeVertices)
        {
            await Assert.That(samples.Length).IsGreaterThanOrEqualTo(2);
            for (var i = 1; i < samples.Length; i++)
                await Assert.That(mesh.Triangles.Count(t => HasSide(t, samples[i - 1], samples[i]) ||
                    HasSide(t, samples[i], samples[i - 1]))).IsEqualTo(1);
        }
    }

    /// <summary>Refuses a face whose one exterior boundary is authored multiple times in the same direction.</summary>
    [Test]
    [Arguments(2)]
    [Arguments(3)]
    public async Task Should_refuse_same_direction_boundary_runs(int visits)
    {
        var record = Sheet(visits);
        await Assert.That(record.Edges.Length).IsEqualTo(4 * visits);
        await Assert.That(record.Loops[0].Trims.All(trim => !trim.IsReversed)).IsTrue();
        await Assert.That(() => BrepTessellator.TessellateAll(record)).Throws<NotSupportedException>()
            .WithMessageMatching("*face 0*boundary constraints*");
    }

    /// <summary>Keeps an independent sheet and all edge sample slots when a repeated boundary refuses one face.</summary>
    [Test]
    public async Task Should_only_refuse_the_face_with_the_repeated_boundary()
    {
        var options = new BrepTessellationOptions(.01) { IncludeCornerNormals = true };
        var mesh = BrepTessellator.TessellateAvailable(Sheet(2, independentSheet: true), options);
        var refusal = mesh.UnmeshedFaces.Single();
        await Assert.That(refusal.Face).IsEqualTo(0);
        await Assert.That(refusal.Edge).IsNull();
        await Assert.That(mesh.UnsampledEdges.IsEmpty).IsTrue();
        await Assert.That(mesh.EdgeVertices.Length).IsEqualTo(12);
        for (var side = 0; side < 4; side++)
        {
            await Assert.That(mesh.EdgeVertices[side].Length).IsGreaterThanOrEqualTo(2);
            await Assert.That(mesh.EdgeVertices[side].SequenceEqual(mesh.EdgeVertices[side + 4])).IsTrue();
        }
        await Assert.That(mesh.CountFacesWithTriangles()).IsEqualTo(1);
        await Assert.That(mesh.Triangles.All(t => t.Face == 1)).IsTrue();
        await Assert.That(mesh.CornerNormals.Length).IsEqualTo(mesh.Triangles.Length);
        await Assert.That(HollowCylinderTests.MeasureMesh(mesh).Area).IsEqualTo(4d).Within(1e-12);
    }

    /// <summary>Counts repeated authored sides while accepting repeated generated stairs in the same band.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_exclude_generated_stairs_from_authored_multiplicity(bool repeatedAuthored)
    {
        Point2d[] chart =
        [
            new(0, 0), new(8, 0), new(8, 4), new(0, 4),
            new(2, 1), new(6, 1), new(6, 3), new(2, 3),
        ];
        int[][] loops = repeatedAuthored ? [[0, 1, 2, 3, 0, 1, 2, 3]] : [[0, 1, 2, 3]];
        List<(int A, int B)> stairs = [(4, 5), (5, 6), (6, 7), (7, 4), (4, 5), (5, 6), (6, 7), (7, 4)];
        var band = PlanarTriangulation.TriangulateBand(chart, loops, stairs, new(1, 1));
        if (repeatedAuthored)
        {
            await Assert.That(band).IsNull();
            return;
        }

        await Assert.That(band).IsNotNull();
        if (band is null)
            return;
        var area = band.Sum(t => .5 * chart[t.B].OffsetFrom(chart[t.A]).Cross(chart[t.C].OffsetFrom(chart[t.A])));
        await Assert.That(area).IsEqualTo(24d).Within(1e-12);
    }

    /// <summary>Distinguishes a true two-sided slit from a slit traversed twice in each direction.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_exactly_two_opposed_uses_of_an_internal_slit(bool repeated)
    {
        List<Point2d> chart = [new(0, 0), new(8, 0), new(8, 4), new(3, 4), new(0, 4), new(3, 1)];
        int[][] loops = repeated ? [[0, 1, 2, 3, 5, 3, 5, 3, 4]] : [[0, 1, 2, 3, 5, 3, 4]];
        var triangles = PlanarTriangulation.Triangulate(chart, loops);
        if (repeated)
        {
            await Assert.That(triangles).IsNull();
            return;
        }

        await Assert.That(triangles).IsNotNull();
        if (triangles is null)
            return;
        var slit = Side.Of(3, 5);
        await Assert.That(triangles.Count(t => t.GetSide(0) == slit || t.GetSide(1) == slit || t.GetSide(2) == slit)).IsEqualTo(2);
    }

    /// <summary>Keeps periodic chart copies distinct until the two sides of the cylinder seam are welded.</summary>
    [Test]
    public async Task Should_keep_both_chart_sides_of_a_periodic_seam()
    {
        var record = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCylinder(Frame3d.Identity, 4, 7));
        var wall = record.Faces.IndexOf(record.Faces.Single(face => face.SurfaceLabel is CylinderSurfaceRecord));
        var seam = Enumerable.Range(0, record.Edges.Length).Single(i =>
            record.Edges[i].Uses is { Length: 2 } radial && radial.All(use => use.Face == wall));
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.03, maximumEdgeLength: 2)
        {
            RefineSurfaceInterior = true,
        });
        var samples = mesh.EdgeVertices[seam];
        await Assert.That(samples.Length).IsGreaterThanOrEqualTo(2);
        for (var i = 1; i < samples.Length; i++)
        {
            var a = samples[i - 1];
            var b = samples[i];
            await Assert.That(mesh.Triangles.Count(t => t.Face == wall && HasSide(t, a, b))).IsEqualTo(1);
            await Assert.That(mesh.Triangles.Count(t => t.Face == wall && HasSide(t, b, a))).IsEqualTo(1);
        }
        var measures = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(measures.OpenEdges).IsEqualTo(0);
        await Assert.That(measures.InvalidEdges).IsEqualTo(0);
    }

    private static bool HasSide(MeshTriangle t, int a, int b) =>
        t.A == a && t.B == b || t.B == a && t.C == b || t.C == a && t.A == b;

    private static BrepRecord Sheet(int visits, bool independentSheet = false)
    {
        var vertices = new List<VertexRecord>();
        var edges = new List<EdgeRecord>();
        var loops = new List<LoopRecord>();
        var faces = new List<FaceRecord>();
        AddSheet(0, 8, 4, visits);
        if (independentSheet)
            AddSheet(20, 2, 2, 1);
        var shells = Enumerable.Range(0, faces.Count).Select(i => new ShellRecord([new(i, false)], [])).ToArray();
        var region = new RegionRecord(true, false, [.. Enumerable.Range(0, shells.Length).Select(i => new ShellUseRecord(i, false))]);
        var record = new BrepRecord(BrepRecord.CurrentVersion, [.. vertices], [.. edges], [.. loops], [.. faces], [.. shells], [region]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;

        void AddSheet(double offset, double width, double height, int runCount)
        {
            Coordinate2[] uv = [new(0, 0), new(width, 0), new(width, height), new(0, height)];
            var firstVertex = vertices.Count;
            vertices.AddRange(uv.Select(p => new VertexRecord(new(offset + p.X, p.Y, 0), null)));
            var trims = new TrimRecord[uv.Length * runCount];
            for (var i = 0; i < trims.Length; i++)
            {
                var side = i % uv.Length;
                var next = (side + 1) % uv.Length;
                var a = firstVertex + side;
                var b = firstVertex + next;
                // Each repeated occurrence has a separate edge ID but uses the same two topological vertices.
                trims[i] = new(edges.Count, null, false, new SplineCurve2dRecord(1, [uv[side], uv[next]], [0, 0, 1, 1]));
                edges.Add(new(new SegmentRecord(vertices[a].Point, vertices[b].Point), 0, 1, a, b, false, null));
            }
            var plane = new PlaneSurfaceRecord(new(offset, 0, 0), new(1, 0, 0), new(0, 1, 0));
            faces.Add(FaceRecord.FromPlane(plane, new(0, 0, width, height), [loops.Count]));
            loops.Add(new([.. trims]));
        }
    }
}
