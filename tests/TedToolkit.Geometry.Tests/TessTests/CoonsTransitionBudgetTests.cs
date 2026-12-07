using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class CoonsTransitionBudgetTests
{
    /// <summary>Charges the pinned transition row to the managed complete interior budget.</summary>
    [Test]
    [Arguments(57, false)]
    [Arguments(64, false)]
    [Arguments(65, true)]
    public async Task Should_budget_the_pinned_transition_row_before_allocating_the_grid(int budget, bool fits)
    {
        var observations = await SolidCoreReference.ReadObservations("coons_face_grid", "TEDTOOLKIT_COONS_FACE_GRID_REFERENCE");
        var source = observations["transition"];
        var ring = new Point2d[(int)source[0]];
        var fixedPoints = new Point3d[ring.Length];
        for (var i = 0; i < ring.Length; i++)
        {
            var at = 1 + 5 * i;
            ring[i] = new(source[at], source[at + 1]);
            fixedPoints[i] = new(source[at + 2], source[at + 3], source[at + 4]);
        }

        // The pinned 20-by-4 inner levels give 57 lattice points and the 4-to-20 transition adds eight.
        var expected = (int)source[1 + 5 * ring.Length];
        await Assert.That(expected).IsEqualTo(65);
        var grid = CoonsFaceGrid.TryCreate(ring, fixedPoints, new(1, 1), budget, 1);
        await Assert.That(grid?.Interior.Length ?? -1).IsEqualTo(fits ? expected : -1);
    }

    /// <summary>A tight Coons limit still permits an interior chart layout with every original side covered.</summary>
    [Test]
    [Arguments(21, false)]
    [Arguments(26, true)]
    public async Task Should_try_the_trimmed_layout_when_the_whole_coons_grid_exceeds_budget(int budget, bool fitsWholeCoons)
    {
        var record = Trapezoid();
        var baseline = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.025, maximumEdgeLength: 1.25));
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.025, maximumEdgeLength: 1.25)
        {
            UseStructuredFaceGrids = true,
            MaximumInteriorPointsPerFace = budget,
            IncludeCornerNormals = true,
        });
        var boundary = mesh.EdgeVertices.SelectMany(samples => samples).ToHashSet();
        var interior = mesh.Vertices.Length - boundary.Count;
        // Opposite segment counts 8 and 5 select seven U lines and five transition points.
        // The four segments on both other sides select three V lines.
        await Assert.That(interior).IsGreaterThan(0);
        await Assert.That(interior).IsLessThanOrEqualTo(budget);
        if (fitsWholeCoons)
            await Assert.That(interior).IsEqualTo(26);
        await Assert.That(mesh.CornerNormals.Length).IsEqualTo(mesh.Triangles.Length);

        int[] edgeCounts = [9, 5, 6, 5];
        for (var edge = 0; edge < mesh.EdgeVertices.Length; edge++)
        {
            var samples = mesh.EdgeVertices[edge];
            await Assert.That(samples.Length).IsEqualTo(edgeCounts[edge]);
            await Assert.That(samples.Select(i => mesh.Vertices[i]).SequenceEqual(
                baseline.EdgeVertices[edge].Select(i => baseline.Vertices[i]))).IsTrue();
            for (var i = 1; i < samples.Length; i++)
                await Assert.That(mesh.Triangles.Count(t => HasCorner(t, samples[i - 1]) && HasCorner(t, samples[i]))).IsEqualTo(1);
        }
        var measure = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(measure.Area).IsEqualTo(32d).Within(1e-10);
        await Assert.That(measure.OpenEdges).IsEqualTo(21);
        await Assert.That(measure.InvalidEdges).IsEqualTo(0);

        static bool HasCorner(MeshTriangle t, int i) => t.A == i || t.B == i || t.C == i;
    }

    private static BrepRecord Trapezoid()
    {
        Coordinate2[] chart = [new(0, 0), new(10, 0), new(8, 4), new(2, 4)];
        var vertices = chart.Select(p => new VertexRecord(new(p.X, p.Y, 0), null)).ToArray();
        var edges = new EdgeRecord[chart.Length];
        var trims = new TrimRecord[chart.Length];
        for (var i = 0; i < chart.Length; i++)
        {
            var next = (i + 1) % chart.Length;
            edges[i] = new(new SegmentRecord(vertices[i].Point, vertices[next].Point), 0, 1, i, next, false, null);
            trims[i] = new(i, null, false, new SplineCurve2dRecord(1, [chart[i], chart[next]], [0, 0, 1, 1]));
        }
        var face = FaceRecord.FromPlane(new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0)), new(0, 0, 10, 4), [0]);
        var record = new BrepRecord(BrepRecord.CurrentVersion, [.. vertices], [.. edges], [new([.. trims])],
            [face], [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;
    }
}
