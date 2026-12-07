using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class AffineSplineEdgeSamplingTests
{
    private const double Offset = .0625;
    private const double Zone = .08;
    private static readonly BrepTessellationOptions Options = new(.01, maximumEdgeLength: 3);

    /// <summary>Uses intrinsic spline stations while keeping the topological endpoints and the explicit line shortcut.</summary>
    [Test]
    [Arguments(Offset, false, Offset)]
    [Arguments(0d, false, 0d)]
    [Arguments(Offset, true, 0d)]
    public async Task Should_sample_a_displaced_affine_spline_on_its_own_carrier(double offset, bool line, double expectedZ)
    {
        var first = new Coordinate3(0, 0, 0);
        var last = new Coordinate3(10, 0, 0);
        CurveRecord curve = line
            ? new SegmentRecord(first with { Z = offset }, last with { Z = offset })
            : DisplacedSpline(first, last, offset);
        var edge = new EdgeRecord(curve, 0, 1, 0, 1, false, null) { Tolerance = Zone };
        var record = new BrepRecord(BrepRecord.CurrentVersion,
            [new VertexRecord(first, null) { Tolerance = Zone }, new VertexRecord(last, null) { Tolerance = Zone }],
            [edge], [], [], [new([], [0])], [new(true, false, [new(0, false)])]) { Tolerance = Zone };

        var mesh = BrepTessellator.TessellateAll(record, Options);
        await CheckStations(mesh, 0, edge, expectedZ);
        await Assert.That(mesh.Triangles.IsEmpty).IsTrue();

        var uniform = BrepTessellator.TessellateAll(record, curvedEdgeSegments: 8);
        await Assert.That(uniform.EdgeVertices[0].Select(index => uniform.Vertices[index]).SequenceEqual([first, last])).IsTrue();
    }

    /// <summary>Retains every authored boundary piece on the sheet through strict, available, and prepared meshing.</summary>
    [Test]
    public async Task Should_publish_the_same_intrinsic_boundary_for_each_sheet_entry_point()
    {
        var (record, edgeId) = DisplacedSheet(Offset);
        var strict = BrepTessellator.TessellateAll(record, Options);
        var available = BrepTessellator.TessellateAvailable(record, Options);
        var prepared = BrepTessellator.PrepareAvailable(record, Options).Evaluate();
        foreach (var mesh in new[] { strict, available, prepared })
        {
            await CheckStations(mesh, edgeId, record.Edges[edgeId], Offset);
            await Assert.That(mesh.UnmeshedFaces.IsEmpty).IsTrue();
            await Assert.That(mesh.EdgeFaces[edgeId].SequenceEqual([0])).IsTrue();
            var samples = mesh.EdgeVertices[edgeId];
            for (var i = 1; i < samples.Length; i++)
            {
                var first = samples[i - 1];
                var last = samples[i];
                await Assert.That(mesh.Triangles.Count(t => t.Face == 0 && HasCorner(t, first) && HasCorner(t, last))).IsEqualTo(1);
            }
        }
        await Assert.That(available.Vertices.AsSpan().SequenceEqual(prepared.Vertices.AsSpan())).IsTrue();
        await Assert.That(available.Triangles.AsSpan().SequenceEqual(prepared.Triangles.AsSpan())).IsTrue();
    }

    /// <summary>Refuses a sheet whose intrinsic spline samples exceed the available face lift allowance.</summary>
    [Test]
    public async Task Should_report_a_trim_that_does_not_lift_to_the_intrinsic_spline_samples()
    {
        var (record, _) = DisplacedSheet(.25);
        var error = await Assert.That(() => BrepTessellator.TessellateAvailable(record, Options)).Throws<NotSupportedException>();
        await Assert.That(error!.Message.Contains("off the edge", StringComparison.Ordinal)).IsTrue();
    }

    private static async Task CheckStations(BrepMesh mesh, int edgeId, EdgeRecord edge, double z)
    {
        var samples = mesh.EdgeVertices[edgeId];
        Coordinate3[] expected = [new(0, 0, 0), new(2.5, 0, z), new(5, 0, z), new(7.5, 0, z), new(10, 0, 0)];
        await Assert.That(samples.Select(i => mesh.Vertices[i]).SequenceEqual(expected)).IsTrue();
        await Assert.That(samples[0]).IsEqualTo(mesh.TopologicalVertices[edge.StartVertex!.Value]!.Value);
        await Assert.That(samples[^1]).IsEqualTo(mesh.TopologicalVertices[edge.EndVertex!.Value]!.Value);
        await Assert.That(mesh.EdgeSamplingLimits.IsEmpty).IsTrue();
    }

    private static (BrepRecord Record, int EdgeId) DisplacedSheet(double offset)
    {
        var sheet = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 10, 4));
        var edgeId = Enumerable.Range(0, sheet.Edges.Length).Single(i =>
            sheet.Vertices[sheet.Edges[i].StartVertex!.Value].Point.Y == 0 &&
            sheet.Vertices[sheet.Edges[i].EndVertex!.Value].Point.Y == 0);
        var edge = sheet.Edges[edgeId];
        var start = edge.StartVertex!.Value;
        var end = edge.EndVertex!.Value;
        sheet = sheet with
        {
            Tolerance = Zone,
            Vertices = sheet.Vertices.SetItem(start, sheet.Vertices[start] with { Tolerance = Zone })
                .SetItem(end, sheet.Vertices[end] with { Tolerance = Zone }),
            Edges = sheet.Edges.SetItem(edgeId, edge with
            {
                Curve = DisplacedSpline(sheet.Vertices[start].Point, sheet.Vertices[end].Point, offset),
                CurveLabel = null,
                Tolerance = Zone,
            }),
        };
        sheet.ValidateTopology(requireMatchingTrimParameters: true);
        return (sheet, edgeId);
    }

    private static SplineCurveRecord DisplacedSpline(Coordinate3 first, Coordinate3 last, double offset) =>
        new(1, [first with { Z = offset }, last with { Z = offset }], [0, 0, 1, 1], []);

    private static bool HasCorner(MeshTriangle triangle, int index) => triangle.A == index || triangle.B == index || triangle.C == index;
}
