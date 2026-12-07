using System.Collections.Immutable;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class SharedVertexChartUvTests
{
    private const int ContactVertex = 6;
    private static readonly Point2d ContactUv = new(2, 2);
    private static readonly BrepTessellationOptions Options = new(.02)
    {
        UseStructuredFaceGrids = false,
        MaximumInteriorPointsPerFace = 0,
    };

    [Test]
    [Arguments(-1)]
    [Arguments(1)]
    public async Task The_same_vertex_uses_the_first_outgoing_chart_position_within_roundoff(int sign)
    {
        var exact = BrepTessellator.TessellateAll(Sheet(0), Options);
        var record = Sheet(sign * Math.ScaleB(1, -36));
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var strictPlan = BrepTessellator.Prepare(record, Options, includeOpenGeometry: true);
        var availablePlan = BrepTessellator.PrepareAvailable(record, Options);
        var meshes = new[]
        {
            BrepTessellator.TessellateAll(record, Options),
            BrepTessellator.TessellateAvailable(record, Options),
            strictPlan.Evaluate(),
            availablePlan.Evaluate(),
        };
        foreach (var mesh in meshes)
        {
            await Assert.That(mesh.UnmeshedFaces.IsEmpty).IsTrue();
            await Assert.That(mesh.UnsampledEdges.IsEmpty).IsTrue();
            await Assert.That(mesh.Triangles.Length).IsEqualTo(16);
            await Assert.That(ProjectedArea(mesh)).IsEqualTo(14).Within(1e-12);
            await Assert.That(mesh.Vertices.SequenceEqual(exact.Vertices)).IsTrue();
            await Assert.That(mesh.Triangles.SequenceEqual(exact.Triangles)).IsTrue();
            await Assert.That(mesh.TopologicalVertices.SequenceEqual(exact.TopologicalVertices)).IsTrue();
            var contact = mesh.TopologicalVertices[ContactVertex]!.Value;
            await Assert.That(mesh.Vertices[contact]).IsEqualTo(new Coordinate3(2, 2, .125));
            for (var i = 0; i < mesh.EdgeVertices.Length; i++)
                await Assert.That(mesh.EdgeVertices[i].SequenceEqual(exact.EdgeVertices[i])).IsTrue();
        }

        var fixedContact = exact.TopologicalVertices[ContactVertex]!.Value;
        await CheckContactParameters(strictPlan, fixedContact);
        await CheckContactParameters(availablePlan, fixedContact);
    }

    [Test]
    public async Task A_chart_separation_beyond_roundoff_keeps_the_boundary_refusal()
    {
        var record = Sheet(Math.ScaleB(1, -25));
        Action strict = () => BrepTessellator.TessellateAll(record, Options);
        Action available = () => BrepTessellator.TessellateAvailable(record, Options);
        Action prepareStrict = () => BrepTessellator.Prepare(record, Options, includeOpenGeometry: true);
        Action prepareAvailable = () => BrepTessellator.PrepareAvailable(record, Options);
        foreach (var tessellate in new[] { strict, available, prepareStrict, prepareAvailable })
            await Assert.That(tessellate).Throws<NotSupportedException>()
                .WithMessageMatching("*face 0*sampled boundary after facet reduction*");
    }

    [Test]
    public async Task A_large_parameter_origin_cannot_hide_an_off_edge_lift()
    {
        const double origin = 1073741824d;
        var reference = BrepTessellator.TessellateAll(Sheet(0, origin), Options);
        await Assert.That(ProjectedArea(reference)).IsEqualTo(14d);

        var record = Sheet(.25, origin);
        Action mesh = () => BrepTessellator.TessellateAll(record, Options);
        Action prepared = () => BrepTessellator.Prepare(record, Options, includeOpenGeometry: true);
        foreach (var tessellate in new[] { mesh, prepared })
            await Assert.That(tessellate).Throws<NotSupportedException>()
                .WithMessageMatching("*face 0*sampled boundary after facet reduction*");
    }

    [Test]
    public async Task A_structurally_collapsed_rational_side_cannot_certify_a_regular_chart_join()
    {
        var surface = new BSplineSurface(1, 2,
            [new(0, 0, 0), new(0, 0, 1), new(1, 1, 1), new(0, 2, 0), new(0, 2, 0), new(1, 1, 1)],
            [0, 0, 1, 1], [0, 0, 0, 1, 1, 1], [1, 1, 1, 1, 1, .2]);
        var u = new RoundedInterval(.1, .1 + Math.ScaleB(1, -36));
        await Assert.That(SurfaceCertification.TryEncloseNormal(surface, u, 1, reversed: false, out _, includeBothLimits: true))
            .IsFalse();
    }

    private static async Task CheckContactParameters(BrepTessellationPlan plan, int contact)
    {
        var parameters = new List<Point2d>();
        for (var i = 0; i < plan.Triangles.Length; i++)
        {
            var triangle = plan.Triangles[i];
            var corners = plan.GetCornerParameters(i);
            if (triangle.A == contact)
                parameters.Add(corners.A);
            if (triangle.B == contact)
                parameters.Add(corners.B);
            if (triangle.C == contact)
                parameters.Add(corners.C);
        }

        await Assert.That(parameters.Count).IsEqualTo(4);
        await Assert.That(parameters.All(uv => uv == ContactUv)).IsTrue();
    }

    private static double ProjectedArea(BrepMesh mesh) =>
        mesh.Triangles.Sum(triangle =>
        {
            var a = mesh.Vertices[triangle.A];
            var b = mesh.Vertices[triangle.B];
            var c = mesh.Vertices[triangle.C];
            return .5 * Math.Abs((b.X - a.X) * (c.Y - a.Y) - (b.Y - a.Y) * (c.X - a.X));
        });

    private static BrepRecord Sheet(double displacement, double originU = 0)
    {
        // The pinned loops_touching_at_a_shared_vertex_bound_the_face chart,
        // lifted to S(u,v) = (u,v,u²/32) to exercise the curved boundary path.
        Coordinate2[] chart =
        [
            new(0, 0), new(4, 0), new(4, 4), new(0, 4),
            new(1, 1), new(1, 3), new(2, 2), new(3, 3), new(3, 1)
        ];
        int[][] loops = [[0, 1, 2, 3], [4, 5, 6], [6, 7, 8]];
        var surface = new SplineSurfaceRecord(2, 1,
            [new(0, 0, 0), new(0, 4, 0), new(2, 0, 0), new(2, 4, 0), new(4, 0, .5), new(4, 4, .5)],
            [originU, originU, originU, originU + 4, originU + 4, originU + 4], [0, 0, 4, 4], []);
        var edges = ImmutableArray.CreateBuilder<EdgeRecord>();
        var boundaries = ImmutableArray.CreateBuilder<LoopRecord>(loops.Length);
        for (var loopIndex = 0; loopIndex < loops.Length; loopIndex++)
        {
            var cycle = loops[loopIndex];
            var trims = ImmutableArray.CreateBuilder<TrimRecord>(cycle.Length);
            for (var j = 0; j < cycle.Length; j++)
            {
                var start = cycle[j];
                var end = cycle[(j + 1) % cycle.Length];
                var a = chart[start];
                var b = chart[end];
                var middle = new Coordinate3((a.X + b.X) / 2, (a.Y + b.Y) / 2, a.X * b.X / 32);
                var edge = new SplineCurveRecord(2, [Lift(a), middle, Lift(b)], [0, 0, 0, 1, 1, 1], []);
                var u0 = loopIndex == 2 && start == ContactVertex ? new Coordinate2(a.X + displacement, a.Y) : a;
                var u1 = loopIndex == 2 && end == ContactVertex ? new Coordinate2(b.X + displacement, b.Y) : b;
                var parameter = new SplineCurve2dRecord(1,
                    [new(u0.X + originU, u0.Y), new(u1.X + originU, u1.Y)], [0, 0, 1, 1]);
                trims.Add(new(edges.Count, null, false, parameter));
                edges.Add(new(edge, 0, 1, start, end, false, null));
            }
            boundaries.Add(new(trims.MoveToImmutable()));
        }

        return new(BrepRecord.CurrentVersion, [.. chart.Select(q => new VertexRecord(Lift(q), null))],
            edges.ToImmutable(), boundaries.MoveToImmutable(), [new(surface, [0, 1, 2], false, null)],
            [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);

        static Coordinate3 Lift(Coordinate2 point) => new(point.X, point.Y, point.X * point.X / 32);
    }
}
