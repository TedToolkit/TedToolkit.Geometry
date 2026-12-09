using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests.BrepTessellatorTests;

internal sealed class PeriodicSeamSagInsertionTests
{
    /// <summary>Splits the two-use chart lift while keeping its coincident authored side at the original edge stations.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_split_the_periodic_diagonal_at_its_own_chart_midpoint(bool shape)
    {
        var input = Sheet(.1);
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var options = Settings(1, shape);
        var plan = BrepTessellator.Prepare(input, options, includeOpenGeometry: true);
        var mesh = plan.Evaluate();
        var direct = BrepTessellator.TessellateAll(input, options);

        await Assert.That(plan.FixedVertexCount).IsEqualTo(6);
        await Assert.That(mesh.Vertices.Length).IsEqualTo(7);
        await Assert.That(mesh.Triangles.Length).IsEqualTo(7);
        await Assert.That(mesh.EdgeVertices.Select(edge => edge.Length).SequenceEqual(new[] { 5, 2, 2, 2 })).IsTrue();
        await Assert.That(mesh.EdgeVertices[0][0]).IsEqualTo(mesh.EdgeVertices[0][^1]);
        await Assert.That(mesh.EdgeVertices.SelectMany(edge => edge).Distinct().Order().SequenceEqual(Enumerable.Range(0, 6))).IsTrue();
        await Assert.That(direct.Vertices.SequenceEqual(mesh.Vertices)).IsTrue();
        await Assert.That(direct.Triangles.SequenceEqual(mesh.Triangles)).IsTrue();

        var surface = BrepConverter.ToKernel(input).GetFace(new(0)).Surface;
        var midpoint = new Point2d(Math.PI / 10, 50);
        var evaluated = surface.Evaluate(midpoint.X, midpoint.Y);
        const int inserted = 6;
        var point = mesh.Vertices[inserted];
        await Assert.That(point.X).IsEqualTo(evaluated.X).Within(1e-13);
        await Assert.That(point.Y).IsEqualTo(evaluated.Y).Within(1e-13);
        await Assert.That(point.Z).IsEqualTo(evaluated.Z).Within(1e-13);

        var uses = new Dictionary<(int, int), int>();
        var insertedUses = 0;
        for (var i = 0; i < mesh.Triangles.Length; i++)
        {
            var (a, b, c) = plan.GetCornerParameters(i);
            var t = mesh.Triangles[i];
            await Assert.That(b.OffsetFrom(a).Cross(c.OffsetFrom(a))).IsGreaterThan(0);
            var corner = t.A == inserted ? a : t.B == inserted ? b : t.C == inserted ? c : (Point2d?)null;
            if (corner is { } uv)
            {
                insertedUses++;
                await Assert.That(uv.X).IsEqualTo(midpoint.X).Within(1e-13);
                await Assert.That(uv.Y).IsEqualTo(midpoint.Y).Within(1e-13);
            }
            Count(t.A, t.B);
            Count(t.B, t.C);
            Count(t.C, t.A);
        }
        await Assert.That(insertedUses).IsEqualTo(4);
        foreach (var edge in mesh.EdgeVertices)
            for (var i = 1; i < edge.Length; i++)
                await Assert.That(uses[Side(edge[i - 1], edge[i])]).IsEqualTo(1);
        await Assert.That(uses.Values.Count(count => count == 1)).IsEqualTo(7);
        await Assert.That(uses.Values.All(count => count is 1 or 2)).IsTrue();

        void Count(int a, int b)
        {
            var side = Side(a, b);
            uses[side] = uses.GetValueOrDefault(side) + 1;
        }
    }

    /// <summary>Keeps the existing held-only path when the caller allows zero interior points.</summary>
    [Test]
    public async Task Should_remain_boundary_only_with_no_interior_budget()
    {
        var plan = BrepTessellator.Prepare(Sheet(.1), Settings(0, true), includeOpenGeometry: true);
        await Assert.That(plan.VertexCount).IsEqualTo(plan.FixedVertexCount);
        await Assert.That(plan.EdgeVertices[1].Length).IsGreaterThan(2);
    }

    /// <summary>Reports the measured angle when the seam split spends the final point and leaves a sharper triangle.</summary>
    [Test]
    public async Task Should_report_a_new_angle_deficit_when_the_seam_split_spends_the_budget()
    {
        const double minimum = .006;
        var options = new BrepTessellationOptions(2.5)
        {
            RefineSurfaceInterior = true,
            MaximumInteriorPointsPerFace = 1,
            MinimumTriangleAngleRadians = minimum,
        };
        var plan = BrepTessellator.Prepare(Sheet(.1), options, includeOpenGeometry: true);
        var mesh = plan.Evaluate();
        var actual = mesh.Triangles.Min(t => Math.Min(Angle(t.A, t.B, t.C),
            Math.Min(Angle(t.B, t.C, t.A), Angle(t.C, t.A, t.B))));
        var report = mesh.FaceShapingLimits.Single();

        await Assert.That(plan.VertexCount - plan.FixedVertexCount).IsEqualTo(1);
        await Assert.That(mesh.EdgeVertices.Select(edge => edge.Length).SequenceEqual(new[] { 5, 2, 2, 2 })).IsTrue();
        await Assert.That(actual).IsLessThan(minimum);
        await Assert.That(report.MinimumAngleRadians).IsEqualTo(actual).Within(1e-12);
        await Assert.That(report.Reason).IsEqualTo(FaceShapingLimitReason.PointBudget);

        double Angle(int tip, int left, int right)
        {
            var a = Point(tip);
            var u = Point(left).OffsetFrom(a);
            var v = Point(right).OffsetFrom(a);
            return Math.Atan2(u.Cross(v).Length, u.Dot(v));
        }

        Point3d Point(int index)
        {
            var point = mesh.Vertices[index];
            return new(point.X, point.Y, point.Z);
        }
    }

    /// <summary>Leaves a periodic chart unchanged when no two-use lift aliases a retained side.</summary>
    [Test]
    public async Task Should_keep_the_ordinary_facets_when_there_is_no_periodic_diagonal_alias()
    {
        var input = Sheet(.4);
        var held = BrepTessellator.Prepare(input, Settings(0, true), includeOpenGeometry: true);
        var available = BrepTessellator.Prepare(input, Settings(16, true), includeOpenGeometry: true);
        await Assert.That(available.VertexCount).IsEqualTo(7);
        await Assert.That(available.FixedVertexCount).IsEqualTo(available.VertexCount);
        await Assert.That(available.EdgeVertices.Select(edge => edge.Length).SequenceEqual(new[] { 5, 2, 3, 2 })).IsTrue();
        await Assert.That(available.Triangles.SequenceEqual(held.Triangles)).IsTrue();
    }

    private static BrepTessellationOptions Settings(int budget, bool shape) => new(2.5)
    {
        RefineSurfaceInterior = true,
        MaximumInteriorPointsPerFace = budget,
        MinimumTriangleAngleRadians = shape ? 1e-6 : null,
    };

    private static (int, int) Side(int a, int b) => (Math.Min(a, b), Math.Max(a, b));

    private static BrepRecord Sheet(double fraction)
    {
        var carrier = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(Frame3d.Identity, 1, 100));
        var wall = Enumerable.Range(0, carrier.Faces.Length).Single(i => carrier.Faces[i].SurfaceLabel is CylinderSurfaceRecord);
        var face = carrier.Faces[wall];
        var surface = BrepConverter.ToKernel(carrier).GetFace(new(wall)).Surface;
        var (u0, u1) = surface.DomainU;
        var (v0, v1) = surface.DomainV;
        var bottom = carrier.Loops[face.Loops.Single()].Trims[0];
        var rim = carrier.Edges[bottom.Edge.GetValueOrDefault()] with { StartVertex = 0, EndVertex = 0 };
        var domain = new FaceDomainRecord(u0, v0, u1, v1);

        // At the bottom, left and right are different chart copies of the same model vertex.
        // The proximal upper corner keeps the diagonal from the left copy while the trim uses the right copy.
        var left = new Point2d(u0, v0);
        var right = new Point2d(u1, v0);
        var q = new Point2d(double.Lerp(u0, u1, fraction), v1);
        var p = new Point2d(u0, v1);
        var points = new[] { left, q, p }.Select(uv => surface.Evaluate(uv.X, uv.Y))
            .Select(x => new Coordinate3(x.X, x.Y, x.Z)).ToArray();
        EdgeRecord[] edges =
        [
            rim,
            new(Trace(right, q), 0, 1, 0, 1, false, null),
            new(Trace(p, q), 0, 1, 2, 1, false, null),
            new(new SegmentRecord(points[0], points[2]), 0, 1, 0, 2, false, null),
        ];
        TrimRecord[] trims =
        [
            bottom with { Edge = 0 },
            new(1, null, false, Trim(right, q)),
            new(2, null, true, Trim(p, q)),
            new(3, null, true, Trim(left, p)),
        ];
        return new(BrepRecord.CurrentVersion, [.. points.Select(x => new VertexRecord(x, null))], [.. edges],
            [new([.. trims])], [face with { Loops = [0] }], [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);

        CurveOnSurfaceRecord Trace(Point2d a, Point2d b) =>
            new(face.Surface!, new(1, [new(a.X, a.Y, 0), new(b.X, b.Y, 0)], [0, 0, 1, 1], []), domain);

        static SplineCurve2dRecord Trim(Point2d a, Point2d b) => new(1, [new(a.X, a.Y), new(b.X, b.Y)], [0, 0, 1, 1]);
    }
}
