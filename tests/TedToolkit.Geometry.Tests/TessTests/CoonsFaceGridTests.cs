using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class CoonsFaceGridTests
{
    [Test]
    [Arguments("trapezoid")]
    [Arguments("trapezoid-reversed")]
    [Arguments("transition")]
    [Arguments("refine")]
    [Arguments("limit")]
    [Arguments("extra-corner")]
    [Arguments("explicit-corners")]
    [Arguments("best-corners")]
    [Arguments("fold")]
    [Arguments("pole")]
    public async Task Should_match_the_pinned_coons_grid_and_preserve_boundary_segments(string name)
    {
        var observations = await SolidCoreReference.ReadObservations("coons_face_grid", "TEDTOOLKIT_COONS_FACE_GRID_REFERENCE");
        var expected = observations[name];
        var boundary = new Point2d[(int)expected[0]];
        var fixedPoints = new Point3d[boundary.Length];
        var index = 1;
        for (var i = 0; i < boundary.Length; i++)
        {
            boundary[i] = new(expected[index++], expected[index++]);
            fixedPoints[i] = new(expected[index++], expected[index++], expected[index++]);
        }
        var budget = name == "limit" ? 3 : 1000;
        var length = name switch
        {
            "refine" => double.PositiveInfinity,
            "limit" or "extra-corner" or "explicit-corners" or "best-corners" => .5,
            "fold" => .125,
            _ => 1,
        };
        var actual = name switch
        {
            "explicit-corners" => CoonsFaceGrid.TryCreateAt(boundary, fixedPoints, (0, 1, 3, 4), budget, length),
            "best-corners" => CoonsFaceGrid.TryCreateBest(boundary, fixedPoints, new(4, 6), budget, length),
            _ => CoonsFaceGrid.TryCreate(boundary, fixedPoints, new(1, 1), budget, length,
                name == "refine" ? (a, b) => double.Hypot(a.X - b.X, a.Y - b.Y) <= 2 : null),
        };

        await Assert.That(actual?.Interior.Length ?? -1).IsEqualTo((int)expected[index++]);
        if (actual is null)
            return;
        foreach (var uv in actual.Interior)
        {
            await Assert.That(uv.X).IsEqualTo(expected[index++]).Within(2e-12);
            await Assert.That(uv.Y).IsEqualTo(expected[index++]).Within(2e-12);
        }
        await Assert.That(actual.Triangles.Length * 3).IsEqualTo(expected.Length - index);
        Point2d[] points = [.. boundary, .. actual.Interior];
        var signedEdges = new Dictionary<(int A, int B), int>();
        var twiceArea = 0d;
        foreach (var (a, b, c) in actual.Triangles)
        {
            await Assert.That(a).IsEqualTo((int)expected[index++]);
            await Assert.That(b).IsEqualTo((int)expected[index++]);
            await Assert.That(c).IsEqualTo((int)expected[index++]);
            var area = points[b].OffsetFrom(points[a]).Cross(points[c].OffsetFrom(points[a]));
            await Assert.That(area).IsGreaterThan(0);
            twiceArea += area;
            CountEdge(a, b);
            CountEdge(b, c);
            CountEdge(c, a);
        }
        var ringArea = 0d;
        for (var i = 0; i < boundary.Length; i++)
        {
            var j = (i + 1) % boundary.Length;
            ringArea += boundary[i].X * boundary[j].Y - boundary[j].X * boundary[i].Y;
        }
        await Assert.That(twiceArea).IsEqualTo(Math.Abs(ringArea)).Within(2e-11);
        var increasing = ringArea > 0;
        for (var i = 0; i < boundary.Length; i++)
        {
            var j = (i + 1) % boundary.Length;
            await Assert.That(signedEdges.GetValueOrDefault(increasing ? (i, j) : (j, i))).IsEqualTo(1);
        }
        foreach (var (a, b) in signedEdges.Keys)
        {
            var next = increasing ? (a + 1) % boundary.Length : (b + 1) % boundary.Length;
            if (a >= boundary.Length || b >= boundary.Length || next != (increasing ? b : a))
                await Assert.That(signedEdges.GetValueOrDefault((b, a))).IsEqualTo(1);
        }

        void CountEdge(int a, int b) => signedEdges[(a, b)] = signedEdges.GetValueOrDefault((a, b)) + 1;
    }

    [Test]
    [Arguments(false, true, 200_000, true)]
    [Arguments(false, true, 0, false)]
    [Arguments(false, false, 200_000, false)]
    [Arguments(true, true, 200_000, true)]
    public async Task Should_mesh_the_trapezoid_without_changing_its_boundary(bool curved, bool sized, int budget, bool expectInterior)
    {
        var record = TrapezoidSheet(curved);
        double? length = sized ? 1.25 : null;
        var selected = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.025, maximumEdgeLength: length)
        {
            UseStructuredFaceGrids = true,
            MaximumInteriorPointsPerFace = budget,
            IncludeCornerNormals = true,
        });
        var baseline = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.025, maximumEdgeLength: length));
        var boundary = selected.EdgeVertices.SelectMany(edge => edge).ToHashSet();
        await Assert.That(selected.Vertices.Length > boundary.Count).IsEqualTo(expectInterior);
        await Assert.That(selected.CornerNormals.Length).IsEqualTo(selected.Triangles.Length);
        var measurement = HollowCylinderTests.MeasureMesh(selected);
        var projectedArea = 0d;
        foreach (var (a, b, c, _) in selected.Triangles)
        {
            var (p, q, r) = (selected.Vertices[a], selected.Vertices[b], selected.Vertices[c]);
            projectedArea += .5 * Math.Abs((q.X - p.X) * (r.Y - p.Y) - (q.Y - p.Y) * (r.X - p.X));
        }
        await Assert.That(projectedArea).IsEqualTo(16).Within(1e-10);
        if (curved)
            foreach (var point in selected.Vertices)
                await Assert.That(point.Z).IsEqualTo(.05 * point.X * point.X).Within(1e-10);
        await Assert.That(measurement.OpenEdges).IsEqualTo(selected.EdgeVertices.Sum(samples => samples.Length - 1));
        await Assert.That(measurement.InvalidEdges).IsEqualTo(0);
        for (var i = 0; i < selected.EdgeVertices.Length; i++)
        {
            var actual = selected.EdgeVertices[i].Select(index => selected.Vertices[index]);
            var expected = baseline.EdgeVertices[i].Select(index => baseline.Vertices[index]);
            await Assert.That(actual.SequenceEqual(expected)).IsTrue();
        }
    }

    internal static BrepRecord TrapezoidSheet(bool curved)
    {
        Coordinate2[] uv = [new(0, 0), new(10, 0), new(8, 2), new(2, 2)];
        var vertices = uv.Select(p => new VertexRecord(new(p.X, p.Y, curved ? .05 * p.X * p.X : 0), null)).ToArray();
        var edges = new EdgeRecord[uv.Length];
        var trims = new TrimRecord[uv.Length];
        for (var i = 0; i < uv.Length; i++)
        {
            var next = (i + 1) % uv.Length;
            var (a, b) = (vertices[i].Point, vertices[next].Point);
            if (curved)
            {
                var control = new Coordinate3(.5 * (a.X + b.X), .5 * (a.Y + b.Y), .05 * a.X * b.X);
                edges[i] = new(new SplineCurveRecord(2, [a, control, b], [0, 0, 0, 1, 1, 1], []), 0, 1, i, next, false, null);
            }
            else
                edges[i] = new(new SegmentRecord(a, b), 0, 1, i, next, false, null);
            trims[i] = new(i, null, false, new SplineCurve2dRecord(1, [uv[i], uv[next]], [0, 0, 1, 1]));
        }
        var plane = new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0));
        var face = curved
            ? new FaceRecord(new SplineSurfaceRecord(2, 1, [new(0, 0, 0), new(0, 2, 0), new(5, 0, 0),
                new(5, 2, 0), new(10, 0, 5), new(10, 2, 5)], [0, 0, 0, 10, 10, 10], [0, 0, 2, 2], []), [0], false, null)
            : FaceRecord.FromPlane(plane, new(0, 0, 10, 2), [0]);
        return new(BrepRecord.CurrentVersion, [.. vertices], [.. edges], [new([.. trims])],
            [face],
            [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
    }
}
