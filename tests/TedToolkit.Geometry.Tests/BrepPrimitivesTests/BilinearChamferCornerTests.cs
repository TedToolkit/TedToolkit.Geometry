namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class BilinearChamferCornerTests
{
    private static readonly double RootTwo = Math.Sqrt(2);
    private const double Tolerance = 1e-8;

    /// <summary>Checks the native irregular apex, its four straight joins, and its exact enclosed volume.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_close_the_irregular_pyramid_with_one_bilinear_patch(bool moved)
    {
        var frame = moved ? Frame3d.Identity.Rotate(new(1, 2, 3), .57).Translate(new(17, -11, 5)) : Frame3d.Identity;
        var source = BrepPrimitives.CreatePyramid(frame, 20, 10);
        var (tip, selected) = SelectApex(source, frame, [1, 3, 2, 2]);
        if (moved)
            Array.Reverse(selected);

        // wr697_ball_corner.rs::an_irregular_apex_of_four_chamfers_is_a_corner_patch.
        // Its bilinear cap volume is the mean of the diagonal triangulations: (3754/3 + 3752/3)/2.
        await Assert.That(source.TryInsertBilinearChamferCorner(tip, selected, out var result, out var patch, Tolerance)).IsTrue();
        var body = result!;
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo(10);
        await Assert.That(body.Edges.Length).IsEqualTo(20);
        await Assert.That(body.Vertices.Length).IsEqualTo(12);
        await Assert.That(body.GetVolume(1e-10)).IsEqualTo(1251).Within(Tolerance);
        await Assert.That(body.TryGetVolumeEnclosure(out var enclosure)).IsTrue();
        await Assert.That(enclosure.Lower).IsEqualTo(1251d).Within(Tolerance);
        await Assert.That(enclosure.Upper).IsEqualTo(1251d).Within(Tolerance);

        var face = body.GetFace(patch);
        var surface = face.Surface;
        await Assert.That(surface.DegreeU).IsEqualTo(1);
        await Assert.That(surface.DegreeV).IsEqualTo(1);
        await Assert.That(surface.DomainU).IsEqualTo((-1d, 1d));
        await Assert.That(surface.DomainV).IsEqualTo((-1d, 1d));
        Point3d[] local = [new(1.5, .5, 8.5), new(1, 2, 8), new(-2.5, -.5, 7.5), new(0, -2, 8)];
        var center = frame.ToWorld(new Point3d(local.Average(point => point.X), local.Average(point => point.Y),
            local.Average(point => point.Z)));
        await Assert.That(surface.Evaluate(0, 0).OffsetFrom(center).Length).IsLessThanOrEqualTo(Tolerance);

        var points = Array.ConvertAll(local, point => frame.ToWorld(point));
        await Assert.That(face.Loops.Length).IsEqualTo(1);
        var loop = body.GetLoop(face.Loops[0]);
        var sides = loop.Edges.ToArray();
        await Assert.That(loop.TrimCount).IsEqualTo(4);
        await Assert.That(sides.Length).IsEqualTo(4);
        await Assert.That(sides.All(use => use.UvCurve is BSplineCurve2d
            { Degree: 1, ControlPoints.Length: 2, DomainStart: 0, DomainEnd: 1 })).IsTrue();
        for (var i = 0; i < points.Length; i++)
        {
            var a = points[i];
            var b = points[(i + 1) % points.Length];
            var matching = sides.Where(use => HasEndpoints(body, body.GetEdge(use.Edge), a, b)).ToArray();
            await Assert.That(matching.Length).IsEqualTo(1);
            var shared = matching[0].Edge;
            var edge = body.GetEdge(shared);
            await Assert.That(body.GetRadialEdgeUses(shared).Length).IsEqualTo(2);
            var forward = IsAt(body, edge.StartVertex, a);
            var actual = edge.Curve.Evaluate(edge.Interval.Evaluate(forward ? .25 : .75));
            await Assert.That(actual.OffsetFrom(a.Along(b.OffsetFrom(a), .25)).Length).IsLessThanOrEqualTo(Tolerance);
        }
        var edges = body.Edges.ToArray();
        await Assert.That(edges.Any(edge => HasEndpoints(body, edge, points[0], points[2]))).IsFalse();
        await Assert.That(edges.Any(edge => HasEndpoints(body, edge, points[1], points[3]))).IsFalse();
        await Assert.That(source.GetVolume(1e-10)).IsEqualTo(4000d / 3).Within(Tolerance);
    }

    /// <summary>Separates planar closure from bilinear closure and refuses a consumed or incomplete junction.</summary>
    [Test]
    public async Task Should_refuse_coplanar_consumed_and_incomplete_junctions()
    {
        var frame = Frame3d.Identity;
        var source = BrepPrimitives.CreatePyramid(frame, 20, 10);
        var (tip, planar) = SelectApex(source, frame, [2, 2, 2, 2]);
        var (_, skew) = SelectApex(source, frame, [1, 3, 2, 2]);
        var (_, consumed) = SelectApex(source, frame, [12, 12, 12, 12]);

        await Assert.That(source.TryInsertPlanarChamferFacet(tip, planar, out _, out _)).IsTrue();
        await Assert.That(source.TryInsertPlanarChamferFacet(tip, skew, out var refusedFacet, out _)).IsFalse();
        await Assert.That(refusedFacet).IsNull();
        await Assert.That(source.TryInsertBilinearChamferCorner(tip, planar, out var coplanar, out _)).IsFalse();
        await Assert.That(coplanar).IsNull();
        await Assert.That(source.TryInsertBilinearChamferCorner(tip, consumed, out var oversized, out _)).IsFalse();
        await Assert.That(oversized).IsNull();
        await Assert.That(source.TryInsertBilinearChamferCorner(tip, skew.AsSpan(0, 3), out var incomplete, out _)).IsFalse();
        await Assert.That(incomplete).IsNull();
    }

    /// <summary>Preserves the retained base's face mass and refuses source edge mass on changed geometry.</summary>
    [Test]
    public async Task Should_preserve_retained_face_mass_and_refuse_changed_edge_mass()
    {
        var frame = Frame3d.Identity;
        BrepFaceId baseFace = new(0);
        BrepFaceMassAttribute faceMass = new(7, .125);
        BrepEdgeMassAttribute edgeMass = new(5, .125);
        var source = BrepPrimitives.CreatePyramid(frame, 20, 10).WithFaceMassAttribute(baseFace, faceMass);
        var (tip, selected) = SelectApex(source, frame, [1, 3, 2, 2]);
        var sourceEdge = selected[0].Edge;
        var attributed = source.WithEdgeMassAttribute(sourceEdge, edgeMass);

        await Assert.That(source.TryInsertBilinearChamferCorner(tip, selected, out var result, out var patch)).IsTrue();
        var body = result!;
        await Assert.That(body.GetFace(baseFace).MassAttribute).IsEqualTo(faceMass);
        await Assert.That(body.GetFace(patch).MassAttribute).IsNull();
        await Assert.That(attributed.TryInsertBilinearChamferCorner(tip, selected, out var refused, out _)).IsFalse();
        await Assert.That(refused).IsNull();
        await Assert.That(attributed.GetEdge(sourceEdge).MassAttribute).IsEqualTo(edgeMass);
    }

    private static (BrepVertexId Tip, BrepEdgeChamfer[] Selected) SelectApex(Brep source, Frame3d frame, double[] offsets)
    {
        var vertices = source.Vertices.ToArray();
        var tip = new BrepVertexId(Array.FindIndex(vertices, vertex =>
            vertex.Point.OffsetFrom(frame.ToWorld(new Point3d(0, 0, 10))).Length <= Tolerance));
        Point3d[] feet = [new(10, 10, 0), new(-10, 10, 0), new(-10, -10, 0), new(10, -10, 0)];
        var edges = source.Edges.ToArray();
        var selected = new BrepEdgeChamfer[feet.Length];
        for (var i = 0; i < feet.Length; i++)
        {
            var target = frame.ToWorld(feet[i]);
            var edge = Array.FindIndex(edges, candidate =>
                candidate.StartVertex == tip && IsAt(source, candidate.EndVertex, target) ||
                candidate.EndVertex == tip && IsAt(source, candidate.StartVertex, target));
            selected[i] = new(new(edge), offsets[i] * RootTwo);
        }
        return (tip, selected);
    }

    private static bool HasEndpoints(Brep body, BrepEdge edge, Point3d a, Point3d b) =>
        IsAt(body, edge.StartVertex, a) && IsAt(body, edge.EndVertex, b) ||
        IsAt(body, edge.StartVertex, b) && IsAt(body, edge.EndVertex, a);

    private static bool IsAt(Brep body, BrepVertexId? vertex, Point3d point) =>
        vertex is { } id && body.GetVertex(id).Point.OffsetFrom(point).Length <= Tolerance;
}
