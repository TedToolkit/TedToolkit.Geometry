namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class PlanarChamferFacetTests
{
    // The widths here are normal offsets to the supports. The native Ops regression
    // specifies the equivalent distances along the faces, 2 sqrt(2/3).
    private static readonly double Offset = 2 * Math.Sqrt(2);
    private const double Tolerance = 1e-8;

    /// <summary>Checks the pinned four-edge pyramid facet, chamfer planes, topology, and exact volume.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_close_four_chamfers_at_the_pyramid_apex(bool moved)
    {
        var frame = moved
            ? Frame3d.Identity.Rotate(new(1, 2, 3), .57).Translate(new(17, -11, 5))
            : Frame3d.Identity;
        var source = BrepPrimitives.CreatePyramid(frame, 20, 10);
        var (tip, selected) = SelectApex(source, frame, 10, [Offset, Offset, Offset, Offset]);
        if (moved)
            Array.Reverse(selected);

        // wr697_ball_corner.rs::pyramid_apex_of_four_equal_chamfers_is_a_facet.
        // At height z in [0,8], the chamfer planes clip four leg-2 triangles from
        // the side square, leaving section area 4(10-z)^2 - 8.
        await Assert.That(source.TryInsertPlanarChamferFacet(tip, selected, out var result, out var facet, Tolerance)).IsTrue();
        var body = result!;
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo(10);
        await Assert.That(body.Edges.Length).IsEqualTo(20);
        await Assert.That(body.Vertices.Length).IsEqualTo(12);
        await Assert.That(body.GetVolume(1e-10)).IsEqualTo(3776d / 3).Within(Tolerance);
        await Assert.That(body.GetFaceArea(facet, 1e-10)).IsEqualTo(8).Within(Tolerance);
        var facetPoints = ReadLocalLoop(body, facet, frame);
        await Assert.That(facetPoints.Length).IsEqualTo(4);
        Point3d[] expected = [new(2, 0, 8), new(0, 2, 8), new(-2, 0, 8), new(0, -2, 8)];
        foreach (var point in expected)
            await Assert.That(facetPoints.Any(found => found.OffsetFrom(point).Length <= Tolerance)).IsTrue();

        var faces = Enumerable.Range(0, body.Faces.Length).Select(i => ReadLocalLoop(body, new(i), frame)).ToArray();
        foreach (var xSign in new[] { -1, 1 })
        foreach (var ySign in new[] { -1, 1 })
        {
            var matches = faces.Count(loop => loop.All(p => Math.Abs(xSign * p.X + ySign * p.Y + 2 * p.Z - 18) <= Tolerance));
            await Assert.That(matches).IsEqualTo(1);
        }
        await Assert.That(source.Faces.Length).IsEqualTo(5);
        await Assert.That(source.GetVolume(1e-10)).IsEqualTo(4000d / 3).Within(Tolerance);
    }

    /// <summary>Checks the single planar facet and independent section integrals for regular five- and six-edge apexes.</summary>
    [Test]
    [Arguments(5, false)]
    [Arguments(5, true)]
    [Arguments(6, false)]
    [Arguments(6, true)]
    public async Task Should_close_all_coplanar_crossings_with_one_facet(int count, bool moved)
    {
        var frame = moved
            ? Frame3d.Identity.Rotate(new(1, 2, 3), .57).Translate(new(17, -11, 5))
            : Frame3d.Identity;
        var (source, tip, selected) = CreateRegularPyramid(frame, count);
        if (moved)
            Array.Reverse(selected);

        // chamfer.rs::facet_fails handles 4+ coplanar crossings. The stock follows the regular
        // apex fixture in wr697_ball_corner.rs, here with equal normal offsets on every edge.
        await Assert.That(source.TryInsertPlanarChamferFacet(tip, selected, out var rebuilt, out var facet, Tolerance)).IsTrue();

        var body = rebuilt!;
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length))
            .IsEqualTo((2 * count + 2, 5 * count, 3 * count));
        var face = body.GetFace(facet);
        await Assert.That(face.Plane).IsNotNull();
        await Assert.That(face.Loops.Length).IsEqualTo(1);

        const double radius = 10;
        const double height = 10;
        var halfSector = Math.PI / count;
        var sine = Math.Sin(halfSector);
        var cosine = Math.Cos(halfSector);
        var apothem = radius * cosine;
        var wallCosine = (height * height * Math.Cos(2 * halfSector) + apothem * apothem) /
            (height * height + apothem * apothem);
        var setback = (1 - wallCosine) / Math.Sqrt(1 - wallCosine * wallCosine);
        var radialCut = setback * Math.Sqrt((1 - wallCosine) / 2) * Math.Sqrt(radius * radius + height * height) / height;
        var heightFractionRemoved = radialCut / (radius * sine * sine);
        var facetHeight = height * (1 - heightFractionRemoved);
        var facetRadius = radius * heightFractionRemoved * cosine;
        var baseArea = .5 * count * radius * radius * Math.Sin(2 * halfSector);
        // Every horizontal slice loses n fixed corner triangles until their sides meet at the facet.
        var clippedArea = count * radialCut * radialCut / Math.Tan(halfSector);
        var volume = baseArea * height * (1 - Math.Pow(heightFractionRemoved, 3)) / 3 - clippedArea * facetHeight;
        var facetArea = .5 * count * facetRadius * facetRadius * Math.Sin(2 * halfSector);

        await Assert.That(body.GetVolume(1e-10)).IsEqualTo(volume).Within(Tolerance);
        await Assert.That(body.GetFaceArea(facet, 1e-10)).IsEqualTo(facetArea).Within(Tolerance);
        var points = ReadLocalLoop(body, facet, frame);
        await Assert.That(points.Length).IsEqualTo(count);
        for (var i = 0; i < count; i++)
        {
            var (sin, cos) = Math.SinCos((2 * i - 1) * halfSector);
            var expected = new Point3d(facetRadius * cos, facetRadius * sin, facetHeight);
            await Assert.That(points.Count(point => point.OffsetFrom(expected).Length <= Tolerance)).IsEqualTo(1);
        }

        var neighbors = new HashSet<BrepFaceId>();
        var boundary = body.GetLoop(face.Loops[0]).Edges.ToArray();
        foreach (var use in boundary)
        {
            var radial = body.GetRadialEdgeUses(use.Edge).ToArray();
            await Assert.That(radial.Length).IsEqualTo(2);
            var mate = radial.Single(item => item.Face != facet).Face;
            await Assert.That(neighbors.Add(mate)).IsTrue();
            await Assert.That(body.GetFace(mate).Plane).IsNotNull();
            await Assert.That(mate.Index).IsGreaterThanOrEqualTo(source.Faces.Length);
            await Assert.That(mate.Index).IsLessThan(facet.Index);
        }
    }

    /// <summary>Refuses an apex whose crossings are skew or whose bevel clips a nonincident crossing.</summary>
    [Test]
    [Arguments(5, 4d)]
    [Arguments(6, 5d)]
    public async Task Should_refuse_symmetry_breaking_and_bevel_overlap(int count, double overlapOffset)
    {
        var (source, tip, selected) = CreateRegularPyramid(Frame3d.Identity, count);
        var first = selected[0].Edge;
        // This changes the heights of two crossings while three noncollinear crossings stay fixed.
        selected[0] = new(first, 1.25);
        await Assert.That(source.TryInsertPlanarChamferFacet(tip, selected, out var skew, out _, Tolerance)).IsFalse();
        await Assert.That(skew).IsNull();

        selected[0] = new(first, overlapOffset);
        await Assert.That(source.TryInsertPlanarChamferFacet(tip, selected, out var overlap, out _, Tolerance)).IsFalse();
        await Assert.That(overlap).IsNull();
        await Assert.That(source.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(source.Faces.Length).IsEqualTo(count + 1);
    }

    /// <summary>Requires the complete four-edge fan and preserves the unrelated open-edge chamfer contract.</summary>
    [Test]
    public async Task Should_refuse_an_incomplete_or_mismatched_apex_selection()
    {
        var source = BrepPrimitives.CreatePyramid(Frame3d.Identity, 20, 10);
        var (tip, selected) = SelectApex(source, Frame3d.Identity, 10, [Offset, Offset, Offset, Offset]);
        var open = selected.Select(item => item.Edge).ToArray();
        await Assert.That(ExactRoundBuilder.TryInsertOpenChamfers(source, open, 2 * Math.Sqrt(2d / 3),
            out var independent, out _)).IsFalse();
        await Assert.That(independent).IsNull();
        await Assert.That(source.TryInsertPlanarChamferFacet(tip, selected.AsSpan(0, 3), out var incomplete, out _)).IsFalse();
        await Assert.That(incomplete).IsNull();
        await Assert.That(source.TryInsertPlanarChamferFacet(new(0), selected, out var wrongVertex, out _)).IsFalse();
        await Assert.That(wrongVertex).IsNull();
        selected[3] = selected[0];
        await Assert.That(source.TryInsertPlanarChamferFacet(tip, selected, out var repeated, out _)).IsFalse();
        await Assert.That(repeated).IsNull();
    }

    /// <summary>Refuses skew junctions and offsets whose crossings leave the source solid.</summary>
    [Test]
    public async Task Should_refuse_a_skew_or_consumed_facet()
    {
        var source = BrepPrimitives.CreatePyramid(Frame3d.Identity, 20, 10);
        // The skew pyramid case in wr697_ball_corner.rs uses a bilinear corner;
        // these four rail crossings cannot support a planar facet.
        var (tip, skew) = SelectApex(source, Frame3d.Identity, 10, [.5 * Offset, 1.5 * Offset, Offset, Offset]);
        await Assert.That(source.TryInsertPlanarChamferFacet(tip, skew, out var noPlane, out _)).IsFalse();
        await Assert.That(noPlane).IsNull();
        var (_, oversized) = SelectApex(source, Frame3d.Identity, 10, [6 * Offset, 6 * Offset, 6 * Offset, 6 * Offset]);
        await Assert.That(source.TryInsertPlanarChamferFacet(tip, oversized, out var consumed, out _)).IsFalse();
        await Assert.That(consumed).IsNull();
    }

    /// <summary>Refuses the nearly tangent support fan of a valid shallow pyramid.</summary>
    [Test]
    public async Task Should_refuse_nearly_tangent_planes()
    {
        const double height = 1e-6;
        var source = BrepPrimitives.CreatePyramid(Frame3d.Identity, 20, height);
        var (tip, selected) = SelectApex(source, Frame3d.Identity, height, [1d, 1d, 1d, 1d]);
        await Assert.That(source.IsManifoldSolid).IsTrue();
        await Assert.That(source.GetVolume(1e-10)).IsGreaterThan(0);
        await Assert.That(source.TryInsertPlanarChamferFacet(tip, selected, out var result, out _)).IsFalse();
        await Assert.That(result).IsNull();
    }

    /// <summary>Retains face mass while checking fresh trims and entity zones at the requested tolerance.</summary>
    [Test]
    public async Task Should_preserve_face_mass_and_certify_the_rebuilt_tolerance()
    {
        const double sourceZone = 2e-6;
        BrepFaceId baseFace = new(0);
        BrepFaceMassAttribute mass = new(7, .125);
        var pyramid = BrepPrimitives.CreatePyramid(Frame3d.Identity, 20, 10).WithFaceMassAttribute(baseFace, mass);
        var vertices = pyramid.Vertices.ToArray();
        var edges = pyramid.Edges.ToArray();
        var faces = pyramid.Faces.ToArray();
        vertices[0] = vertices[0] with { Tolerance = sourceZone };
        edges[0] = edges[0] with { Tolerance = sourceZone };
        faces[0] = faces[0].WithTolerance(sourceZone);
        var source = new Brep(vertices, edges, pyramid.Loops.ToArray(), faces, pyramid.Shells.ToArray(), pyramid.Regions.ToArray(),
            pyramid.Tolerance);
        var (tip, selected) = SelectApex(source, Frame3d.Identity, 10, [Offset, Offset, Offset, Offset]);

        await Assert.That(source.TryInsertPlanarChamferFacet(tip, selected, out var rebuilt, out var facet, Tolerance)).IsTrue();
        var body = rebuilt!;
        await Assert.That(body.Tolerance).IsEqualTo(Tolerance);
        await Assert.That(body.Vertices.ToArray().All(vertex => vertex.Tolerance == 0)).IsTrue();
        await Assert.That(body.Edges.ToArray().All(edge => edge.Tolerance == 0)).IsTrue();
        await Assert.That(body.Faces.ToArray().All(face => face.Tolerance == 0)).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetFace(baseFace).MassAttribute).IsEqualTo(mass);
        await Assert.That(body.GetFace(facet).MassAttribute).IsNull();
        await Assert.That(source.GetFace(baseFace).MassAttribute).IsEqualTo(mass);
        await Assert.That(source.GetFace(baseFace).Tolerance).IsEqualTo(sourceZone);
        await Assert.That(source.GetEdge(new(0)).Tolerance).IsEqualTo(sourceZone);
        await Assert.That(source.GetVertex(new(0)).Tolerance).IsEqualTo(sourceZone);
    }

    /// <summary>Refuses mass on a replaced edge or vertex without losing its source data.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_refuse_edge_or_vertex_mass_without_changing_the_source(bool onEdge)
    {
        BrepEdgeMassAttribute edgeMass = new(5, .125);
        BrepVertexMassAttribute vertexMass = new(7, .25);
        var source = BrepPrimitives.CreatePyramid(Frame3d.Identity, 20, 10);
        var (tip, selected) = SelectApex(source, Frame3d.Identity, 10, [Offset, Offset, Offset, Offset]);
        var edge = selected[0].Edge;
        var attributed = onEdge ? source.WithEdgeMassAttribute(edge, edgeMass) : source.WithVertexMassAttribute(tip, vertexMass);

        await Assert.That(attributed.TryInsertPlanarChamferFacet(tip, selected, out var result, out _, Tolerance)).IsFalse();
        await Assert.That(result).IsNull();
        if (onEdge)
            await Assert.That(attributed.GetEdge(edge).MassAttribute).IsEqualTo(edgeMass);
        else
            await Assert.That(attributed.GetVertex(tip).MassAttribute).IsEqualTo(vertexMass);
        await Assert.That(attributed.Faces.Length).IsEqualTo(5);
    }

    private static (Brep Source, BrepVertexId Tip, BrepEdgeChamfer[] Selected) CreateRegularPyramid(Frame3d frame, int count)
    {
        var feet = new Point3d[count];
        for (var i = 0; i < count; i++)
        {
            var (sin, cos) = Math.SinCos(Math.Tau * i / count);
            feet[i] = new(10 * cos, 10 * sin, 0);
        }

        var placed = Array.ConvertAll(feet, point => frame.ToWorld(point));
        var sides = placed.Select((point, i) => new LineSegment3d(point, placed[(i + 1) % count])).ToArray();
        var source = BrepPrimitives.CreateLoftToPoint(sides, frame.ToWorld(new Point3d(0, 0, 10)));
        var (tip, selected) = SelectApex(source, frame, 10, feet, Enumerable.Repeat(1d, count).ToArray());
        return (source, tip, selected);
    }

    private static (BrepVertexId Tip, BrepEdgeChamfer[] Selected) SelectApex(Brep source, Frame3d frame, double height,
        double[] offsets) =>
        SelectApex(source, frame, height, [new(10, 10, 0), new(-10, 10, 0), new(-10, -10, 0), new(10, -10, 0)], offsets);

    private static (BrepVertexId Tip, BrepEdgeChamfer[] Selected) SelectApex(Brep source, Frame3d frame, double height,
        Point3d[] feet, double[] offsets)
    {
        var tip = FindVertex(new(0, 0, height));
        var selected = new BrepEdgeChamfer[feet.Length];
        for (var i = 0; i < feet.Length; i++)
        {
            var end = FindVertex(feet[i]);
            var id = Enumerable.Range(0, source.Edges.Length).Single(j =>
            {
                var edge = source.GetEdge(new(j));
                return edge.StartVertex == tip && edge.EndVertex == end || edge.StartVertex == end && edge.EndVertex == tip;
            });
            selected[i] = new(new(id), offsets[i]);
        }
        return (tip, selected);

        BrepVertexId FindVertex(Point3d local)
        {
            var expected = frame.ToWorld(local);
            return new(Enumerable.Range(0, source.Vertices.Length).Single(i =>
                source.GetVertex(new(i)).Point.OffsetFrom(expected).Length <= Tolerance));
        }
    }

    private static Point3d[] ReadLocalLoop(Brep body, BrepFaceId face, Frame3d frame)
    {
        var loop = body.GetLoop(body.GetFace(face).Loops[0]);
        var points = new Point3d[loop.Edges.Length];
        for (var i = 0; i < points.Length; i++)
        {
            var use = loop.Edges[i];
            var edge = body.GetEdge(use.Edge);
            var vertex = use.IsReversed ? edge.EndVertex : edge.StartVertex;
            points[i] = frame.ToLocal(body.GetVertex(vertex!.Value).Point);
        }
        return points;
    }
}
