using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class PortableChamferCornerTests
{
    private const double Tolerance = 1e-8;

    /// <summary>Exports the pinned facet and skew junction with exact directed trims and an output-local closing face ID.</summary>
    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_chamfer_the_complete_fan_using_along_support_setbacks(bool skew, bool placed)
    {
        var frame = placed ? Frame3d.Identity.Rotate(new(1, 2, 3), .57).Translate(new(17, -11, 5)) : Frame3d.Identity;
        var input = BrepPrimitives.CreatePyramid(frame, 20, 10).WithFaceMassAttribute(new(0), new(7, .125));
        var source = BrepConverter.ToRecordWithRadialUses(input);
        var (vertex, edges) = SelectFan(source, frame, skew ? [1, 3, 2, 2] : [2, 2, 2, 2]);
        if (placed)
            Array.Reverse(edges);

        // solidcore-ops/tests/blend_chamfer_corner.rs::a_pyramid_apex_s_four_chamfers_take_the_facet.
        // solidcore/tests/wr697_ball_corner.rs::an_irregular_apex_of_four_chamfers_is_a_corner_patch.
        var result = BrepOperations.ChamferCorner(source, vertex, edges, Tolerance);

        await Assert.That(result.HasValue).IsTrue();
        var (record, closingFaces) = result!.Value;
        await Assert.That(closingFaces.Length).IsEqualTo(1);
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        BrepConverter.ValidateRecord(exchanged);
        await Assert.That(exchanged.Faces.Length).IsEqualTo(10);
        await Assert.That(exchanged.Edges.Length).IsEqualTo(20);
        await Assert.That(exchanged.Vertices.Length).IsEqualTo(12);
        await Assert.That(exchanged.Faces[0].MassAttribute).IsEqualTo(source.Faces[0].MassAttribute);
        await Assert.That(source.Faces.Length).IsEqualTo(5);

        var body = BrepConverter.ToKernel(exchanged, validateTopology: true);
        var closing = closingFaces[0];
        await Assert.That(closing.Index).IsEqualTo(9);
        await Assert.That(exchanged.Faces[closing.Index].MassAttribute).IsNull();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetVolume(1e-10)).IsEqualTo(skew ? 1251d : 3776d / 3).Within(Tolerance);

        var face = body.GetFace(closing);
        await Assert.That(face.Plane is not null).IsEqualTo(!skew);
        if (skew)
        {
            await Assert.That(face.Surface.DegreeU).IsEqualTo(1);
            await Assert.That(face.Surface.DegreeV).IsEqualTo(1);
            var center = frame.ToWorld(new Point3d(0, 0, 8));
            await Assert.That(face.Surface.Evaluate(0, 0).OffsetFrom(center).Length).IsLessThanOrEqualTo(Tolerance);
        }
        else
        {
            await Assert.That(body.GetFaceArea(closing, 1e-10)).IsEqualTo(8d).Within(Tolerance);
        }

        var mates = new HashSet<BrepFaceId>();
        var corners = new HashSet<BrepVertexId>();
        await Assert.That(face.Loops.Length).IsEqualTo(1);
        var loop = body.GetLoop(face.Loops[0]);
        var boundary = loop.Edges.ToArray();
        await Assert.That(boundary.Length).IsEqualTo(4);
        await Assert.That(loop.TrimCount).IsEqualTo(4);
        foreach (var use in boundary)
        {
            var edge = body.GetEdge(use.Edge);
            corners.Add(edge.StartVertex!.Value);
            corners.Add(edge.EndVertex!.Value);
            var radial = body.GetRadialEdgeUses(use.Edge).ToArray();
            await Assert.That(radial.Length).IsEqualTo(2);
            await Assert.That(radial.Count(item => item.Face == closing)).IsEqualTo(1);
            var mate = radial.Single(item => item.Face != closing).Face;
            await Assert.That(mates.Add(mate)).IsTrue();
            await Assert.That(mate.Index).IsGreaterThanOrEqualTo(source.Faces.Length);
            await Assert.That(mate.Index).IsLessThan(closing.Index);
            await AssertStoredDirectedTrims(body, exchanged, use.Edge, radial);
        }
        await Assert.That(corners.Count).IsEqualTo(4);
        Point3d[] expected = skew ? [new(1.5, .5, 8.5), new(1, 2, 8), new(-2.5, -.5, 7.5), new(0, -2, 8)]
            : [new(2, 0, 8), new(0, 2, 8), new(-2, 0, 8), new(0, -2, 8)];
        foreach (var point in expected)
        {
            var world = frame.ToWorld(point);
            await Assert.That(corners.Any(id => body.GetVertex(id).Point.OffsetFrom(world).Length <= Tolerance)).IsTrue();
        }
    }

    /// <summary>Round-trips the native five- and six-edge junctions with their outward face order and exact directed joins.</summary>
    [Test]
    [Arguments(5, false, false)]
    [Arguments(5, true, true)]
    [Arguments(6, false, true)]
    [Arguments(6, true, false)]
    public async Task Should_write_every_bilinear_patch_with_exact_radial_uses(int count, bool placed, bool reordered)
    {
        var frame = placed ? Frame3d.Identity.Rotate(new(1, 2, 3), .57).Translate(new(17, -11, 5)) : Frame3d.Identity;
        double[] ballOffsets = count == 5 ? [1, 2, 1.5, 2.5, 1] : [1, 2, 1.5, 2.5, 1, 2];
        var (source, tip, edges) = ReadPortableFan(frame, ballOffsets);
        if (reordered)
            Array.Reverse(edges);

        var result = BrepOperations.ChamferCorner(source, tip, edges, Tolerance);

        await Assert.That(result.HasValue).IsTrue();
        var (record, closingFaces) = result!.Value;
        await Assert.That(closingFaces.Length).IsEqualTo(count);
        await Assert.That(closingFaces.Distinct().Count()).IsEqualTo(count);
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        BrepConverter.ValidateRecord(exchanged);
        await Assert.That((exchanged.Faces.Length, exchanged.Edges.Length, exchanged.Vertices.Length))
            .IsEqualTo((3 * count + 1, 7 * count, 4 * count + 1));
        await Assert.That(exchanged.Faces[0].MassAttribute).IsEqualTo(source.Faces[0].MassAttribute);
        await Assert.That(source.Faces.Length).IsEqualTo(count + 1);

        var body = BrepConverter.ToKernel(exchanged, validateTopology: true);
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetVolume(1e-10)).IsEqualTo(count == 5 ? 771.1342754128 : 850.3378387820).Within(Tolerance);

        var crossings = Array.ConvertAll(ReadNativeCrossings(count), point => frame.ToWorld(point));
        var center = new Point3d(crossings.Average(point => point.X), crossings.Average(point => point.Y), crossings.Average(point => point.Z));
        var middles = crossings.Select((point, i) => Midpoint(point, crossings[(i + 1) % count])).ToArray();
        var order = new int[count];
        for (var i = 0; i < count; i++)
        {
            var id = closingFaces[i];
            await Assert.That((uint)id.Index < (uint)exchanged.Faces.Length).IsTrue();
            await Assert.That(exchanged.Faces[id.Index].MassAttribute).IsNull();
            var face = body.GetFace(id);
            var surface = face.Surface;
            await Assert.That((surface.DegreeU, surface.DegreeV)).IsEqualTo((1, 1));
            await Assert.That(face.Loops.Length).IsEqualTo(1);
            await Assert.That(body.GetLoop(face.Loops[0]).TrimCount).IsEqualTo(4);

            var crossing = surface.Evaluate(1, 1);
            var at = Array.FindIndex(crossings, point => IsNear(crossing, point));
            await Assert.That(at).IsGreaterThanOrEqualTo(0);
            order[i] = at;
            await Assert.That(IsNear(surface.Evaluate(0, 0), center)).IsTrue();
            await Assert.That(IsNear(surface.Evaluate(1, 0), middles[(at + count - 1) % count])).IsTrue();
            await Assert.That(IsNear(surface.Evaluate(0, 1), middles[at])).IsTrue();
        }

        for (var i = 0; i < count; i++)
        {
            var next = (i + 1) % count;
            var at = order[i];
            var adjacent = order[next];
            await Assert.That(adjacent).IsEqualTo((at + 1) % count);
            var first = closingFaces[i];
            var second = closingFaces[next];
            var spoke = await ReadJoin(center, middles[at]);
            await Assert.That(spoke.Contains(first) && spoke.Contains(second)).IsTrue();

            var firstHalf = await ReadJoin(crossings[at], middles[at]);
            var secondHalf = await ReadJoin(middles[at], crossings[adjacent]);
            await Assert.That(firstHalf.Contains(first) && secondHalf.Contains(second)).IsTrue();
            var bevel = firstHalf.Single(id => id != first);
            await Assert.That(secondHalf.Single(id => id != second)).IsEqualTo(bevel);
            await Assert.That(closingFaces.Contains(bevel)).IsFalse();
            await Assert.That(body.GetFace(bevel).Plane).IsNotNull();
            await Assert.That(FindEdges(crossings[at], crossings[adjacent])).IsEmpty();
        }

        BrepEdgeId[] FindEdges(Point3d a, Point3d b) =>
            Enumerable.Range(0, body.Edges.Length).Select(index => new BrepEdgeId(index)).Where(id =>
            {
                var edge = body.GetEdge(id);
                if (edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                    return false;
                var p = body.GetVertex(start).Point;
                var q = body.GetVertex(end).Point;
                return IsNear(a, p) && IsNear(b, q) || IsNear(a, q) && IsNear(b, p);
            }).ToArray();

        async Task<BrepFaceId[]> ReadJoin(Point3d a, Point3d b)
        {
            var ids = FindEdges(a, b);
            await Assert.That(ids.Length).IsEqualTo(1);
            var id = ids[0];
            var radial = body.GetRadialEdgeUses(id).ToArray();
            await Assert.That(radial.Length).IsEqualTo(2);
            await AssertStoredDirectedTrims(body, exchanged, id, radial);
            return Array.ConvertAll(radial, use => use.Face);
        }
    }

    /// <summary>Round-trips all-coplanar five- and six-edge junctions as one face with exact radial uses.</summary>
    [Test]
    [Arguments(5, false)]
    [Arguments(5, true)]
    [Arguments(6, false)]
    [Arguments(6, true)]
    public async Task Should_write_one_planar_facet_for_coplanar_crossings(int count, bool placed)
    {
        var frame = placed ? Frame3d.Identity.Rotate(new(1, 2, 3), .57).Translate(new(17, -11, 5)) : Frame3d.Identity;
        var (source, tip, edges) = ReadPortableFan(frame, Enumerable.Repeat(1d, count).ToArray());
        if (placed)
            Array.Reverse(edges);

        var result = BrepOperations.ChamferCorner(source, tip, edges, Tolerance);

        await Assert.That(result.HasValue).IsTrue();
        var (record, closingFaces) = result!.Value;
        await Assert.That(closingFaces.Length).IsEqualTo(1);
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        BrepConverter.ValidateRecord(exchanged);
        await Assert.That((exchanged.Faces.Length, exchanged.Edges.Length, exchanged.Vertices.Length))
            .IsEqualTo((2 * count + 2, 5 * count, 3 * count));
        await Assert.That(exchanged.Faces[0].MassAttribute).IsEqualTo(source.Faces[0].MassAttribute);

        var body = BrepConverter.ToKernel(exchanged, validateTopology: true);
        var facet = closingFaces[0];
        await Assert.That((uint)facet.Index < (uint)exchanged.Faces.Length).IsTrue();
        await Assert.That(exchanged.Faces[facet.Index].MassAttribute).IsNull();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();

        // Exact regular-pyramid section integrals are exercised in PlanarChamferFacetTests.
        var (tipHeight, tipRadius, area, volume) = count == 5
            ? (9.039034371061895, .777437524821136, 1.4370680445459636, 784.9869843991057)
            : (9.12712843905603, .7559289460184544, 1.4846149779161801, 860.9327007254765);
        await Assert.That(body.GetVolume(1e-10)).IsEqualTo(volume).Within(Tolerance);
        await Assert.That(body.GetFaceArea(facet, 1e-10)).IsEqualTo(area).Within(Tolerance);

        var face = body.GetFace(facet);
        await Assert.That(face.Plane).IsNotNull();
        await Assert.That(face.Loops.Length).IsEqualTo(1);
        var loop = body.GetLoop(face.Loops[0]);
        await Assert.That(loop.TrimCount).IsEqualTo(count);
        var mates = new HashSet<BrepFaceId>();
        var border = new HashSet<BrepVertexId>();
        foreach (var use in loop.Edges.ToArray())
        {
            var radial = body.GetRadialEdgeUses(use.Edge).ToArray();
            await Assert.That(radial.Length).IsEqualTo(2);
            var mate = radial.Single(item => item.Face != facet).Face;
            await Assert.That(mates.Add(mate)).IsTrue();
            await Assert.That(mate.Index >= source.Faces.Length && mate.Index < facet.Index).IsTrue();
            var edge = body.GetEdge(use.Edge);
            border.Add(edge.StartVertex!.Value);
            border.Add(edge.EndVertex!.Value);
            await AssertStoredDirectedTrims(body, exchanged, use.Edge, radial);
        }

        await Assert.That(border.Count).IsEqualTo(count);
        for (var i = 0; i < count; i++)
        {
            var (sin, cos) = Math.SinCos((2 * i - 1) * Math.PI / count);
            var expected = frame.ToWorld(new Point3d(tipRadius * cos, tipRadius * sin, tipHeight));
            await Assert.That(border.Count(id => IsNear(body.GetVertex(id).Point, expected))).IsEqualTo(1);
        }

        await Assert.That(source.Faces.Length).IsEqualTo(count + 1);
    }

    /// <summary>Refuses a five- or six-edge selection when one bevel cuts a nonincident crossing.</summary>
    [Test]
    [Arguments(5, 4d)]
    [Arguments(6, 5d)]
    public async Task Should_refuse_nonincident_bevel_overlap(int count, double overlapOffset)
    {
        var ballOffsets = Enumerable.Repeat(1d, count).ToArray();
        ballOffsets[0] = overlapOffset;
        var (source, tip, overlapping) = ReadPortableFan(Frame3d.Identity, ballOffsets);
        await Assert.That(BrepOperations.ChamferCorner(source, tip, overlapping).HasValue).IsFalse();
    }

    /// <summary>Rejects invalid IDs, setbacks and duplicate picks, and returns no result for unsupported selections.</summary>
    [Test]
    public async Task Should_refuse_malformed_picks_and_incomplete_fans()
    {
        var source = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreatePyramid(Frame3d.Identity, 20, 10));
        var (vertex, edges) = SelectFan(source, Frame3d.Identity, [2, 2, 2, 2]);
        await Assert.That(BrepOperations.ChamferCorner(source, vertex, edges.AsSpan(0, 3)).HasValue).IsFalse();
        await Assert.That(BrepOperations.ChamferCorner(source, new(0), edges).HasValue).IsFalse();
        Action noEdges = () => BrepOperations.ChamferCorner(source, vertex, []);
        Action badVertex = () => BrepOperations.ChamferCorner(source, new(source.Vertices.Length), edges);
        Action badEdge = () => BrepOperations.ChamferCorner(source, vertex, [(new(source.Edges.Length), 1d), .. edges[1..]]);
        Action repeated = () => BrepOperations.ChamferCorner(source, vertex, [edges[1], .. edges[1..]]);
        Action badSetback = () => BrepOperations.ChamferCorner(source, vertex, [(edges[0].Edge, double.NaN), .. edges[1..]]);
        Action largeSetback = () => BrepOperations.ChamferCorner(source, vertex, [(edges[0].Edge, 1e6 + 1), .. edges[1..]]);
        Action badTolerance = () => BrepOperations.ChamferCorner(source, vertex, edges, tolerance: 0);
        await Assert.That(noEdges).Throws<ArgumentException>();
        await Assert.That(badVertex).Throws<ArgumentOutOfRangeException>();
        await Assert.That(badEdge).Throws<ArgumentOutOfRangeException>();
        await Assert.That(repeated).Throws<ArgumentException>();
        await Assert.That(badSetback).Throws<ArgumentOutOfRangeException>();
        await Assert.That(largeSetback).Throws<ArgumentOutOfRangeException>();
        await Assert.That(badTolerance).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Refuses authored data that ordinary geometry import would silently remove.</summary>
    [Test]
    public async Task Should_refuse_a_portable_label_dropped_by_import()
    {
        var input = BrepPrimitives.CreatePyramid(Frame3d.Identity, 20, 10);
        var source = BrepConverter.ToRecordWithRadialUses(input);
        var (vertex, edges) = SelectFan(source, Frame3d.Identity, [2, 2, 2, 2]);
        var baseForm = (SplineSurfaceRecord)SurfaceConverter.ToRecord(input.GetFace(new(0)).NurbsForm);
        var unlabeled = source.Faces[0] with { Plane = null, Surface = baseForm };
        var plain = source with { Faces = source.Faces.SetItem(0, unlabeled) };
        var labeled = plain with
        {
            Faces = plain.Faces.SetItem(0, unlabeled with { SurfaceLabel = new BallPatchSurfaceRecord(new(0, 0, 10), 10) }),
        };
        BrepConverter.ValidateRecord(labeled);
        var normalized = BrepConverter.ToKernel(labeled, validateTopology: true);
        await Assert.That(normalized.GetFace(new(0)).SurfaceLabel).IsNull();

        await Assert.That(BrepOperations.ChamferCorner(plain, vertex, edges).HasValue).IsTrue();
        await Assert.That(BrepOperations.ChamferCorner(labeled, vertex, edges).HasValue).IsFalse();
        await Assert.That(labeled.Faces[0].SurfaceLabel).IsNotNull();
    }

    private static async Task AssertStoredDirectedTrims(Brep body, BrepRecord record, BrepEdgeId id, BrepEdgeUseReference[] radial)
    {
        var edge = body.GetEdge(id);
        var written = record.Edges[id.Index].Uses!.Value;
        await Assert.That(written.SequenceEqual(radial.Select(item =>
            new EdgeUseReferenceRecord(item.Face.Index, item.LoopIndex, item.TrimIndex, item.IsUpper)))).IsTrue();

        foreach (var occurrence in radial)
        {
            var face = record.Faces[occurrence.Face.Index];
            var trim = record.Loops[face.Loops[occurrence.LoopIndex]].Trims[occurrence.TrimIndex];
            await Assert.That(trim.Edge).IsEqualTo(id.Index);
            foreach (var t in new[] { .23, .68 })
            {
                var fraction = trim.IsReversed ? 1 - t : t;
                await Assert.That(body.TryEvaluateEdgeUseUv(occurrence, new(occurrence.Face, false), fraction,
                    out var uv, recoverMissingTrim: false)).IsTrue();
                await Assert.That(uv.IsProjected).IsFalse();
                var lifted = body.GetFace(occurrence.Face).Surface.Evaluate(uv.Point.X, uv.Point.Y);
                var point = edge.Curve.Evaluate(edge.Interval.Evaluate(t));
                await Assert.That(IsNear(lifted, point)).IsTrue();
            }
        }
    }

    private static (BrepRecord Source, BrepVertexId Tip, (BrepEdgeId Edge, double Setback)[] Edges) ReadPortableFan(
        Frame3d frame, double[] ballOffsets)
    {
        const double radius = 10;
        const double height = 10;
        var feet = new Point3d[ballOffsets.Length];
        var sector = Math.Tau / feet.Length;
        for (var i = 0; i < feet.Length; i++)
        {
            var (sin, cos) = Math.SinCos(sector * i);
            feet[i] = frame.ToWorld(new Point3d(radius * cos, radius * sin, 0));
        }

        // Adjacent unit wall normals have horizontal directions a sector apart.
        // Their negated dot product gives the interior wedge cosine in the native setback formula.
        var apothem = radius * Math.Cos(.5 * sector);
        var heightSquared = height * height;
        var apothemSquared = apothem * apothem;
        var wedgeCosine = -(heightSquared * Math.Cos(sector) + apothemSquared) / (heightSquared + apothemSquared);
        var setbackPerBallRadius = (1 + wedgeCosine) / Math.Sqrt(1 - wedgeCosine * wedgeCosine);
        var apex = frame.ToWorld(new Point3d(0, 0, height));
        var sections = feet.Select((point, i) => new LineSegment3d(point, feet[(i + 1) % feet.Length])).ToArray();
        var input = BrepPrimitives.CreateLoftToPoint(sections, apex).WithFaceMassAttribute(new(0), new(7, .125));
        var source = BrepConverter.ToRecordWithRadialUses(input);
        var vertices = input.Vertices.ToArray();
        var edgeItems = input.Edges.ToArray();
        var tip = new BrepVertexId(Array.FindIndex(vertices, vertex => IsNear(vertex.Point, apex)));
        var edges = feet.Select((point, i) =>
        {
            var far = new BrepVertexId(Array.FindIndex(vertices, vertex => IsNear(vertex.Point, point)));
            var id = new BrepEdgeId(Array.FindIndex(edgeItems, edge =>
                edge.StartVertex == tip && edge.EndVertex == far || edge.EndVertex == tip && edge.StartVertex == far));
            return (id, ballOffsets[i] * setbackPerBallRadius);
        }).ToArray();
        return (source, tip, edges);
    }

    // The intersections of the original support planes and adjacent bevel planes from
    // wr697_ball_corner.rs::five_and_six_chamfers_at_an_apex_are_bilinear_quadrilaterals.
    private static Point3d[] ReadNativeCrossings(int count) => count == 5
        ? [
            new(.628960169645099, -.456966311668625, 9.039034371061893),
            new(1.109442984114148, .456966311668631, 8.558551556592843),
            new(-.554721492057069, 1.250290892152715, 8.318310149358327),
            new(-1.554875049642275, .282420712324892, 8.07806874212379),
            new(-.017525374470466, -1.424836491496461, 8.318310149358313),
        ]
        : [
            new(1.091089451179953, -.377964473009226, 8.690692658584053),
            new(1.091089451179961, .377964473009223, 8.690692658584044),
            new(-.109108945117997, 1.322875655532290, 8.472474768348055),
            new(-1.200198396297958, .944911182523073, 8.254256878112050),
            new(-.981980506061959, -.944911182523067, 8.472474768348057),
            new(-.218217890235994, -1.133893419027682, 8.690692658584048),
        ];

    private static Point3d Midpoint(Point3d first, Point3d second) => first.Along(second.OffsetFrom(first), .5);

    private static bool IsNear(Point3d first, Point3d second) => first.OffsetFrom(second).Length <= Tolerance;

    private static (BrepVertexId Vertex, (BrepEdgeId Edge, double Setback)[] Edges) SelectFan(
        BrepRecord source, Frame3d frame, double[] sizes)
    {
        var vertex = VertexAt(new(0, 0, 10));
        Point3d[] feet = [new(10, 10, 0), new(-10, 10, 0), new(-10, -10, 0), new(10, -10, 0)];
        var scale = Math.Sqrt(2d / 3);
        var edges = new (BrepEdgeId Edge, double Setback)[feet.Length];
        for (var i = 0; i < feet.Length; i++)
        {
            var far = VertexAt(feet[i]);
            var edge = Enumerable.Range(0, source.Edges.Length).Single(index =>
            {
                var item = source.Edges[index];
                return item.StartVertex == vertex && item.EndVertex == far || item.StartVertex == far && item.EndVertex == vertex;
            });
            edges[i] = (new(edge), sizes[i] * scale);
        }
        return (new(vertex), edges);

        int VertexAt(Point3d local)
        {
            var world = frame.ToWorld(local);
            return Enumerable.Range(0, source.Vertices.Length).Single(index =>
            {
                var point = source.Vertices[index].Point;
                return new Point3d(point.X, point.Y, point.Z).OffsetFrom(world).Length <= Tolerance;
            });
        }
    }
}
