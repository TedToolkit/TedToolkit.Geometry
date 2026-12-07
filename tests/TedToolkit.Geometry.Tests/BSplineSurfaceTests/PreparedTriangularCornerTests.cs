using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class PreparedTriangularCornerTests
{
    [Test]
    [Arguments("scalene", -1)]
    [Arguments("symmetric", -1)]
    [Arguments("rail-edge", 2)]
    [Arguments("rail-join", 0)]
    [Arguments("end-vertex", 2)]
    [Arguments("face-supported", 2)]
    public async Task Should_match_the_native_collapsed_side_and_close_the_retained_solid(string fixture, int requestedApex)
    {
        var original = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        var points = Triangle(fixture == "symmetric");
        var retained = OpenCap(original, points);
        var (rim, vertices) = ReadRim(retained, points);
        BrepBoundaryPoint? support = fixture == "face-supported" ? ReadSupport(retained, rim[requestedApex], points[requestedApex]) : null;
        var success = ExactRoundBuilder.TryClosePreparedTriangularCorner(retained, rim, out var solid,
            apex: requestedApex < 0 ? null : vertices[requestedApex], apexSupport: support, tangencyToleranceRadians: .007);
        await Assert.That(success).IsTrue();
        await Assert.That(retained.IsManifoldSolid).IsFalse();
        await Assert.That(solid!.IsManifoldSolid).IsTrue();

        var rows = await SolidCoreReference.ReadObservations("prepared_triangle_corner",
            "TEDTOOLKIT_PREPARED_TRIANGLE_CORNER_REFERENCE");
        var row = rows[fixture];
        await Assert.That(solid.Faces.Length - retained.Faces.Length).IsEqualTo((int)row[0]);
        await Assert.That(rim.Length).IsEqualTo((int)row[1]);
        await Assert.That(vertices.Distinct().Count()).IsEqualTo((int)row[2]);
        await Assert.That(solid.Vertices.Length).IsEqualTo(retained.Vertices.Length);
        await Assert.That(solid.Edges.Length).IsEqualTo(retained.Edges.Length);
        var patch = solid.GetFace(new(retained.Faces.Length)).Surface;
        (double U, double V)[] samples = [(0, 1), (.5, 1), (1, 1), (.2, .25), (.6, .4), (.4, .8)];
        for (var i = 0; i < samples.Length; i++)
        {
            var uv = samples[i];
            var expected = new Point3d(row[3 + 3 * i], row[4 + 3 * i], row[5 + 3 * i]);
            await Assert.That(patch.Evaluate(uv.U, uv.V).OffsetFrom(expected).Length).IsLessThan(2e-8);
        }

        var record = BrepConverter.ToRecord(solid);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Loops.SelectMany(loop => loop.Trims).Count(trim => trim.SingularVertex.HasValue))
            .IsEqualTo(1);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(restored.IsManifoldSolid).IsTrue();
        await Assert.That(restored.GetVolume()).IsEqualTo(original.GetVolume()).Within(2e-8);
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.005, maximumEdgeLength: .2));
        await Assert.That(mesh.GetFacesWithTriangles(restored.Faces.Length).All(covered => covered)).IsTrue();
    }

    [Test]
    public async Task Should_close_a_triangle_and_square_in_one_operation_and_refuse_a_disconnected_rim()
    {
        var original = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        var triangle = Triangle(symmetric: false);
        Point3d[] square = [new(.25, .25, 0), new(.75, .25, 0), new(.75, .75, 0), new(.25, .75, 0)];
        var retained = OpenCap(OpenCap(original, triangle), square);
        var (three, _) = ReadRim(retained, triangle);
        var (four, _) = ReadRim(retained, square);
        var closed = ExactRoundBuilder.TryClosePreparedCorners(retained, [three, four], out var solid);
        await Assert.That(closed).IsTrue();
        await Assert.That(solid!.IsManifoldSolid).IsTrue();
        await Assert.That(solid.Faces.Length).IsEqualTo(retained.Faces.Length + 2);
        await Assert.That(solid.GetVolume()).IsEqualTo(original.GetVolume()).Within(2e-8);
        await Assert.That(retained.IsManifoldSolid).IsFalse();
        three[1] = three[1] with { IsReversed = !three[1].IsReversed };
        await Assert.That(ExactRoundBuilder.TryClosePreparedCorners(retained, [three, four], out var disconnected)).IsFalse();
        await Assert.That(disconnected).IsNull();
    }

    [Test]
    public async Task Should_refuse_an_apex_outside_the_rim_and_a_support_point_off_the_apex()
    {
        var original = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        var points = Triangle(symmetric: false);
        var retained = OpenCap(original, points);
        var (rim, vertices) = ReadRim(retained, points);
        var outside = Enumerable.Range(0, retained.Vertices.Length).Select(i => new BrepVertexId(i))
            .First(id => !vertices.Contains(id));
        await Assert.That(ExactRoundBuilder.TryClosePreparedTriangularCorner(retained, rim, out var solid, apex: outside))
            .IsFalse();
        await Assert.That(solid).IsNull();
        var incorrect = ReadSupport(retained, rim[1], points[1]) with { Point = points[2] };
        await Assert.That(ExactRoundBuilder.TryClosePreparedTriangularCorner(retained, rim, out var badSupport,
            apex: vertices[2], apexSupport: incorrect)).IsFalse();
        await Assert.That(badSupport).IsNull();
        await Assert.That(retained.IsManifoldSolid).IsFalse();
    }

    [Test]
    [Arguments("straight", false)]
    [Arguments("curved", true)]
    public async Task Should_join_the_original_and_extended_rim_like_solidcore(string fixture, bool curved)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        Point3d[] points = curved
            ? [new(.48, .18, 1), new(.82, .23, 1), new(.35, .75, 1), new(.15, .25, 1)]
            : [new(.48, .2, 1), new(.82, .2, 1), new(.35, .75, 1), new(.15, .2, 1)];
        ICurve3d[] curves = [
            curved ? new BSplineCurve(2, [points[0], new(.61, .18, 1), points[1]], [0, 0, 0, 1, 1, 1])
                : new LineSegment3d(points[0], points[1]),
            new LineSegment3d(points[1], points[2]),
            new LineSegment3d(points[2], points[3]),
            curved ? new BSplineCurve(2, [points[3], new(.36, .18, 1), points[0]], [0, 0, 0, 1, 1, 1])
                : new LineSegment3d(points[3], points[0]),
        ];
        var retained = OpenCap(box, curves, 1);
        var (rim, _) = ReadRim(retained, points);
        await Assert.That(ExactRoundBuilder.TryClosePreparedMixedCorner(retained, rim, rim[1].Edge, rim[3].Edge,
            out var separated)).IsFalse();
        await Assert.That(separated).IsNull();

        var closed = ExactRoundBuilder.TryClosePreparedMixedCorner(retained, rim, rim[0].Edge, rim[3].Edge,
            out var solid, tangencyToleranceRadians: .007);
        await Assert.That(closed).IsTrue();
        await Assert.That(solid!.IsManifoldSolid).IsTrue();
        await Assert.That(retained.IsManifoldSolid).IsFalse();
        await Assert.That(solid.GetVolume()).IsEqualTo(box.GetVolume()).Within(2e-8);

        var rows = await SolidCoreReference.ReadObservations("prepared_mixed_corner",
            "TEDTOOLKIT_PREPARED_MIXED_CORNER_REFERENCE");
        var row = rows[fixture];
        await Assert.That(solid.Faces.Length - retained.Faces.Length).IsEqualTo((int)row[0]);
        await Assert.That(retained.Edges.Length - solid.Edges.Length).IsEqualTo(rim.Length - (int)row[21]);
        await Assert.That(retained.Vertices.Length - solid.Vertices.Length).IsEqualTo(points.Length - (int)row[22]);

        var (triangle, _) = ReadRim(solid, [points[3], points[1], points[2]]);
        var joined = triangle[0];
        var edge = solid.GetEdge(joined.Edge);
        var radial = solid.GetRadialEdgeUses(joined.Edge).ToArray();
        await Assert.That(radial.Length).IsEqualTo(2);
        var faces = radial.Select(use => solid.GetFace(use.Face)).ToArray();
        var trims = radial.Select((use, i) => solid.GetLoop(faces[i].Loops[use.LoopIndex])
            .Edges.ToArray().Single(trim => trim.Edge == joined.Edge)).ToArray();
        double[] fractions = [0, .2, .5, .8, 1];
        for (var i = 0; i < fractions.Length; i++)
        {
            var fraction = joined.IsReversed ? 1 - fractions[i] : fractions[i];
            var t = edge.Interval.Evaluate(fraction);
            var position = edge.Curve.Evaluate(t);
            var start = 23 + 5 * i;
            var expected = new Point3d(row[start], row[start + 1], row[start + 2]);
            await Assert.That(position.OffsetFrom(expected).Length).IsLessThan(2e-8);
            var expectedLift = new Point3d(row[start + 3], row[start + 4], 1);
            for (var j = 0; j < faces.Length; j++)
            {
                var uv = trims[j].ParameterCurve.Evaluate(t);
                await Assert.That(faces[j].Surface.Evaluate(uv.X, uv.Y).OffsetFrom(expectedLift).Length).IsLessThan(2e-8);
            }
        }
        var patch = solid.GetFace(new(retained.Faces.Length)).Surface;
        var apex = patch.Evaluate(.5, 1);
        await Assert.That(apex.OffsetFrom(new(row[6], row[7], row[8])).Length).IsLessThan(2e-8);

        var record = BrepConverter.ToRecord(solid);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(restored.IsManifoldSolid).IsTrue();
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.006, maximumEdgeLength: .2));
        await Assert.That(mesh.GetFacesWithTriangles(restored.Faces.Length).All(covered => covered)).IsTrue();
    }

    private static BrepBoundaryPoint ReadSupport(Brep retained, PreparedCoonsCornerEdge edge, Point3d point)
    {
        var face = retained.GetRadialEdgeUses(edge.Edge)[0].Face;
        if (!retained.GetFace(face).Surface.TryDropPoint(point, out var drop))
            throw new InvalidOperationException("The apex did not project onto its support surface.");
        return new(face, drop.Parameters, drop.Point);
    }

    private static Point3d[] Triangle(bool symmetric) => symmetric
        ? [new(.25, .25, 1), new(.75, .25, 1), new(.25, .75, 1)]
        : [new(.15, .2, 1), new(.76, .25, 1), new(.25, .7, 1)];

    private static Brep OpenCap(Brep body, Point3d[] points)
    {
        var curves = new ICurve3d[points.Length];
        for (var i = 0; i < points.Length; i++)
            curves[i] = new LineSegment3d(points[i], points[(i + 1) % points.Length]);
        return OpenCap(body, curves, points[0].Z);
    }

    private static Brep OpenCap(Brep body, ICurve3d[] curves, double height)
    {
        var cap = body.ClassifyPoint(new(.5, .5, height)).Boundary!.Value.Face!.Value;
        var divided = body.SplitFaceByCurves(cap, curves)!.Value;
        var opening = divided.Regions.MinBy(region => divided.Body.GetFaceArea(region.Face)).Face;
        return divided.Body.RemoveFaces([opening]);
    }

    private static (PreparedCoonsCornerEdge[] Rim, BrepVertexId[] Vertices) ReadRim(Brep body, Point3d[] points)
    {
        var ids = Enumerable.Range(0, body.Vertices.Length).Select(i => new BrepVertexId(i)).ToArray();
        var vertices = points.Select(point => ids.Single(id => body.GetVertex(id).Point.OffsetFrom(point).Length < 1e-7))
            .ToArray();
        var rim = new PreparedCoonsCornerEdge[points.Length];
        for (var i = 0; i < rim.Length; i++)
        {
            var from = vertices[i];
            var to = vertices[(i + 1) % vertices.Length];
            var edge = Enumerable.Range(0, body.Edges.Length).Select(index => new BrepEdgeId(index))
                .Single(id =>
                {
                    var source = body.GetEdge(id);
                    return (source.StartVertex, source.EndVertex) == (from, to) ||
                        (source.StartVertex, source.EndVertex) == (to, from);
                });
            rim[i] = new(edge, IsReversed: body.GetEdge(edge).EndVertex == from, IsFaceSide: true);
        }
        return (rim, vertices);
    }
}
