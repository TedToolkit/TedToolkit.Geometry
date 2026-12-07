namespace TedToolkit.Geometry.Tests;

internal sealed class CheckLoopSupportSideTests
{
    /// <summary>Compares both traversals at ordinary, interior and overlapping natural-side bands.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    public async Task Should_match_the_native_boundary_side_and_direction(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"brep-loop-support-side-{scenario}"];
        var (extent, domain) = scenario switch
        {
            0 => (new Bounds2d(0, 0, 10, 10), new Bounds2d(0, 0, 10, 10)),
            1 => (new Bounds2d(0, 0, 10, 10), new Bounds2d(-2, -2, 12, 12)),
            2 => (new Bounds2d(2e-6, 0, 9e-6, 1), new Bounds2d(0, 0, 1.5e-5, 1)),
            _ => (new Bounds2d(7.5e-6, 0, 1.5e-5, 1), new Bounds2d(0, 0, 1.5e-5, 1)),
        };
        var body = MakeRectangle(extent, domain);
        var loop = new BrepLoopId(0);
        for (var side = 0; side < 2; side++)
        {
            var faceUse = new BrepFaceUse(new(0), side != 0);
            var report = body.CheckLoopSupportSide(faceUse, loop);
            var offset = 10 * side;
            await Assert.That(report.InSurface).IsEqualTo(native[offset] != 0);
            await Assert.That(report.OnNaturalBoundary).IsEqualTo(native[offset + 1] != 0);
            await Assert.That(report.UnmeasuredTrimIndex).IsNull();
            for (var i = 0; i < 4; i++)
            {
                var id = body.GetLoopTrim(faceUse, loop, i).Edge!.Value;
                var edge = body.CheckEdgeUseSupportSide(faceUse, loop, i);
                await Assert.That(edge.IsMeasured).IsTrue();
                await Assert.That(edge.InSurface).IsEqualTo(native[offset + 2 + 2 * id.Index] != 0);
                await Assert.That(edge.OnNaturalBoundary).IsEqualTo(native[offset + 3 + 2 * id.Index] != 0);
            }
        }
    }

    /// <summary>Checks both sphere sides with an authored seam or projection-only seam representatives.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_measure_the_periodic_seam_with_or_without_an_authored_trim(bool authored)
    {
        var native = (await CurvatureSampleReference.Read())[$"brep-loop-support-side-sphere-{(authored ? 1 : 0)}"];
        var body = BrepPrimitives.CreateSphere(Frame3d.Identity, 2);
        var loop = body.Faces[0].Loops[0];
        if (!authored)
        {
            var loops = body.Loops.ToArray();
            var original = loops[loop.Index];
            var trims = Enumerable.Range(0, original.TrimCount).Select(original.GetTrim).ToArray();
            for (var i = 0; i < trims.Length; i++)
                if (trims[i].Edge.HasValue)
                    trims[i] = trims[i] with { ParameterCurve = null! };
            loops[loop.Index] = new(trims);
            body = new(body.Vertices.ToArray(), body.Edges.ToArray(), loops, body.Faces.ToArray(),
                body.Shells.ToArray(), body.Regions.ToArray(), body.Tolerance);
        }
        for (var i = 0; i < 2; i++)
        {
            var side = new BrepFaceUse(new(0), i != 0);
            var actual = body.CheckLoopSupportSide(side, loop);
            await Assert.That(actual.UnmeasuredTrimIndex).IsNull();
            await Assert.That(actual.InSurface).IsEqualTo(native[2 * i] != 0);
            await Assert.That(actual.OnNaturalBoundary).IsEqualTo(native[2 * i + 1] != 0);
        }
    }

    internal static Brep MakeRectangle(Bounds2d extent, Bounds2d domain, double scale = 1, double delta = 0,
        double edgeTolerance = 1e-7, double vertexTolerance = 1e-7)
    {
        var source = BrepFaceLoopValidationTests.MakeFace(12);
        Point2d[] uv = [extent.Min, new(extent.Max.X, extent.Min.Y), extent.Max, new(extent.Min.X, extent.Max.Y)];
        var vertices = Array.ConvertAll(uv, p => new BrepVertex(Lift(p)) { Tolerance = 1e-7 });
        vertices[1] = vertices[1] with { Tolerance = vertexTolerance };
        var edges = source.Edges.ToArray();
        var trims = source.Loops[0].Edges.ToArray();
        for (var i = 0; i < edges.Length; i++)
        {
            var next = (i + 1) % edges.Length;
            edges[i] = edges[i] with { Curve = new LineSegment3d(vertices[i].Point, vertices[next].Point), Tolerance = edgeTolerance };
            var end = uv[next];
            if (i == 0)
                end = end with { X = end.X - delta };
            trims[i] = trims[i] with { ParameterCurve = new BSplineCurve2d(1, [uv[i], end], [0, 0, 1, 1]) };
        }
        var support = new BSplineSurface(1, 1,
            [Lift(domain.Min), Lift(new(domain.Min.X, domain.Max.Y)), Lift(new(domain.Max.X, domain.Min.Y)), Lift(domain.Max)],
            [domain.Min.X, domain.Min.X, domain.Max.X, domain.Max.X], [domain.Min.Y, domain.Min.Y, domain.Max.Y, domain.Max.Y]);
        return new(vertices, edges, [new(trims)], [new(support, [new(0)])], source.Shells.ToArray(), source.Regions.ToArray(), 1e-7);

        Point3d Lift(Point2d point) => new(scale * point.X, point.Y, 0);
    }
}
