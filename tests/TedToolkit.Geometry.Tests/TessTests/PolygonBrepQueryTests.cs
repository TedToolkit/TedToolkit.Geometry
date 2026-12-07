using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class PolygonBrepQueryTests
{
    [Test]
    [Arguments("interior", .5, .5, .5)]
    [Arguments("hole", 1, 1, 1)]
    [Arguments("rim", .75, 1, .75)]
    [Arguments("projection", -.00005, .5, 1)]
    [Arguments("offset", 0, 1, 1)]
    [Arguments("outside", 4, 1, 4)]
    public async Task Should_match_spatial_and_world_xy_winding_for_a_tilted_face_and_composite(string name,
        double x, double y, double z)
    {
        var point = new Point3d(x, y, z);
        var body = new PolygonBrep(
                [new(0, 0, 0), new(2, 0, 2), new(2, 2, 2), new(0, 2, 0), new(.75, .75, .75),
                    new(.75, 1.25, .75), new(1.25, 1.25, 1.25), new(1.25, .75, 1.25)],
                [new([[0, 1, 2, 3], [4, 5, 6, 7]]), new([[0, 1, 2, 3]]), new([[4, 5, 6, 7]])])
            .WithCompositeFace(1, out var composite).WithCompositeMember(composite, 2)
            .WithCompositeFace(2, out var empty).WithoutCompositeMember(empty, 2);
        var row = (await CurvatureSampleReference.Read())[$"polygon-loop-{name}"];
        var index = 0;
        foreach (var projection in new[] { PolygonLoopProjection.WorldXY, PolygonLoopProjection.LoopPlane })
        {
            await Assert.That(body.ClassifyLoopPoint(0, 0, point, projection)).IsEqualTo((PolygonLoopPointLocation)row[index++]);
            await Assert.That(body.ClassifyLoopPoint(0, 1, point, projection)).IsEqualTo((PolygonLoopPointLocation)row[index++]);
            await Assert.That(body.ContainsFacePoint(0, point, projection)).IsEqualTo(row[index++] == 1);
            await Assert.That(body.ContainsCompositePoint(composite, point, projection)).IsEqualTo(row[index++] == 1);
            await Assert.That(body.ContainsCompositePoint(empty, point, projection)).IsEqualTo(row[index++] == 1);
        }
    }

    [Test]
    public async Task Should_skip_same_loop_radials_and_report_an_indeterminate_collinear_plane()
    {
        var rows = await CurvatureSampleReference.Read();
        var body = new PolygonBrep([new(0, 0, 0), new(2, 0, 0), new(2, 2, 0), new(0, 2, 0), new(-1, 1, 0)],
            [new([[0, 1, 2, 3, 0, 4]])]);
        Point3d[] points = [new(-.5, .5, 0), new(1, 1, 0), new(0, 1, 0)];
        for (var i = 0; i < points.Length; i++)
            await Assert.That(body.ClassifyLoopPoint(0, 0, points[i])).IsEqualTo((PolygonLoopPointLocation)rows["polygon-loop-strut"][i]);
        await Assert.That(body.ClassifyLoopPoint(0, 0, points[0])).IsEqualTo(PolygonLoopPointLocation.Outside);
        await Assert.That(body.ClassifyLoopPoint(0, 0, points[2])).IsEqualTo(PolygonLoopPointLocation.Boundary);

        var collinear = new PolygonBrep([new(0, 0, 0), new(1, 0, 0), new(2, 0, 0)], [new([[0, 1, 2]])]);
        var row = rows["polygon-loop-collinear"];
        await Assert.That(collinear.ClassifyLoopPoint(0, 0, new(1, 0, 0), PolygonLoopProjection.WorldXY))
            .IsEqualTo((PolygonLoopPointLocation)row[0]);
        await Assert.That(collinear.ClassifyLoopPoint(0, 0, new(1, 0, 0))).IsEqualTo((PolygonLoopPointLocation)row[1]);
        await Assert.That(collinear.ClassifyLoopPoint(0, 0, new(1, 0, 0))).IsEqualTo(PolygonLoopPointLocation.Indeterminate);

        Action invalidPoint = () => body.ClassifyLoopPoint(0, 0, new(double.NaN, 0, 0));
        Action invalidProjection = () => body.ContainsFacePoint(0, default, (PolygonLoopProjection)2);
        Action invalidTolerance = () => body.ClassifyLoopPoint(0, 0, default, tolerance: -1);
        await Assert.That(invalidPoint).Throws<ArgumentException>();
        await Assert.That(invalidProjection).Throws<ArgumentOutOfRangeException>();
        await Assert.That(invalidTolerance).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_match_edge_degeneracy_and_vertex_padded_bounds_and_scale_edge_use_tolerances()
    {
        var row = (await CurvatureSampleReference.Read())["polygon-edge-spatial"];
        var source = new PolygonBrep([new(0, 0, 0), new(.125, 0, 0), new(.125, .25, .125)], [new([[0, 1, 2]])]);
        var body = source.WithVertexTolerances([.03125, .09375, 0]).WithEdgeUseTolerances([.00390625, .015625, .25]);
        var transformed = body.Copy().Transform(Transform3d.Identity.Scale(new(2, 3, 4)));
        for (var i = 0; i < body.EdgeUses.Length; i++)
        {
            var offset = 9 * i;
            await Assert.That(body.IsEdgeUseInXY(i)).IsEqualTo(row[offset] == 1);
            await Assert.That(body.IsEdgeUseDegenerate(i)).IsEqualTo(row[offset + 1] == 1);
            await Assert.That(body.IsEdgeUseDegenerate(i, .0625)).IsEqualTo(row[offset + 2] == 1);
            await Assert.That(body.GetEdgeBounds(body.EdgeUses[i].Edge)).IsEqualTo(new Bounds3d(row[offset + 3],
                row[offset + 4], row[offset + 5], row[offset + 6], row[offset + 7], row[offset + 8]));
            await Assert.That(transformed.EdgeUseTolerances[i]).IsEqualTo(row[27 + i]);
        }
        await Assert.That(body.IsEdgeUseDegenerate(0, .125)).IsTrue();
        await Assert.That(body.IsEdgeUseDegenerate(0, Math.BitDecrement(.125))).IsFalse();
        await Assert.That(source.EdgeUseTolerances[2]).IsEqualTo(0d);

        var coincident = new PolygonBrep([new(0, 0, 0), new(0, 0, 0), new(1, 0, 0)], [new([[0, 1, 2]])]);
        await Assert.That(coincident.IsEdgeUseDegenerate(0)).IsTrue();
        var huge = new PolygonBrep([new(-double.MaxValue, 0, 0), new(double.MaxValue, 0, 0), new(0, 1, 0)], [new([[0, 1, 2]])]);
        await Assert.That(huge.WithEdgeUseTolerances([double.MaxValue, 0, 0]).IsEdgeUseDegenerate(0)).IsTrue();
        await Assert.That(huge.IsEdgeUseDegenerate(0, double.MaxValue)).IsFalse();
        Action invalidTolerances = () => body.WithEdgeUseTolerances([0, 0, double.PositiveInfinity]);
        await Assert.That(invalidTolerances).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_match_clamped_segment_membership_and_nearest_witnesses()
    {
        var row = (await CurvatureSampleReference.Read())["polygon-segment-witnesses"];
        (Point3d End, Point3d Test)[] cases =
        [
            (new(2, 0, 0), new(.5, .25, 0)), (new(2, 0, 0), new(-.25, 0, 0)), (new(2, 0, 0), new(2.5, 0, 0)),
            (new(2, 0, 0), new(1, 0, .5)), (default, new(0, .125, 0)), (new(1e-13, 0, 0), new(.125, 0, 0)),
        ];
        for (var i = 0; i < cases.Length; i++)
        {
            var (end, point) = cases[i];
            var match = new LineSegment3d(default, end).Contains(point, .25, out var parameter, out var distance);
            await Assert.That(match).IsEqualTo(row[3 * i] == 1);
            await Assert.That(parameter).IsEqualTo(row[3 * i + 1]).Within(1e-14);
            await Assert.That(distance).IsEqualTo(row[3 * i + 2]).Within(1e-14);
        }
    }
}
