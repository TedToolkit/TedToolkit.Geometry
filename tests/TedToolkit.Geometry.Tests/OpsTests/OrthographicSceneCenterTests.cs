using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class OrthographicSceneCenterTests
{
    [Test]
    [Arguments(100_000)]
    [Arguments(10_000_000)]
    public async Task Should_keep_oblique_cylinder_geometry_when_placed_or_modeled_far_away(int distance)
    {
        var expected = (await Native())[$"projected-center-{distance}"];
        await Assert.That(Frame3d.TryCreate(default, new(expected[0], expected[1], expected[2]),
            new(expected[3], expected[4], expected[5]), out var view)).IsTrue();
        var offset = new Vector3d(distance, 2d * distance, -3d * distance);
        var shift = new Point2d(expected[6], expected[7]);
        var tolerance = 1e-9 + 6e-15 * distance;
        await Assert.That(expected[9]).IsEqualTo(1d);
        await Assert.That(expected[10]).IsLessThan(tolerance);
        await Assert.That(expected[11]).IsEqualTo(1d);
        await Assert.That(expected[12]).IsLessThan(tolerance);

        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 10, 30);
        var model = BrepConverter.ToRecord(cylinder);
        var moved = Frame3d.Identity.Translate(offset);
        var baseline = OrthographicSceneOperations.Project([model], [Place(Frame3d.Identity)], FrameConverter.ToRecord(view));
        var placed = OrthographicSceneOperations.Project([model], [Place(moved)], FrameConverter.ToRecord(view));
        var followed = OrthographicSceneOperations.Project([BrepConverter.ToRecord(cylinder.Translate(offset))],
            [Place(Frame3d.Identity)], FrameConverter.ToRecord(view.Translate(offset)));
        await Assert.That(baseline.Lines.Length).IsEqualTo((int)expected[8]);
        await Assert.That(baseline.Lines.SelectMany(line => line.Pieces).Any(piece => piece.Visibility == OrthographicVisibility.Hidden))
            .IsTrue();
        await Compare(baseline, placed, shift, tolerance);
        await Compare(baseline, followed, default, tolerance);
    }

    [Test]
    public async Task Should_apply_coordinate_limit_to_the_placed_enclosures()
    {
        var expected = (await Native())["projected-center-extent"];
        await Assert.That(expected.All(value => value == 1)).IsTrue();
        var panel = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 4, 2);
        OrthographicSceneProjection Project(double x) => OrthographicScene.Project([panel],
            [new(0), new(0, Frame3d.Identity.Translate(new(x, 0, 0)))], Frame3d.Identity);
        foreach (var x in new[] { 1e11, -1e11 })
            await Assert.That(Project(x).Lines.Length).IsEqualTo(8);
        foreach (var x in new[] { 1e12, -2e12, 1e200 })
            await Assert.That(() => Project(x)).Throws<ArgumentException>();

        // The limit uses world coordinates, so a far-authored definition can be placed back near zero.
        var far = new Vector3d(2e12, 0, 0);
        var returned = OrthographicScene.Project([panel.Translate(far)], [new(0, Frame3d.Identity.Translate(far.Scale(-1)))],
            Frame3d.Identity);
        await Assert.That(returned.Lines.Length).IsEqualTo(4);
        await Assert.That(returned.Lines.SelectMany(line => line.Pieces)
            .SelectMany(piece => piece.Geometry).SelectMany(Coordinates).All(point =>
                point.X >= 0 && point.X <= 4 && point.Y >= 0 && point.Y <= 2)).IsTrue();
    }

    private static async Task Compare(OrthographicSceneProjectionRecord first, OrthographicSceneProjectionRecord second,
        Point2d shift, double tolerance)
    {
        await Assert.That(second.UnsupportedFaces.SequenceEqual(first.UnsupportedFaces)).IsTrue();
        await Assert.That(second.Lines.Length).IsEqualTo(first.Lines.Length);
        foreach (var (a, b) in first.Lines.Zip(second.Lines))
        {
            await Assert.That(b.Placement).IsEqualTo(a.Placement);
            await Assert.That(b.Source).IsEqualTo(a.Source);
            await Assert.That(b.Pieces.Length).IsEqualTo(a.Pieces.Length);
            foreach (var (p, q) in a.Pieces.Zip(b.Pieces))
            {
                await Assert.That(q.Visibility).IsEqualTo(p.Visibility);
                await Assert.That(q.IsCovered).IsEqualTo(p.IsCovered);
                await Assert.That(q.Interval.Min).IsEqualTo(p.Interval.Min).Within(1e-7);
                await Assert.That(q.Interval.Max).IsEqualTo(p.Interval.Max).Within(1e-7);
                await Assert.That(q.Geometry.Length).IsEqualTo(p.Geometry.Length);
                foreach (var (g, h) in p.Geometry.Zip(q.Geometry))
                {
                    var original = PlanarProfileConverter.ToKernel(g);
                    var moved = PlanarProfileConverter.ToKernel(h);
                    await Assert.That(moved.GetType()).IsEqualTo(original.GetType());
                    var originalPoints = Coordinates(original).ToArray();
                    var movedPoints = Coordinates(moved).ToArray();
                    await Assert.That(movedPoints.Length).IsEqualTo(originalPoints.Length);
                    foreach (var (u, v) in originalPoints.Zip(movedPoints))
                        await Assert.That(new Point2d(v.X - shift.X, v.Y - shift.Y).DistanceTo(u)).IsLessThan(tolerance);
                }
            }
        }
    }

    private static IEnumerable<Point2d> Coordinates(PlanarCurvePiece piece) => piece switch
    {
        PlanarCurvePiece.Point point => [point.Position],
        PlanarCurvePiece.Circle circle => [circle.Center, new(circle.Center.X + circle.Radius, circle.Center.Y)],
        PlanarCurvePiece.Arc arc => [arc.Center, arc.Start, arc.End],
        PlanarCurvePiece.Ellipse ellipse => [ellipse.Center, ellipse.MajorEnd, new(ellipse.Center.X, ellipse.Center.Y + ellipse.MinorRadius)],
        PlanarCurvePiece.Spline spline => spline.Controls,
        PlanarCurvePiece.Segment segment => [segment.Geometry.Start, segment.Geometry.Evaluate(.5), segment.Geometry.End],
        _ => throw new InvalidOperationException("The projected piece has no comparison points."),
    };

    private static OrthographicPlacementRecord Place(Frame3d frame) => new(0, FrameConverter.ToRecord(frame));

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
}
