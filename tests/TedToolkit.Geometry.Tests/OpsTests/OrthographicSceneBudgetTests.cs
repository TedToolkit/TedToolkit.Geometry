using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class OrthographicSceneBudgetTests
{
    private static readonly Frame3d View = Frame3d.TryCreate(default, new(1, 0, 0), new(0, -1, 0), out var frame)
        ? frame : throw new InvalidOperationException("The budget test frame is invalid.");

    [Test]
    public async Task Should_match_native_track_and_ray_limits_at_the_exact_count()
    {
        var expected = (await Native())["projected-budget-panel"];
        var tracks = (int)expected[0];
        var rays = (int)expected[1];
        await Assert.That(expected.Skip(2).All(value => value == 1)).IsTrue();
        var panel = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 4, 2));
        var placement = new OrthographicPlacementRecord(0, FrameConverter.ToRecord(Frame3d.Identity));
        var view = FrameConverter.ToRecord(View);
        var exact = new OrthographicSceneOptions { MaximumTracks = tracks, MaximumRays = rays };
        var complete = OrthographicSceneOperations.Project([panel], [placement], view, exact);
        await Assert.That(complete.Lines.Length).IsEqualTo(tracks);
        await Assert.That(complete.Lines.All(line => line.Pieces.Single().Visibility == OrthographicVisibility.Visible)).IsTrue();
        await CheckLimit(() => OrthographicSceneOperations.Project([panel], [placement], view,
            exact with { MaximumTracks = tracks - 1, MaximumRays = 0 }), OrthographicSceneLimit.Tracks, tracks - 1);
        await CheckLimit(() => OrthographicSceneOperations.Project([panel], [placement], view,
            exact with { MaximumRays = rays - 1 }), OrthographicSceneLimit.Rays, rays - 1);
        await CheckLimit(() => OrthographicSceneOperations.Project([panel], [placement], view,
            exact with { MaximumRays = 0 }), OrthographicSceneLimit.Rays, 0);
    }

    [Test]
    public async Task Should_count_each_placed_silhouette_and_preserve_rigid_geometry()
    {
        var expected = (await Native())["projected-budget-repeated-silhouettes"];
        var tracks = (int)expected[0];
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 2);
        await Assert.That(Frame3d.TryCreate(new(5, 0, 0), new(0, 1, 0), new(-1, 0, 0), out var turned)).IsTrue();
        OrthographicPlacement[] copies = [new(0), new(0, turned)];
        var complete = OrthographicScene.Project([sphere], copies, View, new() { MaximumTracks = tracks });
        await Assert.That(complete.Lines.Length).IsEqualTo(tracks);
        await Assert.That(complete.Lines.Count(line => line.Source is OrthographicSceneSource.Silhouette)).IsEqualTo((int)expected[1]);
        await Assert.That(expected[2]).IsEqualTo(1d);
        for (var i = 0; i < copies.Length; i++)
        {
            var line = complete.Lines[i];
            await Assert.That(line.Placement).IsEqualTo(i);
            await Assert.That(line.Source).IsEqualTo(new OrthographicSceneSource.Silhouette(new(0)));
            var piece = line.Pieces.Single();
            await Assert.That(piece.Interval).IsEqualTo(new ParameterInterval(0, Math.Tau));
            var circle = (PlanarCurvePiece.Circle)piece.Geometry.Single();
            await Assert.That(circle.Center).IsEqualTo(new Point2d(5 * i, 0));
            await Assert.That(circle.Radius).IsEqualTo(2d);
        }
        await CheckLimit(() => OrthographicScene.Project([sphere], copies, View, new() { MaximumTracks = tracks - 1 }),
            OrthographicSceneLimit.Tracks, tracks - 1);
    }

    [Test]
    public async Task Should_accept_an_empty_scene_and_reject_excess_placements_or_cancelled_work()
    {
        var expected = (await Native())["projected-budget-empty-and-placements"];
        var maximum = (int)expected[0];
        await Assert.That(expected.Skip(3).All(value => value == 1)).IsTrue();
        var none = OrthographicScene.Project([], [], View, new() { MaximumTracks = 0, MaximumRays = 0 });
        await Assert.That(none.Lines.Length).IsEqualTo(0);
        await Assert.That(none.UnsupportedFaces.Length).IsEqualTo(0);
        var panel = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 4, 2);
        var tooMany = new OrthographicPlacement[maximum + 1];
        await CheckLimit(() => OrthographicScene.Project([panel], tooMany, View), OrthographicSceneLimit.Placements, maximum);
        await Assert.That(() => OrthographicScene.Project([panel], [new(0)], View, new() { MaximumRays = -1 }))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => OrthographicScene.Project([panel], [new(0)], View, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    private static async Task CheckLimit(Action project, OrthographicSceneLimit limit, int maximum)
    {
        try
        {
            project();
        }
        catch (OrthographicSceneLimitException error)
        {
            await Assert.That(error.Limit).IsEqualTo(limit);
            await Assert.That(error.Maximum).IsEqualTo(maximum);
            return;
        }
        throw new InvalidOperationException($"Expected the {limit} limit to interrupt the query.");
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
}
