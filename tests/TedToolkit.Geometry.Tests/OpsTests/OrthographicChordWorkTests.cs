namespace TedToolkit.Geometry.Tests.OpsTests;

// solidcore-hlr/src/hlr/tests.rs::choosing_the_needed_tracks_of_crossed_thin_boxes_is_bounded
// and the_pair_budget_counts_the_places_listed.
internal sealed class OrthographicChordWorkTests
{
    [Test]
    public async Task Should_refuse_the_two_stacks_of_turned_slivers_before_spending_a_visibility_ray()
    {
        var sliver = BrepPrimitives.CreateBox(default, 100, .01, .01);
        var turn = Frame3d.Identity.Rotate(new(0, 0, 1), Math.PI / 4);
        var scene = new OrthographicPlacement[500];
        for (var i = 0; i < scene.Length; i++)
            scene[i] = new(0, turn.Translate(new(0, i / 250, .02 * (i % 250))));

        var settings = new OrthographicSceneOptions { MaximumRays = 0 };
        var selected = settings with { DrawLines = [.. Enumerable.Range(0, 500).Select(i => i < 250)] };
        var translated = Frame3d.Identity.Translate(new(1000, 1000, 0));
        foreach (var (options, view) in new[] { (settings, Frame3d.Identity), (selected, Frame3d.Identity), (selected, translated) })
        {
            var error = await Assert.That(() => OrthographicScene.Project([sliver], scene, view, options))
                .Throws<OrthographicSceneLimitException>();
            await Assert.That(error?.Limit).IsEqualTo(OrthographicSceneLimit.CrossingPairs);
            await Assert.That(error?.Maximum).IsEqualTo(500_000_000);
        }
        var muted = OrthographicScene.Project([sliver], scene, default,
            settings with { DrawLines = [.. Enumerable.Repeat(false, 500)] });
        await Assert.That(muted.Lines.All(line => line.Pieces.IsEmpty)).IsTrue();
    }

    [Test]
    public async Task Should_charge_entries_before_suppressing_lines_on_top_of_one_another()
    {
        // 7,200 copies of a diagonal cover all 85 × 85 cells each.
        var scene = Enumerable.Repeat(Line(0, 0, 1, 1), 7200).ToList();
        var error = await Assert.That(() => Check(scene)).Throws<OrthographicSceneLimitException>();
        await Assert.That(error?.Limit).IsEqualTo(OrthographicSceneLimit.CrossingGrid);
        await Assert.That(error?.Maximum).IsEqualTo(50_000_000);

        await Assert.That(() => OrthographicChordWork.Check(scene, default, 1, null, default, default, new(true)))
            .Throws<OperationCanceledException>();
        // A curve changes the native sampling and hence the scene grid dimensions.
        scene.Add(new(new(new Circle3d(default, 2), new(0, Math.Tau))));
        Check(scene);
    }

    [Test]
    public async Task Should_charge_listed_outside_partners_even_when_the_finer_boxes_are_disjoint()
    {
        // The long chord locates the two populations in the same coarse cell. When the
        // first group comes before the second it lists 20,000² places before pruning.
        // Both groups lie in their own smaller bins. The tie selects the first group.
        var extent = Line(0, 0, 40, 40);
        var first = Line(.01, .01, .011, .011);
        var second = Line(.03, .01, .031, .011);
        var scene = new List<OrthographicOcclusionTrack> { extent };
        scene.AddRange(Enumerable.Repeat(first, 20_000));
        scene.AddRange(Enumerable.Repeat(second, 20_000));
        var error = await Assert.That(() => Check(scene)).Throws<OrthographicSceneLimitException>();
        await Assert.That(error?.Limit).IsEqualTo(OrthographicSceneLimit.CrossingPairs);

        // With one coincident population there are no later outside partners except the extent.
        scene.RemoveRange(20_001, 20_000);
        scene.AddRange(Enumerable.Repeat(first, 20_000));
        Check(scene);
    }

    [Test]
    public async Task Should_skip_a_muted_track_outside_the_wanted_screen_even_when_its_placement_meets_it()
    {
        var scene = Enumerable.Repeat(Line(0, 0, 1, 1, body: 1), 7200).ToList();
        scene.Add(Line(-.01, 0, -.01, 1));
        // The source tracks are centered, while the placement screen boxes precede the shift.
        OrthographicChordWork.Check(scene, default, 10, [new(4.98, 1, 4.995, 2)], [true, false], new(5, 1), default);
        var error = await Assert.That(() => OrthographicChordWork.Check(scene, default, 10,
            [new(4.98, 1, 5.5, 2)], [true, false], new(5, 1), default)).Throws<OrthographicSceneLimitException>();
        await Assert.That(error?.Limit).IsEqualTo(OrthographicSceneLimit.CrossingGrid);
    }

    private static OrthographicOcclusionTrack Line(double x, double y, double u, double v, int body = 0) =>
        new(new(new LineSegment3d(new(x, y, 0), new(u, v, 0)), new(0, 1)), body);

    private static void Check(List<OrthographicOcclusionTrack> scene) =>
        OrthographicChordWork.Check(scene, default, 1, null, default, default, default);
}
