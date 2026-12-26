// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts lines_drawn_for_some_bodies_are_those_of_the_whole_drawing and
// lines_wanted_must_name_each_placement_or_none in solidcore-hlr/src/hlr/tests.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class OrthographicLineSelectionParityTests
{
    private static Brep Panel(double width, double height) =>
        BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, width, height);

    private static OrthographicPlacement At(int body, double x, double y, double z = 0) =>
        new(body, Frame3d.Identity.Translate(new(x, y, z)));

    [Test]
    public async Task Should_preserve_the_whole_drawing_for_every_subset_of_seven_placements()
    {
        Brep[] bodies = [Panel(4, 2), Panel(1, 4), Panel(3, 1)];
        OrthographicPlacement[] scene =
        [
            new(0), new(0), At(1, 1, -1, 1), At(2, .5, .5, -2),
            At(1, 3, -1, 1), At(0, 4, 0), At(0, 200, 200),
        ];
        var view = Frame3d.Identity;
        var all = OrthographicScene.Project(bodies, scene, view);
        await Assert.That(all.Lines.SelectMany(line => line.Pieces).Any(p => p.IsCovered)).IsTrue();
        await Assert.That(all.Lines.SelectMany(line => line.Pieces).Any(p => p.Visibility == OrthographicVisibility.Hidden)).IsTrue();
        for (var bits = 0; bits < 128; bits++)
        {
            var flags = Enumerable.Range(0, 7).Select(i => (bits & (1 << i)) != 0).ToImmutableArray();
            var subset = OrthographicScene.Project(bodies, scene, view,
                new() { DrawLines = flags, MaximumWorkers = bits % 2 == 0 ? 1 : 2 });
            await Same(all, subset, flags);
        }
    }

    [Test]
    public async Task Should_keep_a_muted_solid_as_a_depth_blocker_and_as_a_coincident_owner()
    {
        var definitions = new[] { BrepPrimitives.CreateSphere(Frame3d.Identity, 2), Panel(8, 1) };
        OrthographicPlacement[] scene = [new(0), At(1, -4, -.5, -3), new(0)];
        foreach (var origin in new[] { default(Point3d), new Point3d(1e20, 0, 0) })
        {
            var view = Frame3d.Identity.Translate(origin.OffsetFrom(default));
            var all = OrthographicScene.Project(definitions, scene, view);
            var selected = OrthographicScene.Project(definitions, scene, view, new() { DrawLines = [false, true, true] });
            await Same(all, selected, [false, true, true]);
            await Assert.That(selected.Lines.Where(l => l.Placement == 1).SelectMany(l => l.Pieces)
                .Any(p => p.Visibility == OrthographicVisibility.Hidden)).IsTrue();
            await Assert.That(selected.Lines.Where(l => l.Placement == 2).SelectMany(l => l.Pieces)
                .Any(p => p.IsCovered)).IsTrue();
        }
    }

    [Test]
    public async Task Should_validate_the_mask_per_placement_even_when_every_line_is_muted()
    {
        var panel = Panel(4, 2);
        OrthographicPlacement[] scene = [new(0), At(0, 0, 0, 1)];
        var options = new OrthographicSceneOptions { DrawLines = [false, false], MaximumRays = 0 };
        var none = OrthographicScene.Project([panel], scene, default, options);
        await Assert.That(none.Lines.All(l => l.Pieces.IsEmpty)).IsTrue();
        await Assert.That(() => OrthographicScene.Project([panel], scene, default, options with { DrawLines = [true] }))
            .Throws<ArgumentException>();
        await Assert.That(() => OrthographicScene.Project([panel], [new(0), new(1)], default, options))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => OrthographicScene.Project([panel], scene, default, options with { MaximumTracks = 7 }))
            .Throws<OrthographicSceneLimitException>();
        await Assert.That(() => OrthographicScene.Project([panel], scene, default, options, new(true)))
            .Throws<OperationCanceledException>();

        var all = OrthographicScene.Project([panel], scene, default);
        await Same(all, OrthographicScene.Project([panel], scene, default, new() { DrawLines = [] }), [true, true]);
        await Same(all, OrthographicScene.Project([panel], scene, default, new() { DrawLines = [true, true] }), [true, true]);
    }

    [Test]
    public async Task Should_keep_an_earlier_muted_tie_in_the_portable_query()
    {
        var record = BrepConverter.ToRecord(Panel(4, 2));
        var frame = FrameConverter.ToRecord(Frame3d.Identity);
        OrthographicPlacementRecord[] scene = [new(0, frame), new(0, frame)];
        var subset = OrthographicSceneOperations.Project([record], scene, frame, new() { DrawLines = [false, true] });
        var selected = subset.Lines.Where(line => line.Placement == 1).SelectMany(line => line.Pieces).ToArray();
        await Assert.That(selected.Length).IsEqualTo(4);
        await Assert.That(selected.All(piece => piece.IsCovered)).IsTrue();
        await Assert.That(subset.Lines.Where(line => line.Placement == 0).All(line => line.Pieces.IsEmpty)).IsTrue();
    }

    [Test]
    public async Task Should_keep_crossing_boundaries_but_save_the_unrelated_classification_rays()
    {
        var panel = Panel(4, 2);
        OrthographicPlacement[] scene = [new(0), At(0, 1, 1, 2), At(0, 300, 20)];
        var all = OrthographicScene.Project([panel], scene, default);
        var choice = new OrthographicSceneOptions { DrawLines = [true, false, false] };
        var some = OrthographicScene.Project([panel], scene, default, choice);
        await Same(all, some, choice.DrawLines);
        await Assert.That(some.Lines.Any(line => line.Placement == 2)).IsFalse();
        var rays = MinimumRays(choice);
        await Assert.That(rays).IsLessThan(MinimumRays(default));

        int MinimumRays(OrthographicSceneOptions options)
        {
            var lower = 0;
            var upper = 100_000;
            while (lower < upper)
            {
                var mid = (upper + lower) / 2;
                try
                {
                    OrthographicScene.Project([panel], scene, default, options with { MaximumRays = mid });
                    upper = mid;
                }
                catch (OrthographicSceneLimitException ex) when (ex.Limit == OrthographicSceneLimit.Rays)
                {
                    lower = mid + 1;
                }
            }
            return upper;
        }
    }

    /// <summary>Checks the seven solids and four sight directions in hlr/tests.rs::overlapping_scene.</summary>
    [Test]
    [Arguments(0d, 1d, 0d)]
    [Arguments(0d, 0d, -1d)]
    [Arguments(-1d, 1.5, -.7)]
    [Arguments(1d, 0d, 0d)]
    public async Task Should_keep_selected_lines_in_the_pinned_views_of_the_overlapping_scene(double x, double y, double z)
    {
        Brep[] bodies =
        [
            BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10),
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(10, 0, 0)), 10, 10, 10),
            BrepPrimitives.CreateTorus(Frame3d.Identity, 8, 2),
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-20, -1, -12)), 50, 2, 2),
            BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 14),
            BrepPrimitives.CreateSphere(Frame3d.Identity, 6),
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(200, 200, 200)), 10, 10, 10),
        ];
        OrthographicPlacement[] scene =
        [
            new(0), new(1), At(2, 5, 5), new(3), At(4, 10, -6, -2), At(5, 10, 16, 5), new(6),
        ];
        var view = DrawingView(x, y, z);
        var all = OrthographicScene.Project(bodies, scene, view);
        await Assert.That(all.Lines.SelectMany(line => line.Pieces).Any(piece => piece.IsCovered)).IsTrue();
        // Complementary masks exercise every placement both drawn and muted, including
        // the shared box face, the distant definition and the torus over the bar.
        foreach (var bits in new[] { 0b1010101, 0b0101010 })
        {
            var flags = Enumerable.Range(0, scene.Length).Select(i => (bits & (1 << i)) != 0).ToImmutableArray();
            var selected = OrthographicScene.Project(bodies, scene, view, new() { DrawLines = flags, MaximumWorkers = 2 });
            await Same(all, selected, flags);
        }
    }

    /// <summary>Exercises needed_curves_past_their_budget_still_draw_the_same_lines on bounded line tracks.</summary>
    [Test]
    [Arguments(0d, 1d, 0d)]
    [Arguments(-1d, 1.5, -.7)]
    public async Task Should_restore_every_track_when_selection_runs_out_of_work(double x, double y, double z)
    {
        var view = DrawingView(x, y, z);
        const double scale = 350;
        OrthographicOcclusionTrack[] tracks =
        [
            Bar(0, default, new(10, 0, 0)), Bar(1, default, new(10, 0, 0)),
            Bar(2, new(4, 0, -2), new(4, 0, 2)), Bar(3, new(-1, 0, 3), new(11, 0, 3)),
            Bar(4, new(5, 0, -1), new(5, 0, 1)), Bar(5, new(1, 0, 5), new(6, 0, 5)),
            Bar(6, new(200, 200, 200), new(210, 200, 200)),
        ];
        var lines = tracks.Select((track, i) => new OrthographicSceneLine(i, new OrthographicSceneSource.Edge(new(0), false),
            [new(track.Source.Interval, OrthographicVisibility.Visible, [], null)])).ToImmutableArray();
        var all = OrthographicSceneCoverage.Mark(lines, tracks, view, scale, default, default);
        await Assert.That(all[1].Pieces.Single().IsCovered).IsTrue();
        var additional = 0;
        for (var mask = 0; mask < 128; mask++)
        {
            var flags = Enumerable.Range(0, tracks.Length).Select(i => (mask & (1 << i)) != 0).ToImmutableArray();
            var workers = new OrthographicWorkers(mask % 2 == 0 ? 1 : 2, null);
            var selected = OrthographicSceneCoverage.NeededTracks(tracks, flags, view, scale, workers, default);
            var fallback = OrthographicSceneCoverage.NeededTracks(tracks, flags, view, scale, workers, default, budget: 0);
            // null tells the classifier to process every track. An empty selection needs no work.
            if (mask == 0)
                await Assert.That(fallback is not null && fallback.All(needed => !needed)).IsTrue();
            else
                await Assert.That(fallback is null).IsTrue();
            additional += Count(fallback) - Count(selected);
            foreach (var required in new[] { selected, fallback })
            {
                var input = lines.Select((line, i) => required?[i] == false ? line with { Pieces = [] } : line).ToImmutableArray();
                var result = OrthographicSceneCoverage.Mark(input, tracks, view, scale, workers, default, flags);
                await Assert.That(result.Select((line, i) => flags[i]
                    ? line.Pieces.SequenceEqual(all[i].Pieces)
                    : line.Pieces.IsEmpty).All(equal => equal)).IsTrue();
            }
        }
        await Assert.That(additional).IsGreaterThan(0);

        int Count(bool[]? required) => required?.Count(value => value) ?? tracks.Length;

        static OrthographicOcclusionTrack Bar(int placement, Point3d start, Point3d end) =>
            new(new(new LineSegment3d(start, end), new(0, 1)), placement);
    }

    // The pin looks along d. Our frame's Z axis points back toward the eye.
    private static Frame3d DrawingView(double x, double y, double z)
    {
        var horizontal = x == 0 && y == 0 ? new Vector3d(1, 0, 0) : new Vector3d(y, -x, 0);
        return Frame3d.TryCreateFromStep(default, new(-x, -y, -z), horizontal, out var frame)
            ? frame : throw new InvalidOperationException("The drawing direction must define a projection.");
    }

    private static async Task Same(OrthographicSceneProjection all, OrthographicSceneProjection some,
        ImmutableArray<bool> draw)
    {
        var actual = some.Lines.Where(l => draw[l.Placement]).ToArray();
        var expected = all.Lines.Where(l => draw[l.Placement]).ToArray();
        await Assert.That(some.Lines.All(l => draw[l.Placement] || l.Pieces.IsEmpty)).IsTrue();
        await Assert.That(some.UnsupportedFaces.SequenceEqual(all.UnsupportedFaces)).IsTrue();
        await Assert.That(actual.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < actual.Length; i++)
        {
            var line = actual[i];
            var original = expected[i];
            await Assert.That(line.Placement).IsEqualTo(original.Placement);
            await Assert.That(line.Source).IsEqualTo(original.Source);
            await Assert.That(line.Pieces.Length).IsEqualTo(original.Pieces.Length);
            for (var j = 0; j < line.Pieces.Length; j++)
            {
                var a = line.Pieces[j];
                var b = original.Pieces[j];
                await Assert.That(a.Interval).IsEqualTo(b.Interval);
                await Assert.That(a.Visibility).IsEqualTo(b.Visibility);
                await Assert.That(a.IsCovered).IsEqualTo(b.IsCovered);
                await Assert.That(a.MaximumSampledDeviation).IsEqualTo(b.MaximumSampledDeviation);
                await Assert.That(a.IsAnalyticProjection).IsEqualTo(b.IsAnalyticProjection);
                await Assert.That(a.Geometry.Length).IsEqualTo(b.Geometry.Length);
                await Assert.That(a.Geometry.Zip(b.Geometry, SameCurve).All(equal => equal)).IsTrue();
            }
        }
    }
    private static bool SameCurve(PlanarCurvePiece first, PlanarCurvePiece second) => (first, second) switch
    {
        (PlanarCurvePiece.Spline a, PlanarCurvePiece.Spline b) =>
            (a with { Knots = default, Controls = default, Weights = default }) ==
            (b with { Knots = default, Controls = default, Weights = default }) &&
            a.Knots.AsSpan().SequenceEqual(b.Knots.AsSpan()) && a.Controls.AsSpan().SequenceEqual(b.Controls.AsSpan()) &&
            a.Weights.AsSpan().SequenceEqual(b.Weights.AsSpan()),
        (PlanarCurvePiece.Segment { Geometry: ProfileBezier a }, PlanarCurvePiece.Segment { Geometry: ProfileBezier b }) =>
            a.Controls.AsSpan().SequenceEqual(b.Controls.AsSpan()),
        _ => first == second,
    };
}
