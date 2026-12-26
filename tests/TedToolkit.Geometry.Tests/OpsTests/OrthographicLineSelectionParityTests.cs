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
                await Assert.That(a.Geometry.SequenceEqual(b.Geometry)).IsTrue();
            }
        }
    }
}
