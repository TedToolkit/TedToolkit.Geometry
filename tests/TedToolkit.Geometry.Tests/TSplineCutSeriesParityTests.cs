// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts solidcore-nurbs/src/tspline/tests.rs::random_local_refinements_keep_the_surface.

namespace TedToolkit.Geometry.Tests;

internal sealed class TSplineCutSeriesParityTests
{
    [Test]
    public async Task Should_preserve_each_rational_chart_through_the_forty_native_cut_sequences()
    {
        // One stream for the cuts. Every round starts its own stream for the net.
        var stream = 42UL;
        var cuts = 0;
        var worst = 0d;
        for (var round = 0; round < 40; round++)
        {
            var original = TSplineSurface3d.FromTensor(Net((ulong)round));
            var refined = original;
            var count = 1 + (int)(3 * Unit(ref stream));
            for (var step = 0; step < count; step++)
            {
                // All operands are positive. Native round() takes half ties upward.
                var line = .05 + .9 * Math.Round(40 * Unit(ref stream), MidpointRounding.AwayFromZero) / 40;
                var start = Math.Round(8 * Unit(ref stream), MidpointRounding.AwayFromZero) / 10;
                var end = Math.Min(1, start + .1 + Math.Round(5 * Unit(ref stream), MidpointRounding.AwayFromZero) / 10);
                var column = Unit(ref stream) < .5;
                refined = refined.Refine([new(column, line, start, end)]);
                cuts++;
            }

            await Assert.That(refined.IsAnalysisSuitable).IsTrue();
            await Assert.That(refined.ActiveSurfaceBounds).IsEqualTo(original.ActiveSurfaceBounds);
            for (var i = 0; i <= 60; i++)
                for (var j = 0; j <= 60; j++)
                {
                    var u = i / 60d;
                    var v = j / 60d;
                    var gap = refined.Evaluate(u, v).OffsetFrom(original.Evaluate(u, v)).Length;
                    worst = Math.Max(worst, gap);
                }
        }
        await Assert.That(cuts).IsEqualTo(79);
        await Assert.That(worst).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_extend_a_short_row_in_place_and_ignore_a_subsequent_cut_inside_it()
    {
        // Round 18 repeats one V station. The first interval lies in the
        // U span [.2, .45]. The second reaches .8, adding .5 and .8 anchors.
        var original = TSplineSurface3d.FromTensor(Net(18));
        var line = .05 + .9 * 24 / 40;
        var shortRow = original.Refine([new(false, line, .3, .4)]);
        var longer = shortRow.Refine([new(false, line, .3, .8)]);
        var again = longer.Refine([new(false, line, .4, .8)]);
        await Assert.That(shortRow.ControlPoints.Length).IsEqualTo(50);
        await Assert.That(longer.ControlPoints.Length).IsEqualTo(52);
        await Assert.That(longer.KnotsV.SequenceEqual(shortRow.KnotsV)).IsTrue();
        await Assert.That(again.Runs.SequenceEqual(longer.Runs)).IsTrue();
        await Assert.That(again.ControlPoints.SequenceEqual(longer.ControlPoints)).IsTrue();
        await Assert.That(again.Weights.SequenceEqual(longer.Weights)).IsTrue();
    }

    private static BSplineSurface Net(ulong seed)
    {
        var points = new Point3d[48];
        var weights = new double[48];
        for (var j = 0; j < 6; j++)
            for (var i = 0; i < 8; i++)
            {
                var at = i * 6 + j;
                points[at] = new(10 * Unit(ref seed), 10 * Unit(ref seed), 10 * Unit(ref seed));
                weights[at] = .5 + Unit(ref seed);
            }
        return new(3, 3, points, [0, 0, 0, 0, .2, .45, .5, .8, 1, 1, 1, 1], [0, 0, 0, 0, .3, .6, 1, 1, 1, 1], weights);
    }

    private static double Unit(ref ulong seed)
    {
        seed = unchecked(seed * 6364136223846793005UL + 1442695040888963407UL);
        return (seed >> 11) / 9007199254740992d;
    }
}
