// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises SolidCore's one-sided knot, tangent and angular threshold rules for round rails.

namespace TedToolkit.Geometry.Tests;

internal sealed class RoundRailCornerTests
{
    [Test]
    public async Task Either_contact_rail_or_the_center_can_supply_the_turn()
    {
        var straight = Polyline([0, 1, 2], [new(0, 0, 0), new(1, 0, 0), new(2, 0, 0)]);
        var turn = Polyline([0, 1, 2], [new(0, 0, 0), new(1, 0, 0), new(1, 1, 0)]);
        var reverse = Polyline([0, 1, 2], [new(0, 0, 0), new(1, 0, 0), new(0, 0, 0)]);
        foreach (var rails in new[] { Bundle(turn, straight, straight), Bundle(straight, turn, straight),
                     Bundle(straight, straight, turn), Bundle(reverse, straight, straight) })
            await Assert.That(rails.GetCornerParameters().SequenceEqual([1d])).IsTrue();
        var slope = Math.Tan(Math.PI / 900); // 0.2 degrees
        var slight = Polyline([0, 1, 2], [new(0, 0, 0), new(1, 0, 0), new(2, slope, 0)]);
        var shaped = Bundle(straight, slight, straight);
        await Assert.That(shaped.GetCornerParameters()).IsEmpty();
        await Assert.That(shaped.GetCornerParameters(.001).SequenceEqual([1d])).IsTrue();
        await Assert.That(Bundle(turn, straight, straight).GetCornerParameters(Math.PI).SequenceEqual([1d])).IsTrue();
    }

    [Test]
    public async Task Only_the_first_rails_distinct_interior_knots_supply_stations()
    {
        // At t=1 the first rail turns once across a double knot on a quadratic spline.
        var knotted = new BSplineCurve(2, [new(0,0,0), new(.5,0,0), new(1,0,0), new(1,.5,0), new(1,1,0)],
            [0,0,0,1,1,2,2,2]);
        var outside = Polyline([3, 4, 5], [new(0,0,0), new(1,0,0), new(1,1,0)]);
        var rails = Bundle(outside, knotted, outside);
        await Assert.That(rails.GetCornerParameters().SequenceEqual([1d])).IsTrue();
        var straight = Polyline([0, 2], [new(0,0,0), new(2,0,0)]);
        await Assert.That(Bundle(knotted, straight, knotted).GetCornerParameters()).IsEmpty();
        var tiny = Polyline([0, 1, 2], [new(0,0,0), new(1e-14,0,0), new(1e-14,1e-14,0)]);
        await Assert.That(Bundle(tiny, tiny, tiny).GetCornerParameters()).IsEmpty();
        var large = Polyline([0, 1, 2], [new(0,0,0), new(1e100,0,0), new(2e100,1e100,0)]);
        await Assert.That(Bundle(large, large, large).GetCornerParameters().SequenceEqual([1d])).IsTrue();
        await Assert.That(() => rails.GetCornerParameters(cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Endpoint_exclusion_scales_with_the_original_parameter_domain()
    {
        double[] sites = [100, 100.0001, 100.1, 100.5, 100.9999, 101];
        Point3d[] points = [new(0,0,0), new(1,0,0), new(1,1,0), new(2,1,0), new(2,2,0), new(3,2,0)];
        var rail = Polyline(sites, points);
        await Assert.That(Bundle(rail, rail, rail).GetCornerParameters().SequenceEqual([100.1, 100.5])).IsTrue();
    }

    private static BSplineCurve Polyline(double[] stops, Point3d[] points) =>
        new(1, points, [stops[0], .. stops, stops[^1]]);

    private static RebuiltRoundRails Bundle(BSplineCurve center, BSplineCurve first, BSplineCurve second)
    {
        var uv = new BSplineCurve2d(1, [new(0, 0), new(2, 0)], [0, 0, 2, 2]);
        return new(center, first, second, uv, uv);
    }
}
