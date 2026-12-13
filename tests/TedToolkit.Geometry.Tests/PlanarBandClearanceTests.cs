// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the strict contact-family exclusions in planar_bands/{family,interval}.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class PlanarBandClearanceTests
{
    private static readonly Point3d First = new(0, 0, 0);
    private static readonly Point3d Second = new(0, 2, 0);
    private static readonly Vector3d Travel = new(1, 0, 0);

    [Test]
    public async Task Should_exclude_contact_on_the_width_weighted_corner_strip_in_both_orders()
    {
        // The widths 1 and 3 place the contact at y=.5 and scale the corner width by gap / 4 = .5.
        var strip = new PlanarCornerBand(new(7, 0, 0), new(2, 0, 0), 1);
        await Assert.That(PlanarBandClearance.IsOutsideCornerStrip(First, Second, 1, 3, strip)).IsFalse();
        await Assert.That(PlanarBandClearance.IsOutsideCornerStrip(Second, First, 3, 1,
            strip with { Width = Math.BitDecrement(1) })).IsTrue();
        await Assert.That(PlanarBandClearance.FindRetainedParameter(First, Second, Travel, 1, 3, [strip])).IsNull();
        await Assert.That(PlanarBandClearance.FindRetainedParameter(Second, First, Travel, 3, 1, [strip])).IsNull();
        await Assert.That(PlanarBandClearance.FindRetainedParameter(First, Second, Travel, 1, 3,
            [strip with { Width = Math.BitDecrement(1) }])).IsEqualTo(.5);
        await Assert.That(PlanarBandClearance.FindRetainedParameter(First, Second, Travel, 1, 3,
            [strip with { Width = Math.BitIncrement(1) }])).IsNull();
    }

    [Test]
    public async Task Should_find_a_gap_between_the_union_of_closed_corner_strips_and_caps()
    {
        var mid = new PlanarCornerBand(new(.5, 0, 0), new(0, -4, 0), .25);
        // The corner blocks [.25,.75]. The off-axis first-foot cap excludes [0,.1875] because
        // .3125^2 - .25^2 = .1875^2. The first surviving component is (.1875,.25).
        var cap = new PlanarBandEndpointCap(false, new(0, .25, 0), .3125);
        var parameter = PlanarBandClearance.FindRetainedParameter(First, Second, Travel, 1, 1, [mid], [cap]);
        await Assert.That(parameter!.Value).IsEqualTo(.21875).Within(2e-16);
        // The identical ball misses the second foot, which moves along y=2.
        var other = PlanarBandClearance.FindRetainedParameter(First, Second, Travel, 1, 1,
            [mid], [cap with { SecondFoot = true }]);
        await Assert.That(other!.Value).IsEqualTo(.125).Within(1e-16);
    }

    [Test]
    public async Task Should_select_inside_a_component_bounded_by_different_irrational_roots()
    {
        // The retained gap is (sqrt(1/8), 1-sqrt(3/16)). A zero-width selected corner
        // excludes the singleton t=.5, so the first surviving interval ends there.
        var left = new PlanarBandEndpointCap(false, new(0, .125, 0), .375);
        var right = new PlanarBandEndpointCap(true, new(1, 2.25, 0), .5);
        var singleton = new PlanarCornerBand(new(.5, 0, 0), new(0, 1, 0), 0);
        var p = PlanarBandClearance.FindRetainedParameter(First, Second, Travel, 1, 1, [singleton], [right, left]);
        await Assert.That(p!.Value).IsEqualTo((Math.Sqrt(.125) + .5) / 2).Within(2e-16);
        await Assert.That(p.Value * p.Value > .125 && (1 - p.Value) * (1 - p.Value) > .1875).IsTrue();
    }

    [Test]
    public async Task Should_distinguish_no_real_gap_from_a_gap_without_a_binary64_interior()
    {
        var lower = new PlanarBandEndpointCap(false, First, .5);
        var next = Math.BitIncrement(.5);
        var upper = new PlanarBandEndpointCap(false, new(1, 0, 0), .5);
        await Assert.That(PlanarBandClearance.FindRetainedParameter(First, Second, Travel, 1, 1, [], [lower, upper])).IsNull();
        await Assert.That(() => PlanarBandClearance.FindRetainedParameter(First, Second, Travel, 1, 1, [],
            [lower, upper with { Tolerance = 1 - next }])).Throws<ArithmeticException>();
        await Assert.That(PlanarBandClearance.FindRetainedParameter(First, Second, Travel, 1, 1, [],
            [lower, upper with { Tolerance = 1 - Math.BitIncrement(next) }])).IsEqualTo(next);
    }

    [Test]
    public async Task Should_reject_unrepresentable_products_and_invalid_exclusions_after_a_covering_one()
    {
        var covering = new PlanarCornerBand(First, Travel, 4);
        await Assert.That(() => PlanarBandClearance.FindRetainedParameter(First, Second, Travel, 1, 1,
            [covering, new(First, default, 1)])).Throws<ArgumentException>();
        await Assert.That(() => PlanarBandClearance.FindRetainedParameter(First, Second, Travel, 1, 1,
            [new(First, new(double.Epsilon, 0, 0), 1)])).Throws<ArithmeticException>();
    }
}
