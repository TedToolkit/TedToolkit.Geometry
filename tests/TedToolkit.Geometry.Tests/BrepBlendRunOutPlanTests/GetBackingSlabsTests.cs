// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests.BrepBlendRunOutPlanTests;

internal sealed class GetBackingSlabsTests
{
    /// <summary>Measures the slab footprints and outward shifts on a translated oblique concave wedge.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_place_the_two_backings_in_section_contact_order(bool round)
    {
        var plan = MakePlan(round);
        var slabs = plan.GetBackingSlabs();

        await Assert.That(slabs.Length).IsEqualTo(2);
        var firstNormal = new Vector3d(0, 0, 1);
        var secondNormal = new Vector3d(0, Math.Sqrt(3) / 2, -.5);
        await CheckSlab(slabs[0], firstNormal, plan.Frame.Origin);
        await CheckSlab(slabs[1], secondNormal, plan.Frame.Origin);
    }

    /// <summary>Returns no backing prism for a convex plan or an unrepresentable axial footprint.</summary>
    [Test]
    public async Task Should_refuse_convex_or_unrepresentable_backings()
    {
        var plan = MakePlan(round: false);
        await Assert.That((plan with { IsConcave = false }).GetBackingSlabs()).IsEmpty();
        await Assert.That((plan with { From = -double.MaxValue, To = double.MaxValue }).GetBackingSlabs()).IsEmpty();
        await Assert.That((plan with { From = 0, To = .75 * double.MaxValue }).GetBackingSlabs()).IsEmpty();
    }

    private static BrepBlendRunOutPlan MakePlan(bool round)
    {
        var origin = new Point3d(4, -3, 2);
        if (!Frame3d.TryCreate(origin, new(0, 1, 0), new(0, 0, 1), out var frame))
            throw new InvalidOperationException("The test frame is invalid.");

        var second = new Point2d(1.5, 1.5 * Math.Sqrt(3));
        BrepBlendRunOutSection section = round
            ? new BrepBlendRunOutSection.Round(new(3, 0), second, new(3, Math.Sqrt(3)), Math.Sqrt(3),
                -Math.PI / 2, -2 * Math.PI / 3, default, default, default)
            : new BrepBlendRunOutSection.Triangle(new(3, 0), second);
        return new(new(0), frame, section, -6, 10, default, default, true, default, default, 3, 1e-8);
    }

    private static async Task CheckSlab(BrepBlendBackingSlab slab, Vector3d normal, Point3d origin)
    {
        await Assert.That(slab.Frame.Origin.OffsetFrom(origin.Along(normal, -.003)).Length).IsLessThan(1e-12);
        await Assert.That(slab.Frame.XAxis).IsEqualTo(new Vector3d(1, 0, 0));
        await Assert.That(slab.Frame.ZAxis.Subtract(normal).Length).IsLessThan(1e-12);
        await Assert.That(slab.Rectangle).IsEqualTo(new Bounds2d(-6, -16, 10, 16));
        await Assert.That(slab.Levels).IsEqualTo(new ParameterInterval(-6, 0));
        await Assert.That(slab.Shift.Subtract(normal.Scale(6)).Length).IsLessThan(1e-12);
    }
}
