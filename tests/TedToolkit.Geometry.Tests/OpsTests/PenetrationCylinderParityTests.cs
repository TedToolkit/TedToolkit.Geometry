namespace TedToolkit.Geometry.Tests.OpsTests;

// solidcore-kernel/src/query/contact.rs::cylindrical_depth, body_inside_cylinder,
// signed_depth_at and a_shallow_taper_does_not_have_a_constant_radial_depth.
internal sealed class PenetrationCylinderParityTests
{
    private const double Tolerance = .001;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_limit_the_parallel_wall_across_different_end_stations(bool reverse)
    {
        // The cap stations differ by .25, defeating the equal-height primitive shortcut.
        // At mid-height on the smaller wall the clearance is exactly two.
        var pin = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(0, 0, .25)), 3, 19.5);
        var sleeve = BrepPrimitives.CreateCylinder(default, 5, 20);
        var depth = reverse ? sleeve.GetPenetrationDepth(pin, Tolerance) : pin.GetPenetrationDepth(sleeve, Tolerance);
        await Check(depth, 2);
    }

    [Test]
    public async Task Should_pay_for_the_axis_shift_even_when_the_wall_directions_match()
    {
        // The inner axis is .5 off along the diagonal. On the opposite generator
        // the wall is 2.5 from the outer axis. Both inner caps are only .25 inside.
        var shift = .5 / Math.Sqrt(2);
        var pin = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(shift, shift, .25)), 3, 19.5);
        var sleeve = BrepPrimitives.CreateCylinder(default, 5, 20);
        await Check(pin.PrepareContact().GetPenetrationDepth(sleeve, Tolerance), 2.5);
    }

    [Test]
    public async Task Should_include_the_cap_interior_when_it_is_deeper_than_the_wall()
    {
        // Radial pruning applies only to the wall. The bottom disk's centre,
        // three units above the enclosing base, supplies the deepest witness.
        var pin = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(0, 0, 3)), 4, 18);
        var sleeve = BrepPrimitives.CreateCylinder(default, 5, 20);
        await Check(pin.GetPenetrationDepth(sleeve, Tolerance), 3);
    }

    [Test]
    public async Task Should_keep_the_disk_trim_when_a_query_projects_to_the_cap_corner()
    {
        // (.8, .8) lies inside the support square yet outside the unit disk.
        // Neither that projection nor a toleranced edge is a face-interior witness.
        var disk = BrepPrimitives.CreateCylinder(default, 1, 2);
        var block = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(.8, .8, 1.8)), .25, .25, .4);
        var depth = disk.GetPenetrationDepth(block, .05) ?? throw new InvalidOperationException();
        await Assert.That(depth.LowerBound).IsEqualTo(0d);
        await Assert.That(depth.UpperBound).IsLessThanOrEqualTo(.05);
    }

    [Test]
    public async Task Should_resolve_a_taper_when_a_cap_pair_supplies_the_active_ceiling()
    {
        // The radial gap exceeds one throughout. Both wall stations share
        // the same cap interval, so the midway section attains its half-width.
        var cone = BrepPrimitives.CreateCone(default, 4, 3.75, 1);
        var cylinder = BrepPrimitives.CreateCylinder(default, 5, 1);
        await Check(cone.GetPenetrationDepth(cylinder, Tolerance), .5);
    }

    [Test]
    public async Task Should_charge_real_refinements_to_the_budget_for_a_shallow_taper()
    {
        // contact.rs::a_shallow_taper_does_not_have_a_constant_radial_depth.
        // Each candidate on the long generatrix can be classified inexpensively,
        // but a depth sample cannot turn into a constant bound for the whole wall.
        var cone = BrepPrimitives.CreateCone(default, 4, 4 - 1e-7, 1e7);
        var cylinder = BrepPrimitives.CreateCylinder(default, 5, 1e7);
        var answer = cylinder.PrepareContact().GetPenetrationDepth(cone, Tolerance) ?? throw new InvalidOperationException();
        await Assert.That(answer.LowerBound).IsGreaterThan(.99);
        await Assert.That(answer.UpperBound).IsGreaterThanOrEqualTo(1 + .99e-7);
        await Assert.That(answer.IsResolved(Tolerance)).IsFalse();
    }

    private static async Task Check(BrepPenetrationDepth? answer, double exact)
    {
        var depth = answer ?? throw new InvalidOperationException();
        await Assert.That(depth.LowerBound).IsLessThanOrEqualTo(exact);
        await Assert.That(depth.UpperBound).IsGreaterThanOrEqualTo(exact);
        await Assert.That(depth.IsResolved(Tolerance)).IsTrue();
    }
}
