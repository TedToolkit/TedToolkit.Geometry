namespace TedToolkit.Geometry.Tests.OpsTests;

// solidcore-kernel/src/query/contact.rs::directed_penetration, signed_depth_at,
// point_trim_lower and depth_at_a_point_stops_projecting_at_the_work_limit.
// The independent radial extrema below also exercise non-primitive-pair queries.
internal sealed class PenetrationSearchParityTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_certify_the_inside_crown_of_a_periodic_surface_against_a_box(bool reverse)
    {
        // At every point on the tube, max(|x|,|y|) >= (2 - .5) / sqrt(2).
        // The inner equator on the diagonal attains equality. No box point is inside
        // the tube. The original chart support box alone has lower bound zero.
        var ring = BrepPrimitives.CreateTorus(default, 2, .5);
        var block = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-3, -3, -4)), 6, 6, 8);
        const double tolerance = .5;
        var answer = reverse ? block.GetPenetrationDepth(ring, tolerance) : ring.GetPenetrationDepth(block, tolerance);
        await Check(answer, 3 - 1.5 / Math.Sqrt(2), tolerance);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_include_a_disk_centre_in_the_trimmed_face_witnesses(bool reverse)
    {
        // The disk centre has two units of clearance in X and Y, and two to its
        // nearer end. The wall is closer to at least one of the four side planes.
        var plug = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(0, 0, -1)), 1, 2);
        var box = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-2, -2, -3)), 4, 4, 6);
        const double tolerance = .001;
        var answer = reverse ? box.GetPenetrationDepth(plug, tolerance) : plug.GetPenetrationDepth(box, tolerance);
        await Check(answer, 2, tolerance);
    }

    [Test]
    public async Task Should_bound_the_signed_clearance_outside_a_trimmed_support()
    {
        // The cap's support square touches the translated cube's bounding box.
        // Its disk ends strictly before the cube starts along the diagonal.
        var disk = BrepPrimitives.CreateCylinder(default, 1, 2);
        var corner = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(.9, .9, -.5)), 1, 1, 3);
        const double tolerance = .05;
        var result = disk.GetPenetrationDepth(corner, tolerance) ?? throw new InvalidOperationException();
        await Assert.That(result.LowerBound).IsEqualTo(0d);
        await Assert.That(result.UpperBound).IsLessThanOrEqualTo(tolerance);
    }

    private static async Task Check(BrepPenetrationDepth? answer, double exact, double tolerance)
    {
        var bracket = answer ?? throw new InvalidOperationException("An analytic or spline face requires an enclosure.");
        await Assert.That(bracket.LowerBound).IsLessThanOrEqualTo(exact);
        await Assert.That(bracket.UpperBound).IsGreaterThanOrEqualTo(exact);
        await Assert.That(bracket.LowerBound).IsGreaterThan(tolerance);
        await Assert.That(bracket.UpperBound).IsLessThanOrEqualTo(bracket.LowerBound + .125 * tolerance);
        await Assert.That(bracket.IsResolved(tolerance)).IsTrue();
    }
}
