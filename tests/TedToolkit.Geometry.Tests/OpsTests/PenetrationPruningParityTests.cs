using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.OpsTests;

// Pinned solidcore-kernel/src/query/contact.rs::penetration, face_nurbs_radial_bounds
// and body_outside_cylinder. The contact is diagonal so no coordinate slab separates.
internal sealed class PenetrationPruningParityTests
{
    private const double Tolerance = 1e-6;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_certify_the_corner_touch_without_subdividing_the_wall(bool reverse)
    {
        var shaft = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(default, 1, 2));
        var block = BrepConverter.ToRecord(Corner(Math.Sqrt(.5)));
        var a = reverse ? block : shaft;
        var b = reverse ? shaft : block;
        // At x=y=1/sqrt(2) the vertical corner is one radius from the axis.
        // Both coordinate intervals overlap those of the wall by nearly .293.
        var left = 2000;
        var depth = BrepOperations.GetPenetrationDepth(a, b, Tolerance, ref left) ?? throw new InvalidOperationException();
        await Assert.That(depth.LowerBound).IsEqualTo(0d);
        await Assert.That(depth.UpperBound).IsGreaterThan(0d);
        await Assert.That(depth.UpperBound).IsLessThan(1e-9);
        await Assert.That(depth.IsResolved(Tolerance)).IsTrue();
        await Assert.That(left is > 0 and < 2000).IsTrue();

        // Replay the same conversion and proof with one poll missing.
        var shortBudget = 2000 - left - 1;
        await Assert.That(() => BrepOperations.GetPenetrationDepth(a, b, Tolerance, ref shortBudget))
            .Throws<BrepPenetrationWorkLimitException>();
        await Assert.That(shortBudget).IsEqualTo(0);
    }

    [Test]
    public async Task Should_reject_the_radial_shortcut_when_one_corner_enters_the_material()
    {
        // At the middle station the near corner is radial distance .96. No
        // axial cap intervenes between the corner and the unit wall.
        var shaft = BrepPrimitives.CreateCylinder(default, 1, 2);
        var block = Corner(.96 * Math.Sqrt(.5));
        var depth = shaft.GetPenetrationDepth(block, .01) ?? throw new InvalidOperationException();
        await Assert.That(depth.UpperBound).IsGreaterThanOrEqualTo(.04 - 1e-12);
        await Assert.That(depth.LowerBound).IsGreaterThan(.01);
    }

    private static Brep Corner(double coordinate) =>
        BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(coordinate, coordinate, .25)), 1, 1, 1.5);
}
