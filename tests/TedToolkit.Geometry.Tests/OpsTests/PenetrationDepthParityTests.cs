using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.OpsTests;

// solidcore/tests/contact_between_bodies.rs:204–300 and solidcore-ops/src/contact.rs:258–281.
internal sealed class PenetrationDepthParityTests
{
    private const double Threshold = .001;
    private static Brep Cube(Point3d corner, double size = 10) =>
        BrepPrimitives.CreateBox(Frame3d.Identity.Translate(corner.OffsetFrom(default)), size, size, size);

    [Test]
    [Arguments(0d, 10d, 20d, 30d)]
    [Arguments(45d, 10d, 20d, 30d)]
    [Arguments(0d, 1e12, 0d, 0d)]
    [Arguments(0d, 0d, 1e12, 0d)]
    public async Task Should_enclose_each_placed_cube_depth_and_leave_the_inputs_untouched(double degrees, double x,
        double y, double z)
    {
        var frame = Frame3d.Identity.Rotate(new(1, 0, 0), degrees * Math.PI / 180).Translate(new(x, y, z));
        var body = BrepPrimitives.CreateBox(frame, 10, 10, 10);
        var prepared = body.PrepareContact();
        var first = body.Vertices[0].Point;
        foreach (var (station, expected) in new[] { (12d, 0d), (10d, 0d), (8d, 2d), (0d, 0d) })
        {
            var other = BrepPrimitives.CreateBox(frame.Translate(frame.YAxis.Scale(station)), 10, 10, 10);
            var depth = prepared.GetPenetrationDepth(other, Threshold);
            await Check(depth, expected);
            await Assert.That(body.Vertices[0].Point).IsEqualTo(first);
            await Assert.That(body.Faces.Length).IsEqualTo(6);
            await Assert.That(body.Edges.Length).IsEqualTo(12);
            await Assert.That(body.Shells.Length).IsEqualTo(2);
        }
    }

    [Test]
    public async Task Should_measure_the_inner_boundary_in_both_orders_even_without_boundary_contact()
    {
        var outer = Cube(default);
        var inner = Cube(new(4, 4, 4), 2);
        await Check(outer.GetPenetrationDepth(inner, Threshold), 4);
        await Check(inner.GetPenetrationDepth(outer, Threshold), 4);
        await Check(outer.GetPenetrationDepth(outer, Threshold), 0);
    }

    [Test]
    public async Task Should_enclose_the_unit_ball_threshold_without_choosing_a_side_at_equality()
    {
        var ball = BrepPrimitives.CreateSphere(default, 1);
        var other = BrepPrimitives.CreateSphere(Frame3d.Identity.Translate(new(1.875, 0, 0)), 1);
        var depth = ball.GetPenetrationDepth(other, .125) ?? throw new InvalidOperationException();
        await Check(depth, .125, .125);
        await Assert.That(depth.IsResolved(.125)).IsFalse();
        await Check(ball.GetPenetrationDepth(ball, Threshold), 0);
        await Check(ball.GetPenetrationDepth(BrepPrimitives.CreateSphere(default, 5), Threshold), 4);
    }

    [Test]
    public async Task Should_limit_the_depth_of_a_coaxial_wall_by_the_nearest_end_or_side()
    {
        foreach (var height in new[] { 20d, 1d })
        {
            var small = BrepPrimitives.CreateCylinder(default, 3, height);
            var large = BrepPrimitives.CreateCylinder(default, 5, height);
            await Check(small.GetPenetrationDepth(large, Threshold), Math.Min(2, .5 * height));
            await Check(large.GetPenetrationDepth(small, Threshold), Math.Min(2, .5 * height));
        }

        var taper = BrepPrimitives.CreateCone(default, 4, 4 - 1e-7, 1e7);
        var wall = BrepPrimitives.CreateCylinder(default, 5, 1e7);
        var held = taper.GetPenetrationDepth(wall, Threshold) ?? throw new InvalidOperationException();
        await Assert.That(held.IsResolved(Threshold)).IsFalse();
        await Assert.That(held.UpperBound).IsGreaterThanOrEqualTo(1 + 1e-7 * .99);
    }

    [Test]
    public async Task Should_distinguish_local_fuel_caller_cancellation_and_geometric_brackets()
    {
        var first = BrepConverter.ToRecord(Cube(default));
        var second = BrepConverter.ToRecord(Cube(new(8, 2, 2)));
        var left = 0;
        await Assert.That(() => BrepOperations.GetPenetrationDepth(first, second, Threshold, ref left))
            .Throws<BrepPenetrationWorkLimitException>();
        await Assert.That(left).IsEqualTo(0);
        await Assert.That(() => BrepOperations.GetPenetrationDepth(first, second, Threshold, ref left, new(true)))
            .Throws<OperationCanceledException>();
        await Assert.That(left).IsEqualTo(0);

        left = 10000;
        await Check(BrepOperations.GetPenetrationDepth(first, second, Threshold, ref left), 2);
        await Assert.That(left is > 0 and < 10000).IsTrue();
    }

    [Test]
    public async Task Should_refuse_sheets_invalid_thresholds_and_canceled_queries()
    {
        var a = Cube(default);
        var sheet = BrepPrimitives.CreatePlanarRectangle(default, 2, 2);
        await Assert.That(() => a.GetPenetrationDepth(sheet, Threshold)).Throws<InvalidOperationException>();
        await Assert.That(() => sheet.GetPenetrationDepth(a, Threshold)).Throws<InvalidOperationException>();
        foreach (var invalid in new[] { 0d, -1d, double.PositiveInfinity, double.NaN })
            await Assert.That(() => a.GetPenetrationDepth(a, invalid)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => a.GetPenetrationDepth(a, Threshold, new(true))).Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_decline_a_retained_procedural_definition_with_a_fitted_chart()
    {
        // The retained support and the portable spline differ inside a span.
        Point3d a = new(3, -2, 3), b = new(4, -2, 3), c = new(4, -2, 3.5), d = new(3, -2, 3.5);
        var screw = BrepPrimitives.CreateScrewSweep([new LineSegment3d(a, b), new LineSegment3d(b, c),
            new LineSegment3d(c, d), new LineSegment3d(d, a)], new(1, -2, 3), new(0, 0, 2), 2.8, .08, tolerance: .01);
        await Assert.That(screw.IsManifoldSolid).IsTrue();
        await Assert.That(screw.Faces.ToArray().Any(face => face.ProceduralSweep is not null)).IsTrue();
        await Assert.That(screw.GetPenetrationDepth(Cube(default), Threshold)).IsNull();
    }

    private static async Task Check(BrepPenetrationDepth? result, double exact, double tolerance = Threshold)
    {
        var depth = result ?? throw new InvalidOperationException("An enclosure was required.");
        await Assert.That(depth.LowerBound >= 0 && depth.LowerBound <= exact && exact <= depth.UpperBound).IsTrue();
        if (exact == 0)
            await Assert.That(depth.UpperBound).IsLessThanOrEqualTo(tolerance);
        else
            await Assert.That(depth.UpperBound).IsLessThanOrEqualTo(depth.LowerBound + tolerance / 8);
        if (exact != tolerance)
            await Assert.That(depth.IsResolved(tolerance)).IsTrue();
    }
}
