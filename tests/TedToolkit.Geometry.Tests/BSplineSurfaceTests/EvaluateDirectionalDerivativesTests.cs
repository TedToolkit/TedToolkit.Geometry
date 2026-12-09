namespace TedToolkit.Geometry.Tests;

internal sealed class EvaluateDirectionalDerivativesTests
{
    [Test]
    public async Task Should_use_the_unmodified_mixed_partial_at_a_native_pole()
    {
        var surface = NativePole();
        // surface.surface_p7, dirderiv_pole_0_0.5_h2.
        var result = surface.EvaluateDirectionalDerivatives(0, .5, new(3, 4), 2, SplineKnotSide.Left, SplineKnotSide.Left);

        await Assert.That(result.Position).IsEqualTo(new Point3d(0, 0, 1));
        await Match(result.First, new(1.2, 0, -.6));
        await Match(result.Second, new(0, 3.84, 0));
        await Assert.That(result.Third).IsNull();
    }

    [Test]
    public async Task Should_match_the_native_rational_third_order_at_the_selected_knot_side()
    {
        var surface = NativeCylinder();
        // surface.surface_p7, dirderiv_cyl_0.5_0.5_h3. Native KnotVector::find_span uses
        // [U[i], U[i + 1]) for Side::Left, so the golden selects the physical right span.
        var left = surface.EvaluateDirectionalDerivatives(.5, .5, new(.6, .8), 3, SplineKnotSide.Left, SplineKnotSide.Left);
        var right = surface.EvaluateDirectionalDerivatives(.5, .5, new(.6, .8), 3, SplineKnotSide.Right, SplineKnotSide.Left);

        await Assert.That(right.Position.OffsetFrom(new(-2, 0, 1.5)).Length).IsLessThan(1e-12);
        await Match(right.First, new(0, -6.788225099390856, 2.4000000000000004));
        await Match(right.Second, new(23.04, -9.543480477076107, 0));
        await Match(right.Third, new(97.174940565052, 97.17494056505203, -1.2278178473934531e-14));
        // Reflection reverses U through the shared knot and reverses the spatial Y component.
        await Match(left.First, new(0, -6.788225099390856, 2.4000000000000004));
        await Match(left.Second, new(23.04, 9.543480477076107, 0));
        await Match(left.Third, new(-97.174940565052, 97.17494056505203, 0));
    }

    [Test]
    public async Task Should_allow_position_and_zero_direction_and_refuse_an_unavailable_order()
    {
        var surface = NativePole();
        var position = surface.EvaluateDirectionalDerivatives(0, .5, new(double.NaN, 0), 0);
        var zero = surface.EvaluateDirectionalDerivatives(0, .5, default, 3);
        var zeroVector = default(Vector3d);

        await Assert.That(position).IsEqualTo(new DirectionalDerivatives3d(new(0, 0, 1), null, null, null));
        await Assert.That(zero).IsEqualTo(new DirectionalDerivatives3d(new(0, 0, 1), zeroVector, zeroVector, zeroVector));
        // surface.surface_p7, dirderiv_pole_0_0.5_h4.
        await Assert.That(() => surface.EvaluateDirectionalDerivatives(0, .5, new(.6, .8), 4)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => surface.EvaluateDirectionalDerivatives(0, .5, new(double.NaN, 0), 1)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_use_the_supplied_scale_below_the_native_unitization_floor()
    {
        var result = NativePole().EvaluateDirectionalDerivatives(0, .5, new(3e-13, 4e-13), 2);

        await Assert.That(result.First!.Value.Subtract(new(6e-13, 0, -3e-13)).Length).IsLessThan(1e-27);
        await Assert.That(result.Second!.Value.Subtract(new(0, 9.6e-25, 0)).Length).IsLessThan(1e-39);
    }

    private static BSplineSurface NativePole() => new(2, 2,
        [new(0, 0, 1), new(0, 0, 1), new(0, 0, 1),
         new(1, -1, .5), new(1, 0, .5), new(1, 1, .5),
         new(2, -2, 0), new(2, 0, 0), new(2, 2, 0)],
        [0, 0, 0, 1, 1, 1], [0, 0, 0, 1, 1, 1]);

    private static BSplineSurface NativeCylinder()
    {
        Point2d[] ring = [new(2, 0), new(2, 2), new(0, 2), new(-2, 2), new(-2, 0), new(-2, -2), new(0, -2), new(2, -2), new(2, 0)];
        var points = new Point3d[18];
        var weights = new double[18];
        for (var i = 0; i < ring.Length; i++)
        {
            points[2 * i] = new(ring[i].X, ring[i].Y, 0);
            points[2 * i + 1] = new(ring[i].X, ring[i].Y, 3);
            var weight = i % 2 == 0 ? 1 : .7071067811865476;
            weights[2 * i] = weight;
            weights[2 * i + 1] = weight;
        }
        return new(2, 1, points, [0, 0, 0, .25, .25, .5, .5, .75, .75, 1, 1, 1], [0, 0, 1, 1], weights);
    }

    private static async Task Match(Vector3d? actual, Vector3d expected)
    {
        await Assert.That(actual.HasValue).IsTrue();
        await Assert.That(actual!.Value.Subtract(expected).Length).IsLessThan(2e-10);
    }
}
