using TedToolkit.Geometry;

namespace TedToolkit.Geometry.Tests;

internal sealed class FilletOffsetSystemTests
{
    [Test]
    public async Task Should_load_the_native_three_by_four_jacobian_using_the_selected_offsets()
    {
        var spline = BSplineSurface.CreatePlanePatch(Frame3d.Identity, new(0, 0, 1, 1));
        var actual = new FilletOffsetSurfaces(new(spline, 99), new(spline, 101));
        var selected = new FilletOffsetSurfaces(new(spline, 7), new(spline, 8));
        var saved = actual;
        var uv = new Point2d(.25, .75);
        await Assert.That(ExactRoundBuilder.TryEvaluateFilletOffsetSystem(ref actual, ref selected, (-.5, -.5),
            uv, uv, out var system)).IsTrue();
        await Assert.That(system!.Converged).IsTrue();
        await Assert.That(system.Residual).IsEqualTo(default(Vector3d));
        await Assert.That(system.Jacobian.RowCount).IsEqualTo(3);
        await Assert.That(system.Jacobian.ColumnCount).IsEqualTo(4);
        double[] expected = [1, 0, -1, 0, 0, 1, 0, -1, 0, 0, 0, 0];
        for (var i = 0; i < expected.Length; i++)
            await Assert.That(system.Jacobian[i]).IsEqualTo(expected[i]).Within(1e-14);
        await Assert.That(actual).IsEqualTo(saved);
        await Assert.That(selected.First!.Distance).IsEqualTo(-.5);
        await Assert.That(selected.Second!.Distance).IsEqualTo(-.5);
        await Assert.That(ReferenceEquals(selected.First.Basis, spline)).IsTrue();
        await Assert.That(selected.Second.Evaluate(uv.X, uv.Y)).IsEqualTo(new Point3d(.25, .75, -.5));
    }

    [Test]
    public async Task Should_load_each_rail_from_its_owner_and_keep_outer_selections_intact()
    {
        var xy = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var xz = new PlanarSurface3d(default, new(2, 0, 0), new(0, 0, 4));
        var actual = new FilletOffsetSurfaces(new(xz, 99), new(xz, 101));
        var selected = new FilletOffsetSurfaces(new(xy, 7), null);
        await Assert.That(ExactRoundBuilder.TryEvaluateFilletOffsetSystem(ref actual, ref selected, (3, 5),
            new(.25, .5), new(.5, .75), out var system)).IsTrue();
        await Assert.That(actual.First!.Distance).IsEqualTo(99d);
        await Assert.That(actual.Second!.Distance).IsEqualTo(5d);
        await Assert.That(selected.First!.Distance).IsEqualTo(3d);
        await Assert.That(selected.Second).IsNull();
        await Assert.That(system!.Converged).IsFalse();
        await Assert.That(system.Residual).IsEqualTo(new Vector3d(-.75, 5.5, 0));
        await Assert.That(system.Jacobian[0, 2]).IsEqualTo(-2d);
        await Assert.That(system.Jacobian[2, 3]).IsEqualTo(-4d);
        var saved = selected;
        var inner = new FilletOffsetSurfaces(null, new(xy, 9));
        await Assert.That(ExactRoundBuilder.TryEvaluateFilletOffsetSystem(ref actual, ref inner, (2, 1),
            default, default, out var nested)).IsTrue();
        await Assert.That(nested!.Residual).IsEqualTo(new Vector3d(0, -2, -1));
        await Assert.That(selected).IsEqualTo(saved);
        await Assert.That(actual.Second!.Distance).IsEqualTo(5d);
        await Assert.That(inner.Second!.Distance).IsEqualTo(1d);
    }

    [Test]
    public async Task Should_preserve_a_selected_prepared_chart_when_setting_the_signed_radius()
    {
        var spline = BSplineSurface.CreatePlanePatch(Frame3d.Identity, new(0, 0, 1, 1));
        var offset = new OffsetSurface3d(spline, 7).PrepareBasisExtension(new(1.25, .25, 1.5, .75));
        var actual = default(FilletOffsetSurfaces);
        var selected = new FilletOffsetSurfaces(offset, new(spline, 8));
        await Assert.That(ExactRoundBuilder.TryEvaluateFilletOffsetSystem(ref actual, ref selected, (2, 2),
            new(1.25, .5), new(1, .5), out var system)).IsTrue();
        await Assert.That(system!.Residual.X).IsEqualTo(.25).Within(1e-12);
        await Assert.That(selected.First!.ExtendedBasis is not null && ReferenceEquals(offset.ExtendedBasis,
            selected.First.ExtendedBasis)).IsTrue();
    }

    [Test]
    public async Task Should_install_both_radii_before_refusing_a_short_tangent_and_keep_writes_in_rail_order()
    {
        var thin = new PlanarSurface3d(default, new(5e-13, 0, 0), new(0, 1, 0));
        var actual = default(FilletOffsetSurfaces);
        var selected = new FilletOffsetSurfaces(new(thin, 4), new(thin, 5));
        await Assert.That(ExactRoundBuilder.TryEvaluateFilletOffsetSystem(ref actual, ref selected, (0, 0),
            default, default, out var system)).IsFalse();
        await Assert.That(system).IsNull();
        await Assert.That(selected.First!.Distance).IsEqualTo(0d);
        await Assert.That(selected.Second!.Distance).IsEqualTo(0d);
        selected = selected with { Second = null };
        await Assert.That(ExactRoundBuilder.TryEvaluateFilletOffsetSystem(ref actual, ref selected, (.5, .75),
            default, default, out system)).IsFalse();
        await Assert.That(selected.First!.Distance).IsEqualTo(.5);
        await Assert.That(system).IsNull();
    }

    [Test]
    public async Task Should_use_strict_scaled_component_tolerance_for_each_iterate()
    {
        var xy = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var actual = new FilletOffsetSurfaces(new(xy, 0), new(xy, 1));
        var selected = default(FilletOffsetSurfaces);
        await Assert.That(ExactRoundBuilder.TryEvaluateFilletOffsetSystem(ref actual, ref selected, (0, 1),
            default, default, out var exact, 1)).IsTrue();
        await Assert.That(exact!.Converged).IsFalse();
        await Assert.That(ExactRoundBuilder.TryEvaluateFilletOffsetSystem(ref actual, ref selected, (0, 1),
            new(1, 0), new(1, 0), out var scaled, 1)).IsTrue();
        await Assert.That(scaled!.Converged).IsTrue();
    }
}
