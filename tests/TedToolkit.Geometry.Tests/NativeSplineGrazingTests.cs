namespace TedToolkit.Geometry.Tests;

internal sealed class NativeSplineGrazingTests
{
    /// <summary>Uses the saved clamped and continued derivative directions of a cubic at t=1.5.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_choose_the_native_station_on_either_side_of_the_extrapolation_flag(bool extrapolate)
    {
        // nurbs.b_spline_curve_p1: eval_oob_clamped and eval_oob_enabled.
        var spline = new BSplineCurve(3, [default, new(1, 2, 0), new(3, 2, 1), new(4, 0, 0), new(5, -1, 2)],
            [0, 0, 0, 0, .5, 1, 1, 1, 1]);
        var clamped = new Line3d(new(5, -1, 2), new(6, -6, 12));
        var continued = new Line3d(new(10.25, -3.5, 18.5), new(16.5, -3, 60));

        await Assert.That(CurveProximity.IsGrazingLineAt(spline, 1.5, clamped, extrapolate)).IsEqualTo((bool?)!extrapolate);
        await Assert.That(CurveProximity.IsGrazingLineAt(spline, 1.5, continued, extrapolate)).IsEqualTo((bool?)extrapolate);
        await Assert.That(CurveProximity.IsGrazingLineAt(spline, 1.5, clamped)).IsNull();
    }

    /// <summary>Resolves a stationary spline end using the third operation of the fixed native adv_1180 grazing case.</summary>
    [Test]
    public async Task Should_resolve_the_native_stationary_endpoint_as_non_grazing()
    {
        var spline = new BSplineCurve(2, [default, default, new(2, 1, 0)], [0, 0, 0, 1, 1, 1]);
        var axis = new Line3d(default, new(2, 0, 0));

        await Assert.That(CurveProximity.IsGrazingLineAt(spline, 0, axis, extrapolate: false) is false).IsTrue();
        await Assert.That(CurveProximity.IsGrazingLineAt(spline, 0, new(default, new(4, 2, 0)), extrapolate: true) is false).IsTrue();
        await Assert.That(CurveProximity.IsGrazingLineAt(spline, 0, axis)).IsNull();
    }

    /// <summary>Retains a low-speed tangent when the second derivative is also below the replacement limit.</summary>
    [Test]
    [Arguments(1.05e-6, true)]
    [Arguments(1.25e-6, false)]
    public async Task Should_replace_the_tangent_only_above_the_native_second_derivative_limit(double secondLength, bool expected)
    {
        // The replacement speed at x=1e6 is 1.1000011e-6. The raw cross product exceeds 1e-12 in both rows.
        const double speed = 1.05e-6;
        var start = new Point3d(1e6, 0, 0);
        var spline = new BSplineCurve(2, [start, new(1e6, speed / 2, 0), new(1e6, speed, secondLength / 2)],
            [0, 0, 0, 1, 1, 1]);
        var axis = new Line3d(start, new(0, 1, 0));

        await Assert.That(CurveProximity.IsGrazingLineAt(spline, 0, axis, extrapolate: false)).IsEqualTo((bool?)expected);
        await Assert.That(CurveProximity.IsGrazingLineAt(spline, 0, axis)).IsNull();
    }
}
