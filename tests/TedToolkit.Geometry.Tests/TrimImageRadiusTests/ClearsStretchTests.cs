namespace TedToolkit.Geometry.Tests.TrimImageRadiusTests;

internal sealed class ClearsStretchTests
{
    private const double Tolerance = 1e-3;
    private const double TangentStretch = Tolerance / 4.8;

    /// <summary>Certifies the genuine zero-speed cubic in either direction and on a translated interval.</summary>
    [Test]
    [Arguments(0d, false)]
    [Arguments(0d, true)]
    [Arguments(1000d, true)]
    public async Task Should_certify_a_genuine_stationary_tangent_stretch(double min, bool reversed)
    {
        var curve = MakeCubic(min, reversed);
        var side = reversed ? SplineKnotSide.Left : SplineKnotSide.Right;

        await Assert.That(TrimImageRadius.ClearsStretch(curve, MakePlane(), new(min, min + 1), side,
            TangentStretch, Tolerance, default)).IsTrue();
    }

    /// <summary>Refuses a genuine cubic when its radius grows more slowly than half the requested line.</summary>
    [Test]
    public async Task Should_refuse_a_radius_below_half_the_growth_line()
    {
        var curve = MakeCubic(0, reversed: false);

        await Assert.That(TrimImageRadius.ClearsStretch(curve, MakePlane(), new(0, 1), SplineKnotSide.Right,
            .4 * TangentStretch, Tolerance, default)).IsFalse();
    }

    /// <summary>Certifies an unchanged cubic when knot insertion shortens its first rounding-level piece.</summary>
    [Test]
    public async Task Should_cap_the_rounding_sliver_at_the_first_knot()
    {
        var curve = MakeCubic(0, reversed: false);
        var acceleration = curve.EvaluateJet(0).SecondDerivative.Length;
        var quarter = .25 * 1024 * Math.ScaleB(double.Hypot(.6, .6), -52);
        var knot = .9 * Math.Sqrt(2 * quarter / acceleration);
        var refined = curve.InsertKnot(knot);

        await Assert.That(TrimImageRadius.ClearsStretch(refined, MakePlane(), new(0, 1), SplineKnotSide.Right,
            TangentStretch, Tolerance, default)).IsTrue();
    }

    /// <summary>Refuses the rounding sliver where the nearest representable parameter moves too far in UV.</summary>
    [Test]
    public async Task Should_refuse_a_sliver_that_exceeds_the_trim_rounding()
    {
        var min = Math.ScaleB(1, 33);
        var curve = MakeCubic(min, reversed: false);

        await Assert.That(TrimImageRadius.ClearsStretch(curve, MakePlane(), new(min, min + 1), SplineKnotSide.Right,
            TangentStretch, Tolerance, default)).IsFalse();
    }

    /// <summary>Refuses to clear a tight turn beyond an initial span of almost coincident controls.</summary>
    [Test]
    public async Task Should_check_the_turn_beyond_a_collapsed_end_span()
    {
        var next = Math.BitIncrement(.2);
        var curve = new BSplineCurve(3,
            [new(.2, .2, 0), new(.2, .2, 0), new(next, .2, 0), new(Math.BitIncrement(next), .2, 0),
                new(.6, .2, 0), new(.6, .201, 0), new(.2, .202, 0), new(.2, .6, 0)],
            [0, 0, 0, 0, 1e-4, 1e-3, 2e-3, 3e-3, 1, 1, 1, 1]);

        await Assert.That(TrimImageRadius.ClearsStretch(curve, MakePlane(), new(0, 1), SplineKnotSide.Right,
            .05, Tolerance, default)).IsFalse();
    }

    /// <summary>Combines a certified stationary stretch with the ordinary radius bound on the remaining trim.</summary>
    [Test]
    public async Task Should_require_both_the_ordinary_radius_and_the_end_stretch()
    {
        var curve = MakeCubic(0, reversed: false);
        var surface = MakePlane();
        var domain = new ParameterInterval(0, 1);

        await Assert.That(TrimImageRadius.ClearsWithEndStretches(curve, surface, domain,
            Tolerance, 1.2 * TangentStretch, 0, default)).IsTrue();
        await Assert.That(TrimImageRadius.ClearsWithEndStretches(curve, surface, domain,
            Tolerance, .4 * TangentStretch, 0, default)).IsFalse();
    }

    /// <summary>Encloses rounding on a rational sphere and refuses a cusp inside the measured stretch.</summary>
    [Test]
    [Arguments(SplineKnotSide.Right)]
    [Arguments(SplineKnotSide.Left)]
    public async Task Should_certify_a_latitude_but_refuse_a_cusp_near_the_pole(SplineKnotSide side)
    {
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 6).Faces[0].NurbsForm;
        var chart = sphere.ActiveSurfaceBounds;
        var middle = chart.V.Midpoint;
        var arc = new BSplineCurve(1, [new(chart.U.Evaluate(.1), middle, 0),
            new(chart.U.Evaluate(.7), middle, 0)], [0, 0, 1, 1]);
        var x = chart.U.Midpoint;
        var y = chart.V.Evaluate(.985);
        var dx = 1e-5 * chart.Width;
        var dy = .002 * chart.Height;
        var cusp = new BSplineCurve(2, [new(x - dx, y + dy, 0), new(x, y - dy, 0),
            new(x + dx, y + dy, 0)], [0, 0, 0, 1, 1, 1]);
        var unit = new ParameterInterval(0, 1);

        await Assert.That(TrimImageRadius.ClearsStretch(arc, sphere, unit, side, 1, Tolerance, default)).IsTrue();
        await Assert.That(TrimImageRadius.ClearsStretch(cusp, sphere, unit, side, 1, Tolerance, default)).IsFalse();
    }

    private static BSplineCurve MakeCubic(double min, bool reversed)
    {
        Point3d[] controls = [new(.2, .2, 0), new(.2, .2, 0), new(.6, .2, 0), new(.6, .6, 0)];
        if (reversed)
            Array.Reverse(controls);
        var max = min + 1;
        return new(3, controls, [min, min, min, min, max, max, max, max]);
    }

    private static BSplineSurface MakePlane() => new(1, 1,
        [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);
}
