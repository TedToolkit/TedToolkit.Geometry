using TedToolkit.Geometry.Tests.ValidationSpatialIndexTests;

namespace TedToolkit.Geometry.Tests.TrimPiecePolynomialBoundTests;

internal sealed class TryBoundTests
{
    private static readonly double[] LinearKnots = [0, 0, 1, 1];
    private static readonly ParameterInterval Unit = new(0, 1);

    /// <summary>Composes the authored spline polynomials and encloses native same-parameter witnesses.</summary>
    [Test]
    [Arguments("bilinear-gap")]
    [Arguments("bilinear-offset")]
    [Arguments("rational-gap")]
    [Arguments("multicell-gap")]
    public async Task Should_bound_the_residual_on_whole_spans_and_across_cells(string name)
    {
        var native = (await ValidationGapReference.Read())[name];
        var (curve, trim, surface, uv) = ReadFixture(name);
        var certified = TrimPiecePolynomialBound.TryBound(curve, Unit, trim, Unit, surface, uv.U, uv.V, out var bound);

        await Assert.That(certified).IsTrue();
        var gap = name switch { "multicell-gap" => .25, "bilinear-offset" => 1d / 64, _ => 0 };
        await Assert.That(bound).IsGreaterThanOrEqualTo(gap);
        await Assert.That(bound).IsGreaterThanOrEqualTo(native[4] - 1e-14);
        await Assert.That(bound).IsLessThan(gap + 1e-11);
        await Assert.That(native[0]).IsEqualTo(1);
        await Assert.That(bound).IsLessThan(native[1] + 1e-11);

        var bounded = curve.TryBoundTrimImageGap(trim, surface, out var image, resolution: 1e-9);
        await Assert.That(bounded).IsEqualTo(native[2] == 1);
        await Assert.That(image).IsLessThan(Math.Max(gap, native[3]) + 1e-8);
    }

    /// <summary>Splits a mapped piece when its spatial interval crosses a knot and keeps the narrow peak in the public bound.</summary>
    [Test]
    public async Task Should_keep_a_narrow_spike_between_initial_sites()
    {
        var native = (await ValidationGapReference.Read())["spike-gap"];
        const double spike = 1d / 64;
        var target = new BSplineSurface(1, 1, [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)], LinearKnots, LinearKnots);
        var trim = new BSplineCurve(1, [new(0, .5, 0), new(1, .5, 0)], LinearKnots);
        var curve = new BSplineCurve(1, [new(0, .5, 0), new(.5, .5, 0), new(.5 + 1d / 1024, .5, spike),
            new(.5 + 1d / 512, .5, 0), new(1, .5, 0)], [0, 0, .5, .5 + 1d / 1024, .5 + 1d / 512, 1, 1]);

        await Assert.That(TrimPiecePolynomialBound.TryBound(curve, Unit, trim, Unit, target, new(0, 1), .5, out _)).IsFalse();
        await Assert.That(curve.TryBoundTrimImageGap(trim, target, out var bound, resolution: 1e-8)).IsTrue();
        await Assert.That(native[4]).IsEqualTo(spike);
        await Assert.That(bound).IsGreaterThanOrEqualTo(native[4]);
        // The continuous two-way map can give a wider witness than the native directed bound.
        await Assert.That(bound).IsLessThanOrEqualTo(native[3] * 1.002);
    }

    private static (BSplineCurve Curve, ICurve3d Trim, BSplineSurface Surface, (RoundedInterval U, RoundedInterval V) Uv) ReadFixture(string name)
    {
        if (name is "bilinear-gap" or "bilinear-offset")
        {
            var surface = new BSplineSurface(1, 1, [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 2)], LinearKnots, LinearKnots);
            var trim = new BSplineCurve(1, [new(.25, .25, 0), new(.75, .75, 0)], LinearKnots);
            var offset = name == "bilinear-offset" ? 1d / 64 : 0;
            var curve = new BSplineCurve(2, [new(.25, .25, .125 + offset), new(.5, .5, .375 + offset),
                new(.75, .75, 1.125 + offset)], [0, 0, 0, 1, 1, 1]);
            return (curve, trim, surface, (new(.25, .75), new(.25, .75)));
        }
        if (name == "rational-gap")
        {
            var surface = new BSplineSurface(1, 1, [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 2)],
                LinearKnots, LinearKnots, [1, 1, 2, 2]);
            var trim = new HomogeneousBSplineCurve(1, [new(new Vector3d(0, .5, 0), 1), new(new Vector3d(2, 1, 0), 2)], LinearKnots);
            var curve = new BSplineCurve(1, [new(0, .5, 0), new(1, .5, 1)], LinearKnots, [1, 4]);
            return (curve, trim, surface, (new(0, 1), .5));
        }
        var line = new BSplineCurve(1, [new(0, .5, 0), new(1, .5, 0)], LinearKnots);
        var patch = new BSplineSurface(1, 1, [default, new(0, 1, 0), new(.25, 0, 0), new(.25, 1, 0), new(1, 0, 0), new(1, 1, 0)],
            [0, 0, .5, 1, 1], LinearKnots);
        return (line, line, patch, (new(0, 1), .5));
    }
}
