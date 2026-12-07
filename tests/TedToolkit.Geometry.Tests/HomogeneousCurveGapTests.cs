using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class HomogeneousCurveGapTests
{
    private static readonly PlanarSurface3d Plane = new(default, new(1, 0, 0), new(0, 1, 0));
    private static readonly Bounds2d Domain = new(0, 0, 1, 1);
    private static readonly double[] QuadraticKnots = [0, 0, 0, 1, 1, 1];

    [Test]
    [Arguments("stored", true)]
    [Arguments("negative", false)]
    [Arguments("mixed", false)]
    [Arguments("zero", false)]
    public async Task Should_certify_raw_homogeneous_lifts_and_record_curves(string name, bool nativeCertified)
    {
        var native = (await CurvatureSampleReference.Read())[$"certified-curve-gap-homogeneous-{name}"];
        var target = Plane.CreatePatch(Domain);
        var controls = MakeControls(name);
        var spatial = new HomogeneousBSplineCurve(2, controls, QuadraticKnots);
        var uv = new HomogeneousBSplineCurve2d(2, Array.ConvertAll(controls,
            p => new HomogeneousPoint2d(new(p.Numerator.X, p.Numerator.Y), p.Weight)), QuadraticKnots);
        await Assert.That(native[0] == 1).IsEqualTo(nativeCertified);
        await Assert.That(native[2] == 1).IsEqualTo(nativeCertified);
        var bounded = spatial.TryBoundLiftGap(uv, target, out var bound);
        await Assert.That(bounded).IsTrue();
        await Assert.That(bound).IsGreaterThanOrEqualTo(.125 - 2e-15);
        await Assert.That(bound).IsLessThan(.125126);
        if (nativeCertified)
            await Assert.That(bound).IsEqualTo(native[1]).Within(.00013);
        var enclosed = spatial.TryBoundLiftGapAt(uv, target, .37, out var point);
        await Assert.That(enclosed).IsTrue();
        await Assert.That(point.Contains(.125)).IsTrue();
        await Assert.That(point.Length).IsLessThan(1e-10);
        if (nativeCertified)
            await Assert.That(point.Min).IsEqualTo(native[3]).Within(1e-10);

        var supported = true;
        for (var i = 0; i <= 256; i++)
        {
            var t = i / 256d;
            var paired = uv.Evaluate(t);
            var distance = spatial.Evaluate(t).OffsetFrom(target.Evaluate(paired.X, paired.Y)).Length;
            supported &= distance <= bound + 2e-15 && Math.Abs(distance - .125) <= 2e-15;
        }
        await Assert.That(supported).IsTrue();

        var face = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(Plane, Domain));
        var curve = CurveConverter.ToRecord(spatial);
        var portable = BrepOperations.TryBoundCurveToFaceGap(face, new(0), curve, out var faceBound,
            sufficientBound: .1255);
        await Assert.That(portable).IsTrue();
        await Assert.That(faceBound).IsGreaterThanOrEqualTo(.125 - 2e-15);
        await Assert.That(faceBound).IsLessThanOrEqualTo(.1255);
    }

    [Test]
    public async Task Should_refuse_a_pole_and_bound_intervals_on_each_regular_side()
    {
        var native = (await CurvatureSampleReference.Read())["certified-curve-gap-homogeneous-pole"];
        var curve = new HomogeneousBSplineCurve(1, [new(new(.25, .5, .125), 1), new(new(-.75, -.5, -.125), -1)], [0, 0, 1, 1]);
        var uv = Guide();
        var target = Plane.CreatePatch(Domain);
        await Assert.That(native[0]).IsEqualTo(0d);
        await Assert.That(native[2]).IsEqualTo(0d);
        await Assert.That(curve.TryBoundLiftGap(uv, target, out _)).IsFalse();
        await Assert.That(curve.TryBoundLiftGapAt(uv, target, .5, out _)).IsFalse();

        // W(t) = 1 - 3t has no zero at a dyadic probe. Its span still cannot be enclosed.
        var betweenSamples = new HomogeneousBSplineCurve(1,
            [new(new(.25, .5, .125), 1), new(new(-1.5, -1, -.25), -2)], [0, 0, 1, 1]);
        await Assert.That(betweenSamples.TryEvaluate(.3125, out _) && betweenSamples.TryEvaluate(.34375, out _)).IsTrue();
        await Assert.That(betweenSamples.TryBoundLiftGap(uv, target, out _)).IsFalse();

        var record = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(Plane, Domain));
        var source = CurveConverter.ToRecord(curve);
        await Assert.That(BrepOperations.TryBoundCurveToFaceGap(record, new(0), source, out _)).IsFalse();
        foreach (var range in new ParameterInterval[] { new(0, .15), new(.85, 1) })
        {
            var proved = BrepOperations.TryBoundCurveToFaceGap(record, new(0), source, out var upper, range,
                sufficientBound: .1252);
            await Assert.That(proved).IsTrue();
            await Assert.That(upper).IsGreaterThanOrEqualTo(.125 - 2e-15);
            await Assert.That(upper).IsLessThan(.12521);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_enclose_both_sides_of_a_position_break(bool higherOnRight)
    {
        var native = (await CurvatureSampleReference.Read())["certified-curve-gap-homogeneous-break"];
        var left = higherOnRight ? .01 : .4;
        var right = higherOnRight ? .4 : .01;
        var curve = new HomogeneousBSplineCurve(1,
            [new(new(.25, .5, .02), 1), new(new(.435, .5, left), 1), new(new(.435, .5, right), 1), new(new(.75, .5, .01), 1)],
            [0, 0, .37, .37, 1, 1]);
        var uv = Guide();
        var target = Plane.CreatePatch(Domain);
        if (!higherOnRight)
        {
            await Assert.That(native[0]).IsEqualTo(1d);
            await Assert.That(native[1]).IsLessThan(left);
            await Assert.That(native[2]).IsEqualTo(1d);
            await Assert.That(native[3]).IsEqualTo(right).Within(1e-10);
        }
        var whole = curve.TryBoundLiftGap(uv, target, out var bound);
        await Assert.That(whole).IsTrue();
        await Assert.That(bound).IsEqualTo(.4).Within(1e-10);
        var truncated = curve.TryBoundLiftGap(uv, target, out var truncatedBound, new(0, .37));
        await Assert.That(truncated).IsTrue();
        await Assert.That(truncatedBound).IsEqualTo(.4).Within(1e-10);
        var before = curve.TryBoundLiftGapAt(uv, target, .37, out var leftGap, SplineKnotSide.Left);
        var after = curve.TryBoundLiftGapAt(uv, target, .37, out var rightGap);
        await Assert.That(before && after).IsTrue();
        await Assert.That(leftGap.Contains(left) && rightGap.Contains(right)).IsTrue();
        await Assert.That(leftGap.Length + rightGap.Length).IsLessThan(1e-10);
    }

    private static BSplineCurve2d Guide() => new(1, [new(.25, .5), new(.75, .5)], [0, 0, 1, 1]);

    private static HomogeneousPoint3d[] MakeControls(string name)
    {
        HomogeneousPoint3d[] stored = [new(new(2.5, 3, 1.25), 10), new(new(1.5, 1.5, .375), 3), new(new(6, 4, 1), 8)];
        return name switch
        {
            "negative" => Array.ConvertAll(stored, p => new HomogeneousPoint3d(p.Numerator.Scale(-1), -p.Weight)),
            "mixed" => [new(new(.25, .3, .125), 1), new(new(-.125, -.125, -.03125), -.25), new(new(.75, .6, .125), 1)],
            "zero" => [new(new(.25, .3, .125), 1), new(new(.1, .05, 0), 0), new(new(.75, .6, .125), 1)],
            _ => stored,
        };
    }
}
