using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceMorphCurveTests
{
    private static readonly Bounds2d Window = new(0, 0, 1, 1);
    private static readonly PlanarSurface3d Base = new(default, new(1, 0, 0), new(0, 1, 0));
    private static readonly BSplineSurface Target = new(2, 1,
        [new(0, 0, 0), new(0, 1, 0), new(.5, 0, 0), new(.5, 1, 0), new(1, 0, 1), new(1, 1, 1)],
        [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refit_a_bounded_curve_in_the_authored_parameter_at_a_certified_tolerance(bool rational)
    {
        var source = rational
            ? new BSplineCurve(2, [new(.2, .3, 0), new(.65, .35, .2), new(.8, .7, .1)],
                [2, 2, 2, 4, 4, 4], [1, .76, 1])
            : new BSplineCurve(1, [new(.2, .3, 0), new(.8, .7, .1)], [2, 2, 4, 4]);
        var map = new SurfaceMorphMap(Base, Window, Target, Window, new(OffsetMode: SurfaceMorphOffsetMode.Translate));
        var original = (SplineCurveRecord)CurveConverter.ToRecord(source);
        var interval = new ParameterInterval(2.25, 3.8);
        const double tolerance = 1e-4;
        await Assert.That(SurfaceOperations.TryRefitMorphedCurve(map, original, new(interval.Min, interval.Max), tolerance,
            out var form, out var bound)).IsTrue();
        await Assert.That(bound).IsLessThanOrEqualTo(tolerance);
        var fitted = CurveConverter.ToKernel(form!);
        await Assert.That(fitted.DomainStart).IsEqualTo(interval.Min);
        await Assert.That(fitted.DomainEnd).IsEqualTo(interval.Max);
        for (var i = 0; i <= 100; i++)
        {
            var parameter = interval.Evaluate(i / 100d);
            var point = source.Evaluate(parameter);
            var expected = new Point3d(point.X, point.Y, point.Z + point.X * point.X);
            await Assert.That(fitted.Evaluate(parameter).OffsetFrom(expected).Length).IsLessThanOrEqualTo(bound);
        }
    }

    [Test]
    public async Task Should_refuse_uncertifiable_projection_and_positional_jumps_and_honor_cancellation()
    {
        var map = new SurfaceMorphMap(Base, Window, Target, Window, new(OffsetMode: SurfaceMorphOffsetMode.Translate));
        var outside = new BSplineCurve(1, [new(-.3, .25, 0), new(.8, .7, .1)], [0, 0, 1, 1]);
        var jump = BSplineCurve.FromControlNet(1,
            [new(.2, .2, 0), new(.3, .3, 0), new(.7, .7, 0), new(.8, .8, .1)], [0, 0, .5, .5, 1, 1]);
        await Assert.That(map.TryRefitCurve(outside, new(0, 1), 1e-4, out var missing, out var missingBound)).IsFalse();
        await Assert.That(missing).IsNull();
        await Assert.That(missingBound).IsEqualTo(0);
        await Assert.That(map.TryRefitCurve(jump, new(0, 1), 1e-4, out _, out _)).IsFalse();
        await Assert.That(() => map.TryRefitCurve(jump, new(0, 1), 1e-4, out _, out _, new CancellationToken(true)))
            .Throws<OperationCanceledException>();

        var identity = new SurfaceMorphMap(Base, Window, Target, Window, new(Scale: 0));
        await Assert.That(identity.TryRefitCurve(outside, new(0, 1), 1e-4, out var unchanged, out var identityBound)).IsTrue();
        await Assert.That(ReferenceEquals(outside, unchanged)).IsTrue();
        await Assert.That(identityBound).IsEqualTo(0);
    }
}
