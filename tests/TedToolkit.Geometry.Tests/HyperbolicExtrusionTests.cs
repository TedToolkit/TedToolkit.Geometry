using Orientation = TedToolkit.Geometry.LinearExtrusionProfileOrientation;

namespace TedToolkit.Geometry.Tests;

internal sealed class HyperbolicExtrusionTests
{
    private const double SemiAxis = 1.3;
    private const double ConjugateAxis = .65;

    /// <summary>Compares the analytic surface and the parameter located on the pinned native spline.</summary>
    [Test]
    [Arguments(0, false, Orientation.Coplanar, true)]
    [Arguments(1, true, Orientation.Perpendicular, false)]
    [Arguments(2, false, Orientation.Coplanar, false)]
    [Arguments(3, true, Orientation.Independent, false)]
    [Arguments(4, false, Orientation.Coplanar, true)]
    public async Task Should_match_the_native_hyperbolic_geometry_and_map_the_trimmed_branch(
        int scenario, bool swapAxes, Orientation orientation, bool parallel)
    {
        var native = (await CurvatureSampleReference.Read())[$"extrusion-hyperbolic-{scenario}"];
        var (profile, sweep, interval) = Fixture(scenario);
        var extrusion = new LinearExtrusionSurface3d(profile, sweep);
        var domain = new Bounds2d(interval.Min, -.4, interval.Max, 2);
        var form = extrusion.ToMappedSplineForm(domain, swapAxes);
        var nativeOrientation = (int)native[0] switch
        {
            1 => Orientation.Perpendicular,
            2 => Orientation.Independent,
            3 => Orientation.Coplanar,
            _ => Orientation.Undetermined,
        };

        await Assert.That(nativeOrientation).IsEqualTo(orientation);
        await Assert.That(extrusion.ClassifyProfile(interval).Orientation).IsEqualTo(nativeOrientation);
        await Assert.That(native[1] != 0).IsEqualTo(parallel);
        await Assert.That(extrusion.CheckGeometry(domain)).IsEqualTo(parallel
            ? LinearExtrusionGeometryIssues.ParallelProfileTangent : LinearExtrusionGeometryIssues.None);
        await Assert.That(form.Spline.Weights.IsEmpty).IsFalse();
        await Assert.That(swapAxes ? form.SplineDomain.V : form.SplineDomain.U).IsEqualTo(interval);

        var largestNativeIdentityGap = 0d;
        for (var index = 3; index < native.Length; index += 9)
        {
            var authored = new Point2d(native[index], native[index + 1]);
            var mapped = form.ToSplineParameters(authored);
            var inverted = form.ToAnalyticParameters(mapped);
            var nativePoint = new Point3d(native[index + 4], native[index + 5], native[index + 6]);
            var point = form.Spline.Evaluate(mapped.X, mapped.Y);
            await Assert.That(native[index + 2]).IsEqualTo(authored.X).Within(2e-12);
            await Assert.That(swapAxes ? mapped.Y : mapped.X).IsEqualTo(native[index + 3]).Within(2e-12);
            await Assert.That(native[index + 7]).IsLessThan(2e-12);
            await Assert.That(point.OffsetFrom(nativePoint).Length).IsLessThan(3e-12);
            await Assert.That(point.OffsetFrom(extrusion.Evaluate(authored.X, authored.Y)).Length).IsLessThan(3e-12);
            await Assert.That(inverted.X).IsEqualTo(authored.X).Within(2e-12);
            await Assert.That(inverted.Y).IsEqualTo(authored.Y);
            largestNativeIdentityGap = Math.Max(largestNativeIdentityGap, native[index + 8]);
        }
        await Assert.That(largestNativeIdentityGap).IsGreaterThan(1e-3);
    }

    /// <summary>Exercises the inverse near both ends of wide and narrow profile intervals.</summary>
    [Test]
    [Arguments(-6, 6)]
    [Arguments(.7, .700001)]
    public async Task Should_keep_a_monotone_correspondence_through_a_range_of_hyperbolic_intervals(double start, double end)
    {
        var profile = new Hyperbola3d(Frame3d.Identity, SemiAxis, ConjugateAxis, new(start, end));
        var extrusion = new LinearExtrusionSurface3d(profile, new(0, 0, 3));
        var domain = new Bounds2d(start, -1, end, 2);
        var form = extrusion.ToMappedSplineForm(domain);
        var previous = double.NegativeInfinity;
        for (var i = 0; i <= 64; i++)
        {
            var p = new Point2d(domain.U.Evaluate(i / 64d), .5);
            var mapped = form.ToSplineParameters(p);
            await Assert.That(mapped.X).IsGreaterThan(previous);
            previous = mapped.X;
            await Assert.That(form.ToAnalyticParameters(mapped).X).IsEqualTo(p.X).Within(3e-13);
            var expected = extrusion.Evaluate(p.X, p.Y);
            var actual = form.Spline.Evaluate(mapped.X, mapped.Y);
            await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(3e-12 * (1 + expected.MaximumMagnitude));
        }
        await Assert.That(form.ToAnalyticParameters(form.SplineDomain.Min)).IsEqualTo(domain.Min);
        await Assert.That(form.ToAnalyticParameters(form.SplineDomain.Max)).IsEqualTo(domain.Max);
        await Assert.That(() => extrusion.ToSplineForm(domain)).Throws<NotSupportedException>();
    }

    private static (Hyperbola3d Profile, Vector3d Direction, ParameterInterval Interval) Fixture(int scenario)
    {
        var profile = new Hyperbola3d(Frame3d.Identity, SemiAxis, ConjugateAxis, new(-2, 2));
        Frame3d.TryCreate(new(4, -7, 2), new(0, 1, 0), new(0, 0, 1), out var frame);
        return scenario switch
        {
            0 => (profile, new(0, 1, 0), new(-1.5, 1.5)),
            1 => (profile, new(0, 0, 1), new(-.6, .9)),
            2 => (profile, new(0, 1, 0), new(-1.45, -.2)),
            3 => (new Hyperbola3d(frame, SemiAxis, ConjugateAxis, new(-2, 2)).Reverse(),
                new(.25, -.75, 2), new(-.9, .6)),
            _ => (profile, new(SemiAxis * Math.Sinh(.4), ConjugateAxis * Math.Cosh(.4), 0), new(.1, .9)),
        };
    }
}
