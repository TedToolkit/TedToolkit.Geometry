// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts solidcore/src/query/curve_surface_gap/cone_residual.rs::a_circle_on_its_cone_and_a_ruling_are_bounded_in_closed_form.

namespace TedToolkit.Geometry.Tests.CurveGapQueriesTests;

internal sealed class BoundedRadialArcSupportTests
{
    private const double Height = 1.5;
    private const double Rise = .001;

    /// <summary>Certifies the pinned sector and its displaced arc at the measured native distance allowance.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_certify_a_positive_rational_arc_on_its_bounded_radial_support(bool cylindrical)
    {
        var frame = Frame3d.Identity;
        var (support, radius) = CreateSupport(frame, cylindrical);
        var station = Station(frame);
        var chart = new Bounds2d(Radians(30), 0, Radians(100), 3);
        var exact = Arc(frame, radius, 30, 100);
        var displaced = Arc(frame, radius + Rise, 30, 100);
        var tight = 1e-12 * (1 + radius);
        var displacementLimit = Rise * (1 + 1e-9) + tight;

        await Assert.That(exact.TryCertifyOnSurfaces(support, station, tight, firstDomain: chart)).IsTrue();
        await Assert.That(displaced.TryCertifyOnSurfaces(support, station, 1e-6, firstDomain: chart)).IsFalse();
        await Assert.That(displaced.TryCertifyOnSurfaces(support, station, displacementLimit, firstDomain: chart)).IsTrue();
    }

    /// <summary>Keeps the same certificate when the placed arc traverses the chart in reverse on a shifted turn.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_certify_the_reversed_arc_on_a_placed_shifted_chart(bool cylindrical)
    {
        if (!Frame3d.TryCreate(new(3, -7, 5), new(1, 2, 0), new(-2, 1, 4), out var frame))
            throw new InvalidOperationException("The arc test frame is invalid.");
        var (support, radius) = CreateSupport(frame, cylindrical);
        var chart = new Bounds2d(Math.Tau + Radians(30), 0, Math.Tau + Radians(100), 3);
        var curve = Arc(frame, radius, 100, 30);

        await Assert.That(curve.TryCertifyOnSurfaces(Station(frame), support, 1e-10,
            new(.125, .875), secondDomain: chart)).IsTrue();
    }

    /// <summary>Refuses charts which miss the curve by angle or height, and curves with no sub-half-turn sector.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_cropped_and_half_turn_witnesses(bool cylindrical)
    {
        var frame = Frame3d.Identity;
        var (support, radius) = CreateSupport(frame, cylindrical);
        var station = Station(frame);
        var exact = Arc(frame, radius, 30, 100);
        var halfTurn = Arc(frame, radius, 1, 181);

        await Assert.That(exact.TryCertifyOnSurfaces(support, station, 1e-6,
            firstDomain: new(Radians(40), 0, Radians(90), 3))).IsFalse();
        await Assert.That(exact.TryCertifyOnSurfaces(support, station, 1e-6,
            firstDomain: new(Radians(30), 1.6, Radians(100), 3))).IsFalse();
        await Assert.That(halfTurn.TryCertifyOnSurfaces(support, station, 1e-8,
            firstDomain: new(0, 0, Radians(270), 3))).IsFalse();
    }

    /// <summary>Refuses a geometrically supported Bézier span when the rational evaluator loses its endpoint weight.</summary>
    [Test]
    public async Task Should_refuse_a_radial_bezier_with_an_unevaluable_weight()
    {
        var cone = new ConeSurface3d(Frame3d.Identity, 2, Math.Atan(-1d / 3));
        var points = new[] { cone.Evaluate(1, .5), cone.Evaluate(1, 1.5), cone.Evaluate(1, 2.5) };
        var curve = new BSplineCurve(2, points, [0, 0, 0, 1, 1, 1], [1e-240, 1, 1e240]);
        var chart = new Bounds2d(.5, 0, 1.5, 3);

        await Assert.That(() => curve.Evaluate(0)).Throws<ArithmeticException>();
        await Assert.That(curve.TryCertifyOnSurfaces(cone, cone, 1e-9, firstDomain: chart, secondDomain: chart)).IsFalse();
    }

    private static (ISurface3d Support, double Radius) CreateSupport(Frame3d frame, bool cylindrical) => cylindrical
        ? (new CylinderSurface3d(frame, 2), 2)
        : (new ConeSurface3d(frame, 2, Math.Atan(-1d / 3)), 1.5);

    private static PlanarSurface3d Station(Frame3d frame) => new(frame.Origin.Along(frame.ZAxis, Height), frame.XAxis, frame.YAxis);

    private static BSplineCurve Arc(Frame3d frame, double radius, double fromDegrees, double toDegrees)
    {
        var from = Radians(fromDegrees);
        var to = Radians(toDegrees);
        var middle = .5 * (from + to);
        var weight = Math.Cos(Radians(.5 * Math.Abs(toDegrees - fromDegrees)));
        return new(2, [Point(from, radius), Point(middle, radius / weight), Point(to, radius)],
            [0, 0, 0, 1, 1, 1], [1, weight, 1]);

        Point3d Point(double angle, double scale) => frame.ToWorld(new Point3d(scale * Math.Cos(angle), scale * Math.Sin(angle), Height));
    }

    private static double Radians(double degrees) => degrees * (Math.PI / 180);
}
