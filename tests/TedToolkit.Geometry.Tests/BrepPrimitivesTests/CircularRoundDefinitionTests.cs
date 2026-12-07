namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class CircularRoundDefinitionTests
{
    [Test]
    [Arguments(false, "constant")]
    [Arguments(false, "law")]
    [Arguments(false, "law-knot")]
    [Arguments(true, "constant")]
    [Arguments(true, "law")]
    [Arguments(true, "law-knot")]
    public async Task Should_match_native_sections_and_their_first_partials(bool cylinder, string mode)
    {
        var fixture = HighOrderRoundDefinitionTests.CreateMovingDefinition(2, cylinder, false);
        var law = ReadLaw(mode);
        var surface = ExactRoundBuilder.CreateCircularRoundSurface(fixture.First, fixture.Second, fixture.Leader,
            fixture.FirstSeed, fixture.SecondSeed, law);
        var native = await SolidCoreReference.ReadObservations("high_order_rounds", "TEDTOOLKIT_HIGH_ORDER_ROUNDS_SOLIDCORE_REFERENCE");
        var row = native[$"definition-1-{(cylinder ? "cylinder" : "graph")}-{mode}"];
        for (var i = 0; i < row.Length; i += 11)
        {
            var u = row[i];
            var v = row[i + 1];
            var leftKnot = mode == "law-knot" && i == 0;
            var side = leftKnot ? SplineKnotSide.Left : SplineKnotSide.Right;
            var (point, along, across) = surface.EvaluateWithDerivatives(u, v, side);
            await Assert.That(point.OffsetFrom(new(row[i + 2], row[i + 3], row[i + 4])).Length).IsLessThan(1e-10);
            await Assert.That(along.Subtract(new(row[i + 5], row[i + 6], row[i + 7])).Length).IsLessThan(1e-9);
            await Assert.That(across.Subtract(new(row[i + 8], row[i + 9], row[i + 10])).Length).IsLessThan(1e-9);
            if (!leftKnot)
                await Assert.That(point.OffsetFrom(surface.Evaluate(u, v)).Length).IsLessThan(1e-12);

            const double h = 1e-5;
            if (mode == "law-knot")
            {
                // At the kink each envelope half tends to its own circle. Use a
                // second-order one-sided difference towards the requested half.
                var step = leftKnot ? -h : h;
                var q1 = surface.Evaluate(u + step, v).OffsetFrom(point);
                var q2 = surface.Evaluate(u + 2 * step, v).OffsetFrom(point);
                await Assert.That(q1.Scale(4).Subtract(q2).Divide(2 * step).Subtract(along).Length).IsLessThan(1e-7);
            }
            else if (u > h && u < 1 - h)
            {
                var secant = surface.Evaluate(u + h, v).OffsetFrom(surface.Evaluate(u - h, v)).Divide(2 * h);
                await Assert.That(secant.Subtract(along).Length).IsLessThan(1e-7);
            }
            if (mode != "law-knot" && v > h && v < 1 - h)
            {
                var secant = surface.Evaluate(u, v + h).OffsetFrom(surface.Evaluate(u, v - h)).Divide(2 * h);
                await Assert.That(secant.Subtract(across).Length).IsLessThan(1e-7);
            }
        }
    }

    internal static BSplineCurve? ReadLaw(string mode)
    {
        Point3d[] radii = [new(.32, 0, 0), new(.53, 0, 0), new(.43, 0, 0)];
        return mode switch
        {
            "law" => new BSplineCurve(2, radii, [0, 0, 0, 1, 1, 1], [1, .8, 1]),
            "law-knot" => new BSplineCurve(1, radii, [0, 0, .5, 1, 1]),
            _ => null,
        };
    }

    [Test]
    public async Task Should_follow_the_touch_circle_of_a_varying_ball_on_opposite_support_sides()
    {
        var law = new BSplineCurve(1, [new(.5, 0, 0), new(.8, 0, 0)], [0, 0, 1, 1]);
        var surface = CreatePlanarRound(law);
        foreach (var u in new[] { 0d, .25, .5, 1d })
        {
            var radius = .5 + .3 * u;
            var ball = new Point3d(radius, 3 * u, -radius);
            var velocity = new Vector3d(.3, 3, -.3);
            var signedSpeed = -.3 * radius / velocity.Length;
            var circleCenter = ball.Along(velocity, signedSpeed / velocity.Length);
            var touchRadius = Math.Sqrt(radius * radius - signedSpeed * signedSpeed);
            for (var i = 0; i <= 8; i++)
            {
                var (point, along, across) = surface.EvaluateWithDerivatives(u, i / 8d);
                var radial = point.OffsetFrom(circleCenter);
                var ballRadial = point.OffsetFrom(ball);
                await Assert.That(Math.Abs(ballRadial.Length - radius)).IsLessThan(1e-12);
                await Assert.That(Math.Abs(radial.Length - touchRadius)).IsLessThan(1e-12);
                await Assert.That(Math.Abs(radial.Dot(velocity))).IsLessThan(1e-12);
                await Assert.That(Math.Abs(radial.Dot(across))).IsLessThan(1e-12);
                await Assert.That(Math.Abs(ballRadial.Dot(along))).IsLessThan(1e-12);
            }
            await Assert.That(surface.Evaluate(u, 0).OffsetFrom(new(radius, 3 * u, 0)).Length).IsLessThan(1e-12);
            await Assert.That(surface.Evaluate(u, 1).OffsetFrom(new(0, 3 * u, -radius)).Length).IsLessThan(1e-12);
        }
    }

    [Test]
    public async Task Should_clip_to_the_law_interval_and_refuse_nonpositive_stations()
    {
        var law = new BSplineCurve(1, [new(0, 0, 0), new(.8, 0, 0)], [.2, .2, .85, .85]);
        var surface = CreatePlanarRound(law);
        await Assert.That(surface.Domain).IsEqualTo(new Bounds2d(.2, 0, .85, 1));
        await Assert.That(() => surface.Evaluate(.19, .5)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => surface.Evaluate(.2, .5)).Throws<ArithmeticException>();
        await Assert.That(surface.EvaluateWithDerivatives(.85, .5, SplineKnotSide.Right))
            .IsEqualTo(surface.EvaluateWithDerivatives(.85, .5, SplineKnotSide.Left));
    }

    private static CircularRoundSurface3d CreatePlanarRound(BSplineCurve law)
    {
        var first = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var second = new PlanarSurface3d(default, new(0, 1, 0), new(0, 0, 1));
        var leader = new LineSegment3d(default, new(0, 3, 0));
        var firstSeed = new BSplineCurve2d(1, [new(.5, 0), new(.8, 3)], [0, 0, 1, 1]);
        var secondSeed = new BSplineCurve2d(1, [new(0, -.5), new(3, -.8)], [0, 0, 1, 1]);
        return ExactRoundBuilder.CreateCircularRoundSurface(new(first, -1), new(second, 2), leader, firstSeed, secondSeed, law);
    }
}
