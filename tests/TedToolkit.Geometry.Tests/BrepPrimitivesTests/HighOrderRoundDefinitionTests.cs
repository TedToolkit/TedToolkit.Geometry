namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class HighOrderRoundDefinitionTests
{
    [Test]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    public async Task Should_match_the_seeded_section_for_unequal_offsets_on_two_parallel_cylinders(int order)
    {
        const double separation = 3;
        const double firstRadius = 2;
        const double secondRadius = 1.8;
        const double firstOffset = .4;
        const double secondOffset = .15;
        const double firstOuter = firstRadius + firstOffset;
        const double secondOuter = secondRadius + secondOffset;
        var x = (firstOuter * firstOuter - secondOuter * secondOuter + separation * separation) / (2 * separation);
        var y = Math.Sqrt(firstOuter * firstOuter - x * x);
        var a = new RollingBallSupport(new CylinderSurface3d(Frame3d.Identity, firstRadius), firstOffset);
        var b = new RollingBallSupport(new CylinderSurface3d(Frame3d.Identity.Translate(new(separation, 0, 0)), secondRadius),
            secondOffset);
        var leader = new LineSegment3d(new(x, y, 0), new(x, y, 2));
        var firstSeed = Seed(Math.Atan2(y, x));
        var secondSeed = Seed(Math.Atan2(y, x - separation));
        var definition = ExactRoundBuilder.CreateHighOrderRoundSurface(a, b, leader, firstSeed, secondSeed, order);
        await Assert.That(definition.TryCreateStraightSplineForm(1e-7, out var form)).IsTrue();

        const double u = .37;
        await Assert.That(ExactRoundBuilder.TryCreateHighOrderSectionAt(new(a, firstSeed.Evaluate(u)),
            new(b, secondSeed.Evaluate(u)), leader, u, order, out var station)).IsTrue();
        foreach (var v in new[] { .1, .37, .72 })
        {
            var (p, dv) = station!.Section.EvaluateWithDerivative(v);
            var (actual, along, across) = form!.EvaluateWithDerivatives(u, v);
            await Assert.That(actual.OffsetFrom(p).Length).IsLessThan(1e-9);
            await Assert.That(across.Subtract(dv).Length).IsLessThan(1e-8);
            await Assert.That(along.Subtract(new(0, 0, 2)).Length).IsLessThan(1e-9);
        }

        static BSplineCurve2d Seed(double angle) => new(1, [new(angle, 0), new(angle, 2)], [0, 0, 1, 1]);
    }

    private const double Radius = .4;

    [Test]
    [Arguments(2, false, false)]
    [Arguments(2, false, true)]
    [Arguments(2, true, false)]
    [Arguments(2, true, true)]
    [Arguments(3, false, false)]
    [Arguments(3, false, true)]
    [Arguments(3, true, false)]
    [Arguments(3, true, true)]
    [Arguments(4, false, false)]
    [Arguments(4, false, true)]
    [Arguments(4, true, false)]
    [Arguments(4, true, true)]
    public async Task Should_match_the_native_definition_on_a_curved_leader(int order, bool cylinder, bool equalArea)
    {
        var surface = CreateMovingDefinition(order, cylinder, equalArea);
        var shape = cylinder ? "cylinder" : "graph";
        var mode = equalArea ? "equal-area" : "fixed";
        var native = await SolidCoreReference.ReadObservations("high_order_rounds", "TEDTOOLKIT_HIGH_ORDER_ROUNDS_SOLIDCORE_REFERENCE");
        var row = native[$"definition-{order}-{shape}-{mode}"];
        await Assert.That(surface.Domain).IsEqualTo(new Bounds2d(0, 0, 1, 1));
        for (var i = 0; i < row.Length; i += 11)
        {
            var u = row[i];
            var v = row[i + 1];
            var (point, along, across) = surface.EvaluateWithDerivatives(u, v);
            await Assert.That(point.OffsetFrom(ReadPoint(row, i + 2)).Length).IsLessThan(1e-10);
            await Assert.That(along.Subtract(ReadVector(row, i + 5)).Length).IsLessThan(1e-9);
            await Assert.That(across.Subtract(ReadVector(row, i + 8)).Length).IsLessThan(1e-9);
            await Assert.That(point.OffsetFrom(surface.Evaluate(u, v)).Length).IsLessThan(1e-12);

            const double h = 2e-5;
            if (u > h && u < 1 - h)
            {
                var secant = surface.Evaluate(u + h, v).OffsetFrom(surface.Evaluate(u - h, v)).Divide(2 * h);
                await Assert.That(along.Subtract(secant).Length).IsLessThan(2e-7);
            }
            if (v > h && v < 1 - h)
            {
                var secant = surface.Evaluate(u, v + h).OffsetFrom(surface.Evaluate(u, v - h)).Divide(2 * h);
                await Assert.That(across.Subtract(secant).Length).IsLessThan(2e-7);
            }
        }
    }

    [Test]
    public async Task Should_select_the_requested_support_piece_at_a_knot_crossing()
    {
        var round = CreateKnotDefinition();

        const double t = .5;
        const double h = 1e-6;
        var left = round.EvaluateWithDerivatives(.5, t, SplineKnotSide.Left);
        var right = round.EvaluateWithDerivatives(.5, t, SplineKnotSide.Right);
        var before = round.EvaluateWithDerivatives(.5 - h, t);
        var after = round.EvaluateWithDerivatives(.5 + h, t);
        var native = await SolidCoreReference.ReadObservations("high_order_rounds", "TEDTOOLKIT_HIGH_ORDER_ROUNDS_SOLIDCORE_REFERENCE");
        var row = native["definition-3-knot-fixed"];
        await Assert.That(left.Point.OffsetFrom(ReadPoint(row, 2)).Length).IsLessThan(1e-11);
        await Assert.That(right.Point.OffsetFrom(ReadPoint(row, 13)).Length).IsLessThan(1e-11);
        await Assert.That(left.DerivativeU.Subtract(ReadVector(row, 5)).Length).IsLessThan(1e-10);
        await Assert.That(right.DerivativeU.Subtract(ReadVector(row, 16)).Length).IsLessThan(1e-10);
        await Assert.That(left.DerivativeV.Subtract(ReadVector(row, 8)).Length).IsLessThan(1e-10);
        await Assert.That(right.DerivativeV.Subtract(ReadVector(row, 19)).Length).IsLessThan(1e-10);
        await Assert.That(left.Point.OffsetFrom(right.Point).Length).IsGreaterThan(1e-4);
        await Assert.That(left.Point.OffsetFrom(before.Point.Along(before.DerivativeU, h)).Length).IsLessThan(1e-10);
        await Assert.That(right.Point.OffsetFrom(after.Point.Along(after.DerivativeU, -h)).Length).IsLessThan(1e-10);
        await Assert.That(left.DerivativeU.Subtract(before.DerivativeU).Length).IsLessThan(1e-5);
        await Assert.That(right.DerivativeU.Subtract(after.DerivativeU).Length).IsLessThan(1e-5);
        await Assert.That(round.Evaluate(.5, t)).IsEqualTo(right.Point);
    }

    internal static HighOrderRoundSurface3d CreateKnotDefinition()
    {
        var profile = new (double X, double Z)[] { (0, 0), (.5, 0), (1, .25), (1.5, .5), (2, 1.35) };
        var points = profile.SelectMany(point => new Point3d[] { new(point.X, 0, point.Z), new(point.X, 4, point.Z) }).ToArray();
        var first = new BSplineSurface(2, 1, points, [0, 0, 0, 1, 1, 2, 2, 2], [0, 0, 4, 4]);
        const double tilt = .12;
        var centerX = 1 - Radius * .5 / Math.Sqrt(1.25);
        var centerZ = .25 + Radius / Math.Sqrt(1.25);
        var wallX = centerX - 2 * tilt - Radius * Math.Sqrt(1 + tilt * tilt);
        var wall = new PlanarSurface3d(new(wallX, 0, 0), new(tilt, 1, 0), new(0, 0, 1));
        var leader = new LineSegment3d(new(centerX, .4, centerZ), new(centerX, 3.6, centerZ));
        var seed1 = Seed(new(.8, .4), new(1.2, 3.6));
        var seed2 = Seed(new(.45, .65), new(3.65, .65));
        return ExactRoundBuilder.CreateHighOrderRoundSurface(new(first, Radius), new(wall, Radius), leader,
            seed1, seed2, 3, thumbweight: .2);
    }

    [Test]
    public async Task Should_use_the_common_domain_and_refuse_unsolved_contacts()
    {
        var source = CreateMovingDefinition(2, false, false);
        var first = new BSplineCurve2d(1, [new(.95, .4), new(1.3, 3.5)], [.1, .1, .85, .85]);
        var second = new BSplineCurve2d(1, [new(.45, .62), new(3.55, .84)], [.2, .2, .9, .9]);
        var clipped = ExactRoundBuilder.CreateHighOrderRoundSurface(source.First, source.Second, source.Leader, first, second, 2);
        await Assert.That(clipped.Domain).IsEqualTo(new Bounds2d(.2, 0, .85, 1));
        await Assert.That(() => clipped.Evaluate(.19, .5)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => clipped.Evaluate(.5, double.NaN)).Throws<ArgumentOutOfRangeException>();
        var singular = ExactRoundBuilder.CreateHighOrderRoundSurface(source.First, source.First, source.Leader, first, first, 2);
        await Assert.That(() => singular.Evaluate(.5, .5)).Throws<ArithmeticException>();
    }

    internal static HighOrderRoundSurface3d CreateMovingDefinition(int order, bool cylinder, bool equalArea)
    {
        ISurface3d first = cylinder ? CreateCylinder() : CreateGraph();
        var wall = new PlanarSurface3d(new(.35, 0, 0), new(.12, 1, 0), new(0, 0, 1));
        var (z0, z1, z2) = cylinder ? (1.45, 1.35, 1.07) : (.62, .75, .84);
        var leader = new BSplineCurve(2, [new(.75, .4, z0), new(1.1, 2.1, z1), new(1.18, 3.5, z2)],
            [0, 0, 0, 1, 1, 1]);
        var (u0, u1) = cylinder ? (.66, .52) : (.95, 1.3);
        return ExactRoundBuilder.CreateHighOrderRoundSurface(new(first, Radius), new(wall, Radius), leader,
            Seed(new(u0, .4), new(u1, 3.5)), Seed(new(.45, z0), new(3.55, z2)), order, equalArea ? null : .3);
    }

    private static BSplineSurface CreateGraph()
    {
        var points = new Point3d[9];
        for (var i = 0; i <= 2; i++)
        for (var j = 0; j <= 2; j++)
        {
            var y = 2d * j;
            var z = (i == 2 ? .8 : 0) + .035 * i * y + (j == 2 ? .16 : 0);
            points[3 * i + j] = new(i, y, z);
        }
        return new(2, 2, points, [0, 0, 0, 2, 2, 2], [0, 0, 0, 4, 4, 4]);
    }

    private static HomogeneousBSplineSurface CreateCylinder()
    {
        var w = Math.Sqrt(.5);
        return new(2, 1, [new(new(2, 0, 0), 1), new(new(2, 4, 0), 1),
            new(new(2 * w, 0, 2 * w), w), new(new(2 * w, 4 * w, 2 * w), w),
            new(new(0, 0, 2), 1), new(new(0, 4, 2), 1)], [0, 0, 0, 1, 1, 1], [0, 0, 4, 4]);
    }

    private static BSplineCurve2d Seed(Point2d first, Point2d second) => new(1, [first, second], [0, 0, 1, 1]);

    private static Point3d ReadPoint(double[] row, int i) => new(row[i], row[i + 1], row[i + 2]);

    private static Vector3d ReadVector(double[] row, int i) => new(row[i], row[i + 1], row[i + 2]);
}
