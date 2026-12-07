using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.OffsetSurfaceTests;

internal sealed class AnalyticRoundStationTests
{
    private const double Radius = .6;

    [Test]
    [Arguments("cross-source-boundary", false)]
    [Arguments("wrap-closed-turn", false)]
    [Arguments("wrap-closed-turn", true)]
    public async Task Should_solve_contacts_and_high_order_jets_on_the_analytic_continuation(string key, bool swapped)
    {
        var row = (await ReadNative())[key];
        var revolution = Cylinder(row[0]);
        var first = FirstSeed(revolution, row, swapped);
        var second = SecondSeed(row);
        var guide = Leader(row);
        var order = (int)row[3];
        await Assert.That(ExactRoundBuilder.TryCreateHighOrderSectionAt(first, second, guide, row[2], order, out var result)).IsTrue();
        var station = result!;
        await Assert.That(station.Center.OffsetFrom(Point(row, 6)).Length).IsLessThan(2e-10);
        await MatchContact(station.First, row, 9, order, swapped);
        await MatchContact(station.Second, row, 17 + 3 * order, order, swapped: false);
        await Assert.That(station.First.Point.OffsetFrom(station.Center).Length).IsEqualTo(Radius).Within(1e-11);
        await Assert.That(station.Second.Point.OffsetFrom(station.Center).Length).IsEqualTo(Radius).Within(1e-11);
        await Assert.That(station.Section.Evaluate(0).OffsetFrom(station.First.Point).Length).IsLessThan(1e-12);
        await Assert.That(station.Section.Evaluate(1).OffsetFrom(station.Second.Point).Length).IsLessThan(1e-12);

        var u = swapped ? station.First.Parameters.Y : station.First.Parameters.X;
        await Assert.That(u).IsGreaterThan(revolution.SplineDomain.U.Max);
        if (key == "wrap-closed-turn")
        {
            var seed = swapped ? first.Seed.Y : first.Seed.X;
            var period = revolution.SplineDomain.Width * 360 / row[0];
            await Assert.That(seed - u).IsGreaterThan(2.9 * period);
            if (!swapped)
            {
                Action outOfChart = () => RollingBallSupport.FromRevolution(revolution, Radius, new Bounds2d(first.Seed));
                await Assert.That(outOfChart).Throws<ArgumentOutOfRangeException>();
            }
        }
    }

    [Test]
    public async Task Should_certify_and_exchange_a_round_with_a_prepared_exterior_contact_chart()
    {
        var row = (await ReadNative())["cross-source-boundary"];
        var revolution = Cylinder(row[0]);
        var stationU = row[9];
        var first = RollingBallSupport.FromRevolution(revolution, Radius,
            new Bounds2d(stationU, 0, stationU, 10));
        var second = SecondSeed(row).Support;
        var leader = Leader(row);
        var seedA = new BSplineCurve2d(1, [new(stationU, 0), new(stationU, 10)], [0, 0, 1, 1]);
        var seedB = new BSplineCurve2d(1, [new(row[5], 0), new(row[5], 10)], [0, 0, 1, 1]);
        var round = ExactRoundBuilder.CreateCircularRoundSurface(first, second, leader, seedA, seedB);
        const double tolerance = 1e-6;
        await Assert.That(round.TryCreateSplineForm(tolerance, out var certificate)).IsTrue();
        var faceId = new BrepFaceId(0);
        var body = BrepPrimitives.CreateRectangularSplineSheet(certificate!.NurbsForm, null)
            .WithProceduralBlend(faceId, round, tolerance);
        var restored = BrepConverter.ToKernel(BrepConverter.ToRecord(body), validateTopology: true).GetFace(faceId).ProceduralBlend!;
        await Assert.That(restored.Definition.First.SplineKind).IsEqualTo(RollingBallSplineKind.Cylinder);
        await Assert.That(restored.Evaluate(row[2], 0).OffsetFrom(Point(row, 11)).Length).IsLessThan(2e-9);
        await Assert.That(restored.Evaluate(row[2], 1).OffsetFrom(Point(row, 25)).Length).IsLessThan(2e-9);
        foreach (var s in new[] { .14, .37, .86 })
            await Assert.That(restored.Evaluate(s, .42).OffsetFrom(certificate.NurbsForm.Evaluate(s, .42)).Length).IsLessThan(tolerance);
    }

    [Test]
    public async Task Should_clip_a_circular_generator_to_one_copy_of_the_contact()
    {
        var revolution = SurfaceOfRevolution3d.CreateTorus(Frame3d.Identity, 10, 3).WithStepDomain(new(0, -60, 200, 60));
        var original = revolution.SplineDomain.V;
        var support = RoundStationSupport.FromRevolution(revolution, Radius, new(.42, original.Evaluate(2.21)));
        var chart = support.AnalyticExtension!.PrepareContact(support.Seed);
        await Assert.That(chart.ActiveDomain.V.Max).IsGreaterThan(original.Evaluate(2.2));
        await Assert.That(chart.ConstrainContact(support.Seed).Y).IsEqualTo(original.Evaluate(2)).Within(2e-12);
        await Assert.That(chart.ConstrainContact(new(.42, original.Evaluate(-1.26))).Y)
            .IsEqualTo(original.Evaluate(-1)).Within(2e-12);
        await Assert.That(chart.ConstrainContact(new(.42, original.Evaluate(1.98))).Y)
            .IsEqualTo(original.Evaluate(1.98)).Within(2e-12);
    }

    private static async Task MatchContact(RoundStationContact actual, double[] row, int start, int order, bool swapped)
    {
        await Assert.That(actual.Parameters.X).IsEqualTo(row[start + (swapped ? 1 : 0)]).Within(2e-10);
        await Assert.That(actual.Parameters.Y).IsEqualTo(row[start + (swapped ? 0 : 1)]).Within(2e-10);
        await Assert.That(actual.Point.OffsetFrom(Point(row, start + 2)).Length).IsLessThan(2e-10);
        var expectedNormal = Point(row, start + 5).OffsetFrom(default).Scale(swapped ? -1 : 1);
        await Assert.That(actual.Normal.Subtract(expectedNormal).Length).IsLessThan(2e-10);
        for (var e = 0; e < order; e++)
            await Assert.That(actual.RadiusDerivatives[e].Subtract(Point(row, start + 8 + 3 * e).OffsetFrom(default)).Length)
                .IsLessThan(2e-7);
    }

    private static RoundStationSupport FirstSeed(SurfaceOfRevolution3d revolution, double[] row, bool swapped)
    {
        var u = revolution.SplineDomain.U.Evaluate(row[1]);
        var v = 10 * row[2] - .17;
        return RoundStationSupport.FromRevolution(revolution, swapped ? -Radius : Radius, swapped ? new(v, u) : new(u, v), swapped);
    }

    private static RoundStationSupport SecondSeed(double[] row) =>
        new(new(new PlanarSurface3d(new(row[4], 0, 0), new(0, 1, 0), new(0, 0, 1)), Radius),
            new(row[5] + .22, 10 * row[2] + .12));

    private static LineSegment3d Leader(double[] row) =>
        new(new(row[6] + .1, row[7] - .2, 0), new(row[6] + .1, row[7] - .2, 10));

    private static Point3d Point(double[] row, int start) => new(row[start], row[start + 1], row[start + 2]);

    private static SurfaceOfRevolution3d Cylinder(double sweep) =>
        SurfaceOfRevolution3d.CreateBoundedCylinder(Frame3d.Identity, 5, 10).WithStepDomain(new(0, 0, sweep, 10));

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("analytic_round_stations", "TEDTOOLKIT_ANALYTIC_ROUND_STATIONS_REFERENCE");
}
