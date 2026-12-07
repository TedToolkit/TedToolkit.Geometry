namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class ProceduralBlendJetTests
{
    private const string Fixture = "round_face_datums";
    private const string Override = "TEDTOOLKIT_ROUND_FACE_DATUMS_REFERENCE";

    [Test]
    [Arguments(false, "constant")]
    [Arguments(false, "law")]
    [Arguments(false, "law-knot")]
    [Arguments(true, "constant")]
    [Arguments(true, "law")]
    [Arguments(true, "law-knot")]
    [Arguments(false, "chamfer")]
    [Arguments(true, "chamfer")]
    public async Task Should_differentiate_the_seeded_contacts_and_section(bool cylinder, string kind)
    {
        var fixture = HighOrderRoundDefinitionTests.CreateMovingDefinition(2, cylinder, false);
        ProceduralBlendDefinition3d definition = kind == "chamfer"
            ? ExactRoundBuilder.CreateChamferSurface(fixture.First.Surface, fixture.Second.Surface, fixture.Leader,
                fixture.FirstSeed, fixture.SecondSeed, new SetbackChamfer(.61, .47, Math.PI / 3))
            : ExactRoundBuilder.CreateCircularRoundSurface(fixture.First, fixture.Second, fixture.Leader,
                fixture.FirstSeed, fixture.SecondSeed, CircularRoundDefinitionTests.ReadLaw(kind));
        var stations = kind == "law-knot" ? new[] { (.5, .41, -1), (.5, .41, 1) }
            : new[] { (.42, .41, 0), (.71, .68, 0) };
        var native = cylinder ? null : await SolidCoreReference.ReadObservations(Fixture, Override);
        for (var i = 0; i < stations.Length; i++)
        {
            var (s, t, direction) = stations[i];
            var side = direction < 0 ? SplineKnotSide.Left : SplineKnotSide.Right;
            var actual = await CheckPartials(definition, s, t, side, direction);
            if (native is not null)
                await MatchNative(actual, native[$"moving-{kind}-{i}"]);
        }
    }

    [Test]
    [Arguments(2, false)]
    [Arguments(2, true)]
    [Arguments(3, false)]
    [Arguments(3, true)]
    [Arguments(4, false)]
    [Arguments(4, true)]
    public async Task Should_match_pinned_high_order_jets_with_fixed_and_moving_weights(int order, bool equalArea)
    {
        var definition = HighOrderRoundDefinitionTests.CreateMovingDefinition(order, false, equalArea);
        var native = await SolidCoreReference.ReadObservations(Fixture, Override);
        var mode = equalArea ? "equal-area" : "fixed";
        for (var i = 0; i < 2; i++)
        {
            var row = native[$"moving-g{order}-{mode}-{i}"];
            var actual = await CheckPartials(definition, row[0], row[1], SplineKnotSide.Right);
            await MatchNative(actual, row);
        }
    }

    [Test]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    public async Task Should_evaluate_the_affine_station_for_each_section_order(int order)
    {
        var first = new RollingBallSupport(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)), 1);
        var second = new RollingBallSupport(new PlanarSurface3d(default, new(0, 1, 0), new(0, 0, 1)), 1);
        var leader = new LineSegment3d(new(1, 0, 1), new(1, 3, 1));
        var firstSeed = new BSplineCurve2d(1, [new(1, 0), new(1, 3)], [0, 0, 1, 1]);
        var secondSeed = new BSplineCurve2d(1, [new(0, 1), new(3, 1)], [0, 0, 1, 1]);
        ProceduralBlendDefinition3d definition = order == 1
            ? ExactRoundBuilder.CreateCircularRoundSurface(first, second, leader, firstSeed, secondSeed)
            : ExactRoundBuilder.CreateHighOrderRoundSurface(first, second, leader, firstSeed, secondSeed, order, .3);
        var jet = await CheckPartials(definition, .37, .26, SplineKnotSide.Right);
        await Match(jet.DerivativeU, new(0, 3, 0));
        await Match(jet.DerivativeUU, default);
        await Match(jet.DerivativeUV, default);
    }

    [Test]
    public async Task Should_apply_the_swapped_signed_chart_to_all_second_partials()
    {
        var fixture = HighOrderRoundDefinitionTests.CreateMovingDefinition(2, false, false);
        var definition = ExactRoundBuilder.CreateCircularRoundSurface(fixture.First, fixture.Second, fixture.Leader,
            fixture.FirstSeed, fixture.SecondSeed, CircularRoundDefinitionTests.ReadLaw("law"));
        var form = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var map = new ProceduralBlendParameterMap(new(.8, .21), new(-.6, .65), true);
        var surface = new ProceduralBlendSurface3d(definition, form, .01, map);
        const double u = .62, v = .28;
        var uv = map.ToDefinition(u, v);
        await Assert.That(definition.TryEvaluateJet(uv.X, uv.Y, out var expected, SplineKnotSide.Left)).IsTrue();
        await Assert.That(surface.TryEvaluateJet(u, v, out var actual)).IsTrue();
        await Assert.That(actual.Position).IsEqualTo(expected.Position);
        await Match(actual.DerivativeU, expected.DerivativeV.Scale(.65));
        await Match(actual.DerivativeV, expected.DerivativeU.Scale(-.6));
        await Match(actual.DerivativeUU, expected.DerivativeVV.Scale(.65 * .65));
        await Match(actual.DerivativeUV, expected.DerivativeUV.Scale(-.6 * .65));
        await Match(actual.DerivativeVV, expected.DerivativeUU.Scale(.6 * .6));
    }

    internal static async Task<SurfaceDerivatives3d> CheckPartials(ProceduralBlendDefinition3d definition, double s, double t, SplineKnotSide side,
        int knotDirection = 0)
    {
        await Assert.That(definition.TryEvaluateJet(s, t, out var actual, side)).IsTrue();
        var (point, ds, dt) = definition.EvaluateWithDerivatives(s, t, side);
        await Assert.That(actual.Position.OffsetFrom(point).Length).IsLessThan(1e-10);
        await Match(actual.DerivativeU, ds);
        await Match(actual.DerivativeV, dt);

        const double h = 1e-5;
        var before = definition.EvaluateWithDerivatives(s, t - h, side);
        var after = definition.EvaluateWithDerivatives(s, t + h, side);
        await Match(actual.DerivativeUV, after.DerivativeU.Subtract(before.DerivativeU).Divide(2 * h), 2e-7);
        await Match(actual.DerivativeVV, after.DerivativeV.Subtract(before.DerivativeV).Divide(2 * h), 2e-7);
        var step = h * (knotDirection == 0 ? 1 : knotDirection);
        var nearby = definition.EvaluateWithDerivatives(s + step, t, side);
        if (knotDirection == 0)
        {
            var previous = definition.EvaluateWithDerivatives(s - h, t, side);
            await Match(actual.DerivativeUU, nearby.DerivativeU.Subtract(previous.DerivativeU).Divide(2 * h), 2e-7);
        }
        else
        {
            var farther = definition.EvaluateWithDerivatives(s + 2 * step, t, side);
            var difference = nearby.DerivativeU.Subtract(ds).Scale(4).Subtract(farther.DerivativeU.Subtract(ds));
            await Match(actual.DerivativeUU, difference.Divide(2 * step), 2e-7);
        }
        return actual;
    }

    private static async Task MatchNative(SurfaceDerivatives3d actual, double[] row)
    {
        await Assert.That(actual.Position.OffsetFrom(new(row[2], row[3], row[4])).Length).IsLessThan(1e-9);
        await Match(actual.DerivativeU, ReadVector(5));
        await Match(actual.DerivativeV, ReadVector(8));
        await Match(actual.DerivativeUU, ReadVector(11));
        await Match(actual.DerivativeUV, ReadVector(14));
        await Match(actual.DerivativeVV, ReadVector(17));

        Vector3d ReadVector(int i) => new(row[i], row[i + 1], row[i + 2]);
    }

    private static async Task Match(Vector3d actual, Vector3d expected, double tolerance = 1e-9) =>
        await Assert.That(actual.Subtract(expected).Length).IsLessThan(tolerance).Because($"expected {expected}, observed {actual}");
}
