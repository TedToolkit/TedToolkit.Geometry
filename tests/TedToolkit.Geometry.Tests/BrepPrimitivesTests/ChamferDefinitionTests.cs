namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class ChamferDefinitionTests
{
    [Test]
    [Arguments("setbacks")]
    [Arguments("angle")]
    [Arguments("chord")]
    public async Task Should_convert_dimensions_and_offsets_like_solidcore(string mode)
    {
        var sizes = ReadSizes(mode);
        var (first, second) = sizes.GetSetbacks();
        var (firstOffset, secondOffset) = sizes.GetNormalOffsets();
        var back = ExactChamfer.FromNormalOffsets(firstOffset, secondOffset, sizes.WedgeAngleRadians);
        var native = await ReadNative();
        var row = native[$"chamfer-size-{mode}"];
        await Assert.That(first).IsEqualTo(row[0]).Within(1e-14);
        await Assert.That(second).IsEqualTo(row[1]).Within(1e-14);
        await Assert.That(firstOffset).IsEqualTo(row[2]).Within(1e-14);
        await Assert.That(secondOffset).IsEqualTo(row[3]).Within(1e-14);
        await Assert.That(back.FirstDistance).IsEqualTo(row[4]).Within(1e-14);
        await Assert.That(back.SecondDistance).IsEqualTo(row[5]).Within(1e-14);
        await Assert.That(back.FirstDistance).IsEqualTo(first).Within(1e-14);
        await Assert.That(back.SecondDistance).IsEqualTo(second).Within(1e-14);
    }

    [Test]
    public async Task Should_refuse_the_same_invalid_or_folded_sizes()
    {
        ExactChamfer[] invalid =
        [
            new SetbackChamfer(double.NaN, 1, 1),
            new SetbackChamfer(1, -1, 1),
            new ChordChamfer(0, 1),
            new ChordChamfer(1, Math.PI),
            new ChordChamfer(1, double.PositiveInfinity),
            new AngledChamfer(1, 2, 2),
            new SetbackChamfer(2, .9, Math.PI / 3),
        ];
        var native = await ReadNative();
        var refusals = native["chamfer-size-refusals"];
        await Assert.That(refusals.Length).IsEqualTo(invalid.Length);
        for (var i = 0; i < invalid.Length; i++)
        {
            await Assert.That(refusals[i]).IsEqualTo(1d);
            await Assert.That(() => invalid[i].GetNormalOffsets()).Throws<InvalidOperationException>();
        }
        await Assert.That(new SetbackChamfer(2, 1.1, Math.PI / 3).GetNormalOffsets().First).IsGreaterThan(0d);
    }

    [Test]
    [Arguments(false, "setbacks")]
    [Arguments(false, "angle")]
    [Arguments(false, "chord")]
    [Arguments(true, "setbacks")]
    [Arguments(true, "angle")]
    [Arguments(true, "chord")]
    public async Task Should_match_points_and_partials_on_curved_supports(bool cylinder, string mode)
    {
        var fixture = HighOrderRoundDefinitionTests.CreateMovingDefinition(2, cylinder, false);
        var surface = ExactRoundBuilder.CreateChamferSurface(fixture.First.Surface, fixture.Second.Surface, fixture.Leader,
            fixture.FirstSeed, fixture.SecondSeed, ReadSizes(mode));
        var native = await ReadNative();
        var row = native[$"definition-0-{(cylinder ? "cylinder" : "graph")}-{mode}"];
        for (var i = 0; i < row.Length; i += 11)
        {
            var u = row[i];
            var v = row[i + 1];
            var actual = surface.EvaluateWithDerivatives(u, v);
            await AssertJet(actual, row, i);
            var first = surface.Evaluate(u, 0);
            var chord = surface.Evaluate(u, 1).OffsetFrom(first);
            await Assert.That(actual.Point.OffsetFrom(first.Along(chord, v)).Length).IsLessThan(1e-12);
            await Assert.That(actual.DerivativeV.Subtract(chord).Length).IsLessThan(1e-12);
            const double h = 1e-5;
            if (u > h && u < 1 - h)
            {
                var secant = surface.Evaluate(u + h, v).OffsetFrom(surface.Evaluate(u - h, v)).Divide(2 * h);
                await Assert.That(actual.DerivativeU.Subtract(secant).Length).IsLessThan(1e-7);
            }
        }
    }

    [Test]
    public async Task Should_match_both_sides_at_a_support_knot()
    {
        var fixture = HighOrderRoundDefinitionTests.CreateKnotDefinition();
        var surface = ExactRoundBuilder.CreateChamferSurface(fixture.First.Surface, fixture.Second.Surface, fixture.Leader,
            fixture.FirstSeed, fixture.SecondSeed, new SetbackChamfer(.4, .4, Math.PI / 2));
        var native = await ReadNative();
        var row = native["definition-0-knot-setbacks"];
        var left = surface.EvaluateWithDerivatives(.5, .5, SplineKnotSide.Left);
        var right = surface.EvaluateWithDerivatives(.5, .5, SplineKnotSide.Right);
        await AssertJet(left, row, 0);
        await AssertJet(right, row, 11);
        await Assert.That(left.Point.OffsetFrom(right.Point).Length).IsLessThan(1e-11);
    }

    [Test]
    public async Task Should_resolve_two_plane_rails_in_original_parameters_on_opposite_sides()
    {
        var first = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var second = new PlanarSurface3d(default, new(0, 1, 0), new(0, 0, 1));
        var leader = new LineSegment3d(default, new(0, 3, 0));
        var firstSeed = new BSplineCurve2d(1, [new(.61, 0), new(.61, 3)], [.2, .2, .9, .9]);
        var secondSeed = new BSplineCurve2d(1, [new(0, -.47), new(3, -.47)], [0, 0, 1, 1]);
        var sizes = new SetbackChamfer(.61, .47, Math.PI / 2);
        var surface = ExactRoundBuilder.CreateChamferSurface(first, second, leader, firstSeed, secondSeed, sizes,
            reverseFirstNormal: true);
        await Assert.That(surface.Domain).IsEqualTo(new Bounds2d(.2, 0, .9, 1));
        await Assert.That(() => surface.Evaluate(.19, .5)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => surface.Evaluate(.4, 1.01)).Throws<ArgumentOutOfRangeException>();
        foreach (var u in new[] { .2, .37, .9 })
        foreach (var v in new[] { 0d, .24, 1d })
        {
            var (point, along, across) = surface.EvaluateWithDerivatives(u, v);
            var expected = new Point3d(.61 * (1 - v), 3 * u, -.47 * v);
            await Assert.That(point.OffsetFrom(expected).Length).IsLessThan(1e-12);
            await Assert.That(along.Subtract(new(0, 3, 0)).Length).IsLessThan(1e-12);
            await Assert.That(across.Subtract(new(-.61, 0, -.47)).Length).IsLessThan(1e-12);
        }
    }

    internal static ExactChamfer ReadSizes(string mode) => mode switch
    {
        "setbacks" => new SetbackChamfer(.61, .47, Math.PI / 3),
        "angle" => new AngledChamfer(.43, .6, Math.PI / 2),
        "chord" => new ChordChamfer(.65, 2),
        _ => throw new ArgumentOutOfRangeException(nameof(mode)),
    };

    private static async Task AssertJet((Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) actual, double[] row, int i)
    {
        await Assert.That(actual.Point.OffsetFrom(new(row[i + 2], row[i + 3], row[i + 4])).Length).IsLessThan(1e-10);
        await Assert.That(actual.DerivativeU.Subtract(new(row[i + 5], row[i + 6], row[i + 7])).Length).IsLessThan(1e-9);
        await Assert.That(actual.DerivativeV.Subtract(new(row[i + 8], row[i + 9], row[i + 10])).Length).IsLessThan(1e-9);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("high_order_rounds", "TEDTOOLKIT_HIGH_ORDER_ROUNDS_SOLIDCORE_REFERENCE");
}
