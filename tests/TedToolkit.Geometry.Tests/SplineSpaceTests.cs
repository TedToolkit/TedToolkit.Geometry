namespace TedToolkit.Geometry.Tests;

internal sealed class SplineSpaceTests
{
    [Test]
    public async Task Should_match_the_clamped_and_sided_basis_rows()
    {
        var native = await ReadNative();
        var space = CreateSpace();
        var controls = Enumerable.Range(0, space.ControlCount).Select(i => Raw(i - 2)).ToArray();
        foreach (var (key, t, order, side) in new[]
                 {
                     ("below", -.2, 0, SplineKnotSide.Left), ("start", 0, 2, SplineKnotSide.Right),
                     ("knot-left", .4, 2, SplineKnotSide.Left), ("knot-right", .4, 2, SplineKnotSide.Right),
                     ("middle", .59, 1, SplineKnotSide.Right), ("above", 2, 1, SplineKnotSide.Right),
                     ("above-degree", .8, int.MaxValue, SplineKnotSide.Right),
                 })
        {
            var expected = native[$"basis-{key}"];
            var row = new double[space.Degree + 2];
            row[^1] = 53;
            var first = space.EvaluateBasis(t, order, row, side);
            await Assert.That(first).IsEqualTo((int)expected[0]).Because(key);
            await Assert.That(row[^1]).IsEqualTo(53);
            await Match(row[..^1], expected[1..], key);
            await Assert.That(row[..^1].Sum()).IsEqualTo(order == 0 ? 1 : 0).Within(1e-12).Because(key);
            var raw = space.Evaluate(controls, t, order);
            await Match(Flatten([raw]), native[$"eval-{key}"], key);
            var scalar = space.Evaluate(controls.Select(p => p.Numerator.X).ToArray(), t, order);
            await Assert.That(scalar).IsEqualTo(raw.Numerator.X).Within(1e-12).Because(key);
        }
    }

    [Test]
    public async Task Should_embed_refined_and_elevated_raw_controls_exactly()
    {
        var native = await ReadNative();
        var space = CreateSpace();
        var refined = space.Refine([.15, .8, .95, .15, -1, 1, double.NaN]);
        await Match(refined.Knots.ToArray(), native["refined"], "refined knots");
        var controls = Enumerable.Range(0, space.ControlCount).Select(i => Raw(i - 2)).ToArray();
        var polynomial = SplineSpace.Polynomial(2, -1, 1);
        var contained = SplineSpace.WithBreaks(5, [-1, -.2, .45, 1]);
        await CheckEmbedding(space, refined, controls, native["embedded"]);
        var repeated = new SplineSpace(3, [0, 0, 0, 0, .4, .4, .4, .7, .8, 1, 1, 1, 1]);
        await CheckEmbedding(space, repeated, controls, native["repeated-insertion"]);
        await CheckEmbedding(polynomial, contained, [Raw(1), Raw(-2), Raw(3)], native["elevated"]);

        var linear = SplineSpace.Polynomial(1, 0, 1);
        var nearEnd = SplineSpace.WithBreaks(1, [0, Math.BitDecrement(1), 1]);
        var smallCoefficient = linear.Embed([new(new(-2e16, 0, 0), 1e16), default], nearEnd);
        await Match(Flatten(smallCoefficient), native["near-end"], "near-end coefficient");
        await Assert.That(smallCoefficient[1].Weight).IsGreaterThan(1);

        var zero = new HomogeneousPoint3d[space.ControlCount];
        await Assert.That(space.Embed(zero, refined).All(p => p == default)).IsTrue();
    }

    [Test]
    public async Task Should_solve_confluent_conditions_and_reuse_the_factorization()
    {
        var native = await ReadNative();
        SplineInterpolationCondition[] conditions = [new(3, 1), new(1), new(3), new(1, 1)];
        var fit = SplineInterpolant.Lowest(conditions, 1, 3);
        HomogeneousPoint3d[] data = [Raw(-.5), Raw(2), Raw(5), Raw(1.5)];
        await Assert.That(fit.Conditions.SequenceEqual(conditions)).IsTrue();
        var controls = fit.Fit(data);
        await Match(Flatten(controls), native["hermite"], "Hermite controls");
        await Match(Flatten(fit.Fit(data.Select(p => new HomogeneousPoint3d(p.Numerator.Scale(-3), -3 * p.Weight)).ToArray())),
            native["hermite-reuse"], "reused factorization");
        await Match(fit.Fit(data.Select(p => p.Numerator.X).ToArray()), [2, 3, 16d / 3, 5], "independent Bézier controls");
        for (var i = 0; i < conditions.Length; i++)
            await Match(Flatten([fit.Space.Evaluate(controls, conditions[i].Parameter, conditions[i].DerivativeOrder)]),
                Flatten([data[i]]), "interpolation condition");

        var averaged = SplineInterpolant.Lowest([new(.65, 1), new(0), new(1), new(.65), new(.3), new(0, 1)], 0, 1);
        await Match(averaged.Space.Knots.ToArray(), native["averaged-knots"], "averaged knots");
        var averagedControl = averaged.Fit([Raw(1), Raw(2), Raw(3), Raw(4), Raw(-2), Raw(.4)]);
        await Match(Flatten(averagedControl), native["averaged-fit"], "averaged fit");
        var lone = SplineInterpolant.Lowest([new(.6)], 0, 1);
        await Match(Flatten(lone.Fit([Raw(4), default])), native["lone"], "constant single condition");
    }

    [Test]
    public async Task Should_fit_and_evaluate_a_rectangular_tensor_net_and_mixed_partials()
    {
        var native = await ReadNative();
        double[] breaksU = [-1, -.2, 1.3], breaksV = [0, .4, .7, 1];
        var u = SplineInterpolant.Complete(SplineSpace.WithBreaks(3, breaksU), breaksU);
        var v = SplineInterpolant.Complete(SplineSpace.WithBreaks(3, breaksV), breaksV);
        var data = new HomogeneousPoint3d[u.Space.ControlCount * v.Space.ControlCount];
        for (var i = 0; i < u.Space.ControlCount; i++)
        for (var j = 0; j < v.Space.ControlCount; j++)
            data[i * v.Space.ControlCount + j] = TensorData(u.Conditions[i], v.Conditions[j]);
        var net = SplineInterpolant.FitTensor(u, v, data);
        await Match(Flatten(net), native["tensor-net"], "tensor controls");
        var cases = new[] { (-.5, .1, 0, 0), (.9, .4, 1, 2), (0d, 1d, 2, 1) };
        for (var i = 0; i < cases.Length; i++)
        {
            var (s, t, ds, dt) = cases[i];
            var value = SplineSpace.EvaluateTensor(u.Space, v.Space, net, s, t, ds, dt);
            await Match(Flatten([value]), native[$"tensor-{i}"], "native mixed partial");
            await Match(Flatten([value]), Flatten([TensorData(new(s, ds), new(t, dt))]), "analytic mixed partial");
        }
    }

    [Test]
    public async Task Should_match_native_refusals_and_enforce_immutable_input_ownership()
    {
        var native = await ReadNative();
        await Assert.That(native["space-refusals"].All(x => x == 1)).IsTrue();
        await Assert.That(native["fit-refusals"].All(x => x == 1)).IsTrue();
        var basic = SplineSpace.Polynomial(1, 0, 1);
        var space = CreateSpace();
        var controls = new HomogeneousPoint3d[space.ControlCount];
        await Assert.That(() => SplineSpace.Polynomial(17, 0, 1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SplineSpace.WithBreaks(1, new double[SplineSpace.MaximumControlCount + 1])).Throws<ArgumentException>();
        await Assert.That(() => new SplineSpace(3, [0, 0, 0, 0, double.NaN, 1, 1, 1, 1])).Throws<ArgumentException>();
        await Assert.That(() => space.Embed(controls, SplineSpace.WithBreaks(3, [0, .4, .8, 1]))).Throws<ArgumentException>();
        await Assert.That(() => space.Embed(controls, SplineSpace.WithBreaks(4, [0, .4, .8, 1]))).Throws<NotSupportedException>();
        await Assert.That(() => basic.Embed([default], basic)).Throws<ArgumentException>();
        await Assert.That(() => SplineInterpolant.Lowest([new(.5), new(.5)], 0, 1)).Throws<ArithmeticException>();
        await Assert.That(() => SplineInterpolant.Lowest([new(-.5), new(1)], 0, 1)).Throws<ArgumentException>();
        var fit = SplineInterpolant.Lowest([new(0), new(1)], 0, 1);
        await Assert.That(() => fit.Fit([0d])).Throws<ArgumentException>();
        await Assert.That(() => fit.Fit([double.PositiveInfinity, 1d])).Throws<ArithmeticException>();

        double[] knots = [0, 0, 1, 1];
        var copied = new SplineSpace(1, knots);
        SplineInterpolationCondition[] conditions = [new(0), new(1)];
        var snapshot = new SplineInterpolant(copied, conditions);
        knots[0] = -1;
        conditions[1] = new(.9);
        await Assert.That(copied.Domain).IsEqualTo((0d, 1d));
        await Assert.That(snapshot.Conditions[1].Parameter).IsEqualTo(1);
        await Match(snapshot.Fit([1d, 3d]), [1d, 3d], "copied input");
    }

    private static SplineSpace CreateSpace() => new(3, [0, 0, 0, 0, .4, .4, .8, 1, 1, 1, 1]);

    private static async Task CheckEmbedding(SplineSpace source, SplineSpace target, HomogeneousPoint3d[] controls, double[] expected)
    {
        var output = source.Embed(controls, target);
        await Match(Flatten(output), expected, "embedded controls");
        for (var i = 0; i <= 10; i++)
        {
            var (start, end) = source.Domain;
            var t = start + (end - start) * (i / 10d);
            await Match(Flatten([target.Evaluate(output, t, 1)]), Flatten([source.Evaluate(controls, t, 1)]), "preserved derivative");
        }
    }

    private static HomogeneousPoint3d Raw(double value) => new(new(value, 2 * value, -value), value - 1);

    private static HomogeneousPoint3d TensorData(SplineInterpolationCondition u, SplineInterpolationCondition v)
    {
        var (s, t) = (u.Parameter, v.Parameter);
        var a = u.DerivativeOrder switch { 0 => s * s * s - 2 * s, 1 => 3 * s * s - 2, _ => 6 * s };
        var b = v.DerivativeOrder switch { 0 => 1 + t * t, 1 => 2 * t, _ => 2 };
        var value = a * b;
        return new(new(value, 2 * value, -value), u.DerivativeOrder + v.DerivativeOrder == 0 ? 1 : 0);
    }

    internal static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("spline_spaces", "TEDTOOLKIT_SPLINE_SPACES_REFERENCE");

    private static double[] Flatten(IEnumerable<HomogeneousPoint3d> points) =>
        points.SelectMany(static p => new[] { p.Numerator.X, p.Numerator.Y, p.Numerator.Z, p.Weight }).ToArray();

    internal static async Task Match(double[] actual, double[] expected, string key)
    {
        await Assert.That(actual.Length).IsEqualTo(expected.Length).Because(key);
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-10 * Math.Max(1, Math.Abs(expected[i]))).Because($"{key} at {i}");
    }
}
