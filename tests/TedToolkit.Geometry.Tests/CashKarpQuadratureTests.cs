namespace TedToolkit.Geometry.Tests;

internal sealed class CashKarpQuadratureTests
{
    /// <summary>Replays a polynomial whose embedded estimate misses a full step's integration error.</summary>
    [Test]
    public async Task Should_reduce_a_step_when_the_embedded_error_cancels()
    {
        var expected = (await ReadReference())["blind-embedded"];
        var integrator = new OdeIntegrator((t, _, dy) =>
        {
            dy[0] = Math.Pow(t, 5) + expected[0] * Math.Pow(t, 4);
            return true;
        });
        var result = new[] { 123d };
        var legacy = integrator.IntegrateFromZero(result, 0, 1, 1e-6, 1, 0, out var embedded, [1]);
        await Assert.That(legacy).IsEqualTo(OdeIntegrationStatus.Success);
        await Assert.That(result[0]).IsEqualTo(expected[2]).Within(1e-13);
        await Assert.That(embedded).IsEqualTo(new OdeStepCounts((int)expected[3], (int)expected[4]));

        var status = integrator.IntegrateQuadratureFromZero(result, 0, 1, 1e-6, 1, 0, out var refined, [1]);
        await Assert.That(status).IsEqualTo(OdeIntegrationStatus.Success);
        await Assert.That(result[0]).IsEqualTo(expected[5]).Within(1e-10);
        await Assert.That(result[0]).IsEqualTo(expected[1]).Within(1e-6);
        await Assert.That(refined).IsEqualTo(new OdeStepCounts((int)expected[6], (int)expected[7]));
    }

    /// <summary>Checks the oriented scalar integral and the handling of small intervals and failed samples.</summary>
    [Test]
    public async Task Should_match_native_scalar_quadrature_and_failure_behavior()
    {
        var observations = await ReadReference();
        var expected = observations["scalar"];
        await Assert.That(OdeIntegrator.IntegrateScalar(0, 1, 1e-10, Math.Exp)).IsEqualTo(expected[0]).Within(1e-10);
        await Assert.That(OdeIntegrator.IntegrateScalar(1, 0, 1e-10, Math.Exp)).IsEqualTo(expected[1]).Within(1e-10);
        await Assert.That(OdeIntegrator.IntegrateScalar(-5, 5, 1e-10, _ => 2.5)).IsEqualTo(expected[2]).Within(1e-13);

        var failures = observations["short-and-errors"];
        await Assert.That(OdeIntegrator.IntegrateScalar(2, 2 + .5e-12, 0, _ => throw new InvalidOperationException()))
            .IsEqualTo(failures[0]);
        await Assert.That(failures[1]).IsEqualTo(1);
        await Assert.That(() => OdeIntegrator.IntegrateScalar(0, 1, 0, _ => 1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(failures[2]).IsEqualTo(1);
        await Assert.That(() => OdeIntegrator.IntegrateScalar(0, 1, 1e-6, t => t >= .5 ? double.NaN : t))
            .Throws<ArithmeticException>();
        using var cancellation = new CancellationTokenSource();
        cancellation.Cancel();
        await Assert.That(() => OdeIntegrator.IntegrateScalar(0, 1, 1e-6, _ => throw new InvalidOperationException(), cancellation.Token))
            .Throws<OperationCanceledException>();
    }

    /// <summary>Checks the per-step budget for both interval directions and for a partitioned integral.</summary>
    [Test]
    public async Task Should_use_each_steps_share_of_the_integral_as_its_error_scale()
    {
        var observations = await ReadReference();
        var integrator = new OdeIntegrator(Polynomial);
        foreach (var (name, start, end) in new[] { ("rate-forward", 0d, 1d), ("rate-reverse", 1d, 0d) })
        {
            const double tolerance = 1e-8;
            var expected = observations[name];
            var result = new[] { 123d, 456d };
            var status = integrator.IntegrateFromZero(result, start, end,
                new(tolerance, .5, quadrature: true, errorScaleRate: .2), out var steps);
            await Assert.That(status).IsEqualTo(OdeIntegrationStatus.Success);
            await Assert.That(result[0]).IsEqualTo(expected[0]).Within(1e-12);
            await Assert.That(result[1]).IsEqualTo(expected[1]).Within(1e-12);
            await Assert.That(result[0]).IsEqualTo(Math.CopySign(.2, end - start)).Within(tolerance * .4);
            await Assert.That(steps).IsEqualTo(new OdeStepCounts((int)expected[2], (int)expected[3]));
        }

        var exact = Math.Exp(4) - 1;
        var sum = 0d;
        for (var i = 0; i < 8; i++)
            sum += OdeIntegrator.IntegrateScalar(.5 * i, .5 * (i + 1), 5e-10, Math.Exp, 0, exact / 4);
        await Assert.That(sum).IsEqualTo(observations["rate-partitioned"][0]).Within(1e-10);
        await Assert.That(sum).IsEqualTo(exact).Within(exact * 1e-9);
    }

    /// <summary>Checks successful rounding deferral and refusal when the final integral cannot cover it.</summary>
    [Test]
    public async Task Should_only_publish_an_integral_when_its_rounding_uncertainty_fits_the_budget()
    {
        var observations = await ReadReference();
        foreach (var (name, initialStep, rounding) in new[]
        {
            ("rounding-payable", .001, 1e-10),
            ("rounding-refused", 1d, .1),
        })
        {
            var samples = 0;
            var integrator = new OdeIntegrator(Evaluate);
            var result = new[] { 123d };
            var status = integrator.IntegrateFromZero(result, 0, 1,
                new(1e-8, initialStep, quadrature: true, sampleRounding: [rounding]), out var steps);

            var expected = observations[name];
            var accepted = expected[0] == 1;
            await Assert.That(status).IsEqualTo(accepted ? OdeIntegrationStatus.Success : OdeIntegrationStatus.AccuracyUnachievable);
            await Assert.That(result[0]).IsEqualTo(expected[1]).Within(1e-13);
            await Assert.That(samples).IsEqualTo((int)expected[2]);
            if (accepted)
            {
                await Assert.That(result[0]).IsEqualTo(.2).Within(2e-9);
                await Assert.That(steps).IsEqualTo(new OdeStepCounts((int)expected[3], (int)expected[4]));
            }
            else
            {
                await Assert.That(steps).IsEqualTo(new OdeStepCounts(1, 0));
                await Assert.That(result[0]).IsEqualTo(123);
            }

            bool Evaluate(double t, ReadOnlySpan<double> state, Span<double> derivative)
            {
                samples++;
                return Polynomial(t, state, derivative);
            }
        }
    }

    /// <summary>Checks that invalid budget controls leave the destination and evaluator untouched.</summary>
    [Test]
    public async Task Should_refuse_invalid_error_budgets_before_evaluation()
    {
        var observations = await ReadReference();
        var integrator = new OdeIntegrator((_, _, _) => throw new InvalidOperationException());
        var result = new[] { 123d };
        OdeIntegrationStatus[] statuses =
        [
            integrator.IntegrateFromZero(result, 0, 1, new(1e-6, .1, errorScaleRate: -1), out _),
            integrator.IntegrateFromZero(result, 0, 1, new(1e-6, .1, errorScaleRate: double.NaN), out _),
            integrator.IntegrateFromZero(result, 0, 1, new(1e-6, .1, errorScaleRate: double.PositiveInfinity), out _),
            integrator.IntegrateFromZero(result, 0, 1, new(1e-6, .1, sampleRounding: [double.NaN]), out _),
            integrator.IntegrateFromZero(result, 0, 1, new(1e-6, .1, sampleRounding: [-1]), out _),
            integrator.IntegrateFromZero(result, 0, 1, new(1e-6, .1, sampleRounding: [0, 0]), out _),
        ];
        await Assert.That(statuses.Count(status => status == OdeIntegrationStatus.InvalidInput))
            .IsEqualTo((int)observations["invalid-budget-controls"][0]);
        await Assert.That(result[0]).IsEqualTo(123);
    }

    /// <summary>Checks the exact endpoint even when subtracting and adding the span rounds past a knot.</summary>
    [Test]
    public async Task Should_sample_the_exact_final_parameter_without_leaving_the_interval()
    {
        var observations = await ReadReference();
        foreach (var (name, start, end) in new[] { ("last-node-forward", -.1, .3), ("last-node-reverse", .3, -.1) })
        {
            var minimum = double.PositiveInfinity;
            var maximum = double.NegativeInfinity;
            var seenEnd = false;
            var integrator = new OdeIntegrator(Evaluate);
            var result = new[] { 123d };
            var expected = observations[name];
            await Assert.That(integrator.IntegrateQuadratureFromZero(result, start, end, 1e-9, 1, 0, out var steps))
                .IsEqualTo(OdeIntegrationStatus.Success);
            await Assert.That(steps).IsEqualTo(new OdeStepCounts(1, 0));
            await Assert.That(result[0]).IsEqualTo(expected[0]).Within(1e-15);
            await Assert.That(minimum).IsEqualTo(expected[1]);
            await Assert.That(maximum).IsEqualTo(expected[2]);
            await Assert.That(seenEnd && expected[3] == 1).IsTrue();

            bool Evaluate(double t, ReadOnlySpan<double> _, Span<double> derivative)
            {
                minimum = Math.Min(minimum, t);
                maximum = Math.Max(maximum, t);
                seenEnd |= t == end;
                derivative[0] = 1;
                return Math.Min(start, end) <= t && t <= Math.Max(start, end);
            }
        }
    }

    private static bool Polynomial(double t, ReadOnlySpan<double> _, Span<double> derivative)
    {
        derivative[0] = t * t * t * t;
        if (derivative.Length > 1)
            derivative[1] = -2 * derivative[0];
        return true;
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("cash_karp_quadrature", "TEDTOOLKIT_CASH_KARP_QUADRATURE_REFERENCE");
}
