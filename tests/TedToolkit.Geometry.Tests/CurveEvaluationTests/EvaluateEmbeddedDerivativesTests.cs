// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests.CurveEvaluationTests;

internal sealed class EvaluateEmbeddedDerivativesTests
{
    private static readonly Vector3d Sentinel = new(7, 8, 9);

    /// <summary>Lifts the pinned cubic through the identity volume at each requested order and pads above order three.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(64)]
    public async Task Should_lift_the_pinned_clamped_cubic_to_the_requested_order(int order)
    {
        // Pinned curve.crv_in_volume/cubic_eval_d3.
        var spline = new BSplineCurve(3, [default, new(1, 1, 0), new(2, -1, 0), new(3, .5, 1), new(4, 0, 0)],
            [0, 0, 0, 0, .5, 1, 1, 1, 1]);
        var embedded = new CurveInVolume3d(spline, new AffineVolume(Transform3d.Identity));
        double[] native = [1.3679999999999999, .261, .054, 3.48, -2.189999999999999, .54,
            -4.800000000000001, -6.600000000000002, 3.5999999999999996, 24, 138, 12];
        var buffer = Buffer(order);

        var point = CurveEvaluation.EvaluateDerivatives(embedded, .3, buffer, SplineKnotSide.Left);

        await VolumeCompositionFixture.Compare(point, native);
        await CheckDerivatives(buffer, native);
    }

    /// <summary>Uses all mapped derivatives in both input spaces on the retained analytic volume chain.</summary>
    [Test]
    [Arguments("parameters", VolumeInputSpace.Parameters, .35)]
    [Arguments("model", VolumeInputSpace.Model, .75)]
    [Arguments("end", VolumeInputSpace.Model, 1d)]
    public async Task Should_lift_a_Hermite_curve_through_the_retained_volume_chain(string key, VolumeInputSpace space, double t)
    {
        var source = new HermiteCurve3d(new(1.5, .25, .3), new(1.25, -.2, .9), new(2.6, 1.1, 1.2), new(.5, 1.3, .2));
        var curve = new CurveInVolume3d(source, VolumeCompositionFixture.Create(), space);
        var native = (await CurvatureSampleReference.Read())[$"volume-curve-{key}"];
        var buffer = Buffer(6);

        var point = CurveEvaluation.EvaluateDerivatives(curve, t, buffer);

        await VolumeCompositionFixture.Compare(point, native);
        await CheckDerivatives(buffer, native);
    }

    /// <summary>Accepts the finite lower derivatives and preserves caller storage if the requested mapped third derivative overflows.</summary>
    [Test]
    public async Task Should_leave_the_destination_unchanged_when_the_requested_volume_lift_overflows()
    {
        // The Hermite source is x = t³. Its affine image is x = m t³.
        var m = Math.ScaleB(1, 1022);
        var source = new HermiteCurve3d(default, default, new(1, 0, 0), new(3, 0, 0));
        var scale = new Transform3d(default, new(m, 0, 0), new(0, 1, 0), new(0, 0, 1));
        var curve = new CurveInVolume3d(source, new AffineVolume(scale));
        var low = Buffer(2);

        await Assert.That(CurveEvaluation.EvaluateDerivatives(curve, .5, low)).IsEqualTo(new Point3d(m / 8, 0, 0));
        await Assert.That(low[0]).IsEqualTo(new Vector3d(.75 * m, 0, 0));
        await Assert.That(low[1]).IsEqualTo(new Vector3d(3 * m, 0, 0));
        foreach (var order in new[] { 3, 64 })
        {
            var requested = Buffer(order);
            await Assert.That(() => CurveEvaluation.EvaluateDerivatives(curve, .5, requested)).Throws<ArithmeticException>();
            await Assert.That(requested.All(value => value == Sentinel)).IsTrue();
        }
    }

    /// <summary>Keeps the direct point value at a clamped end whose derivative would use a different native span.</summary>
    [Test]
    public async Task Should_refuse_with_unchanged_storage_when_native_derivatives_skip_the_terminal_span()
    {
        var source = new BSplineCurve(1, [new(0, 1, 0), new(1, 1, 0), new(2, 1, 0)], [0, 0, 5e-13, 1, 1]);
        var curve = new CurveInVolume3d(source, new AffineVolume(Transform3d.Identity));
        var buffer = Buffer(1);

        await Assert.That(CurveEvaluation.EvaluateDerivatives(curve, 0, [])).IsEqualTo(new Point3d(0, 1, 0));
        await Assert.That(() => CurveEvaluation.EvaluateDerivatives(curve, 0, buffer)).Throws<NotSupportedException>();
        await Assert.That(buffer[0]).IsEqualTo(Sentinel);
    }

    private static Vector3d[] Buffer(int order) => Enumerable.Repeat(Sentinel, order).ToArray();

    private static async Task CheckDerivatives(Vector3d[] buffer, double[] native)
    {
        for (var i = 0; i < Math.Min(3, buffer.Length); i++)
            await VolumeCompositionFixture.Compare(buffer[i].AsPoint(), native, 3 * (i + 1));
        await Assert.That(buffer.Skip(3).All(value => value == default)).IsTrue();
    }
}
