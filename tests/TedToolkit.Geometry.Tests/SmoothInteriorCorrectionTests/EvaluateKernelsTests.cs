// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests.SmoothInteriorCorrectionTests;

internal sealed class EvaluateKernelsTests
{
    /// <summary>Checks the sided jump and the factored kernels against the pinned endpoint Hermite polynomials.</summary>
    [Test]
    public async Task Should_match_the_sided_compact_correction_jets()
    {
        const double width = .25;
        var (before, nextBefore) = SmoothInteriorCorrection.EvaluateKernels(0, width, SplineKnotSide.Left);
        var (after, nextAfter) = SmoothInteriorCorrection.EvaluateKernels(0, width, SplineKnotSide.Right);
        await Assert.That(before.Value).IsEqualTo(after.Value);
        await Assert.That(after.FirstDerivative - before.FirstDerivative).IsEqualTo(1);
        await Assert.That(before.SecondDerivative).IsEqualTo(after.SecondDerivative);
        await Assert.That(nextBefore.FirstDerivative).IsEqualTo(-3 * width / 32);
        await Assert.That(nextAfter.FirstDerivative).IsEqualTo(nextBefore.FirstDerivative);
        await Assert.That(nextAfter.SecondDerivative - nextBefore.SecondDerivative).IsEqualTo(1);

        var error = 0d;
        for (var i = -16; i <= 16; i++)
        {
            var u = i / 16d;
            var d = width * u;
            var u2 = u * u;
            var u3 = u2 * u;
            var u4 = u2 * u2;
            var u5 = u4 * u;
            var step = u < 0 ? 0 : 1;
            var positive = Math.Max(0, d);
            var h = 3d / 16 + u / 2 + 3 * u2 / 8 - u4 / 16;
            var h2 = 3 * u / 32 + u2 / 4 + 3 * u3 / 16 - u5 / 32;
            var (g, g2) = SmoothInteriorCorrection.EvaluateKernels(d, width);
            error = Math.Max(error, Math.Abs(g.Value - (positive - width * h)));
            error = Math.Max(error, Math.Abs(g.FirstDerivative - (step - (.5 + .75 * u - .25 * u3))));
            error = Math.Max(error, Math.Abs(g.SecondDerivative + (.75 - .75 * u2) / width));
            error = Math.Max(error, Math.Abs(g2.Value - (positive * positive / 2 - width * width * h2)));
            error = Math.Max(error, Math.Abs(g2.FirstDerivative - (positive - width * (3d / 32 + u / 2 + 9 * u2 / 16 - 5 * u4 / 32))));
            error = Math.Max(error, Math.Abs(g2.SecondDerivative - (step - (.5 + 9 * u / 8 - 5 * u3 / 8))));
        }
        await Assert.That(error).IsLessThan(1e-15);
        await Assert.That(SmoothInteriorCorrection.EvaluateKernels(-width, width)).IsEqualTo(default);
        await Assert.That(SmoothInteriorCorrection.EvaluateKernels(width, width)).IsEqualTo(default);
        await Assert.That(SmoothInteriorCorrection.EvaluateKernels(2 * width, width)).IsEqualTo(default);
    }

    /// <summary>Checks that the compact station calculation preserves available floating-point range.</summary>
    [Test]
    public async Task Should_report_unrepresentable_jets_and_keep_representable_large_widths()
    {
        foreach (var width in new[] { 0d, -1d, double.PositiveInfinity, double.NaN })
            await Assert.That(() => SmoothInteriorCorrection.EvaluateKernels(0, width)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SmoothInteriorCorrection.EvaluateKernels(double.NaN, 1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SmoothInteriorCorrection.EvaluateKernels(0, Math.ScaleB(1, -1026))).Throws<ArithmeticException>();

        const double large = double.MaxValue / 2;
        var (g, g2) = SmoothInteriorCorrection.EvaluateKernels(0, large);
        await Assert.That(g.Value).IsEqualTo(-large * (3d / 16));
        await Assert.That(g.SecondDerivative).IsEqualTo(-.75 / large);
        await Assert.That(g.SecondDerivative).IsLessThan(0);
        await Assert.That(g2.FirstDerivative).IsEqualTo(-large * (3d / 32));
    }
}
