// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Extends solidcore-kernel/src/nurbs/network.rs::a_failed_spline_space_fit_is_refused_with_its_reason
// to the single-target solves in end_conditions and the crossed boundary residual.

namespace TedToolkit.Geometry.Tests;

internal sealed class NetworkDerivativeFitParityTests
{
    [Test]
    [Arguments(false, 1, false)]
    [Arguments(false, 1, true)]
    [Arguments(true, 3, true)]
    public async Task Should_keep_the_original_family_index_and_kind_of_a_failed_target(bool alongU, int index, bool derivative)
    {
        // Four sites give one cubic span. The first interior diagonal is
        // 3t(1−t)², below the solve floor even though the sites are distinct.
        Point3d[] values = [new(0, 1, 0), new(0, 1, .1), new(0, 1, .2), new(0, 1, .3)];
        var error = (await Assert.That(() => BSplineSurface.FitNetworkSamples(
            values, [0, 2e-11, .5, 1], alongU, index, derivative)).Throws<GordonNetworkException>())!;

        await Assert.That(error.Reason).IsEqualTo(GordonNetworkFailure.FitFailed);
        await Assert.That(error.FitFailure.HasValue).IsTrue();
        await Assert.That(error.FitFailure.GetValueOrDefault()).IsEqualTo(GordonFitFailure.Singular);
        await Assert.That(error.IsCrossTangentFit).IsEqualTo(derivative);
        var section = alongU ? error.UCurveIndex : error.VCurveIndex;
        await Assert.That(section.HasValue).IsTrue();
        await Assert.That(section.GetValueOrDefault()).IsEqualTo(index);
        await Assert.That(alongU ? error.VCurveIndex : error.UCurveIndex).IsNull();
        await Assert.That(error.InnerException is SplineSolveException).IsTrue();
    }

    [Test]
    public async Task Should_pass_invalid_sites_on_to_the_caller()
    {
        await Assert.That(() => BSplineSurface.FitNetworkSamples(
            new Point3d[4], [0, .5, .5, 1], alongU: false, index: 1, crossTangent: true)).Throws<ArgumentException>();
    }
}
