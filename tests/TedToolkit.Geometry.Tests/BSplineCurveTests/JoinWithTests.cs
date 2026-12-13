// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed class JoinWithTests
{
    /// <summary>Verifies that a join refused at the selected endpoints reports the measured gap and supplied tolerance.</summary>
    [Test]
    public async Task Should_report_ends_apart_when_selected_endpoint_gap_exceeds_tolerance()
    {
        // Ports join_with_gap_too_large in the pinned SolidCore nurbs/b_spline_curve/p3.rs.
        // The fixture and expected numbers come from that source test.
        var (curve, other) = CreateSeparatedCurves();

        var joined = curve.JoinWith(other, CurveEnd.End, CurveEnd.Start, out var refusal, .01);

        await Assert.That(joined is null).IsTrue();
        await Assert.That(refusal.HasValue).IsTrue();
        var gap = refusal.GetValueOrDefault();
        await Assert.That(Math.Abs(gap.Distance - 5)).IsLessThanOrEqualTo(1e-12);
        await Assert.That(gap.Tolerance).IsEqualTo(.01);
        await Assert.That(curve.JoinWith(other, CurveEnd.End, CurveEnd.Start, .01) is null).IsTrue();
    }

    /// <summary>Verifies that a downstream chain refusal produces no endpoint diagnostic after accepting the selected gap.</summary>
    [Test]
    public async Task Should_leave_refusal_empty_when_only_chain_gap_check_refuses_join()
    {
        var (curve, other) = CreateSeparatedCurves();

        var joined = curve.JoinWith(other, CurveEnd.End, CurveEnd.Start, out var refusal, 5);

        await Assert.That(joined is null).IsTrue();
        await Assert.That(refusal.HasValue).IsFalse();
    }

    private static (BSplineCurve Curve, BSplineCurve Other) CreateSeparatedCurves()
    {
        var curve = BSplineCurve.FromControlNet(2,
            [new(0, 0, 0), new(1, 2, 0), new(3, 2, 0), new(4, 0, 0)], [0, 0, 0, .5, 1, 1, 1]);
        var other = BSplineCurve.FromControlNet(1, [new(9, 0, 0), new(10, 0, 0)], [0, 0, 1, 1]);
        return (curve, other);
    }
}
