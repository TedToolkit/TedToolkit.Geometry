// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Completes the SSI clip matrix in ssi/src/patch.rs::restriction_preserves_trim_degree_limit_on_both_axes
// and follows the original rational corner through solver_pieces and its two child splits.

namespace TedToolkit.Geometry.Tests;

internal sealed class RestrictedPatchRoundingTests
{
    [Test]
    [Arguments(17, false)]
    [Arguments(17, true)]
    [Arguments(18, false)]
    [Arguments(18, true)]
    public async Task Should_apply_the_degree_gate_only_after_clipping_to_the_working_rectangle(int degree, bool swap)
    {
        var knots = new double[2 * (degree + 1)];
        Array.Fill(knots, 1, degree + 1, degree + 1);
        var points = new Point3d[2 * (degree + 1)];
        for (var i = 0; i <= degree; i++)
        {
            points[2 * i] = new((double)i / degree, 0, 0);
            points[2 * i + 1] = new((double)i / degree, 1, 0);
        }
        var net = new BSplineSurface(degree, 1, points, knots, [0, 0, 1, 1]);
        if (swap)
            net = net.SwapUV();

        var full = SurfaceIntersections.PrepareSplineIntersectionPatch(net, new(0, 0, 1, 1));
        await Assert.That(full.Pieces.Length).IsEqualTo(1);
        var snapped = SurfaceIntersections.PrepareSplineIntersectionPatch(net, new(1e-12, 1e-12, 1 - 1e-12, 1 - 1e-12));
        await Assert.That(snapped.Surface.ActiveSurfaceBounds).IsEqualTo(new Bounds2d(0, 0, 1, 1));

        foreach (var chart in new[] { new Bounds2d(.25, 0, .75, 1), new Bounds2d(0, .25, 1, .75) })
        {
            if (degree == 18)
            {
                await Assert.That(() => SurfaceIntersections.PrepareSplineIntersectionPatch(net, chart))
                    .Throws<ArithmeticException>();
                continue;
            }

            var applied = SurfaceIntersections.PrepareSplineIntersectionPatch(net, chart);
            await Assert.That(applied.Surface.ActiveSurfaceBounds).IsEqualTo(chart);
            await Assert.That(applied.Pieces.Length).IsEqualTo(1);
            var cell = applied.Pieces.Span[0];
            await Assert.That(cell.Surface.ActiveSurfaceBounds).IsEqualTo(chart);
            var corner = cell.ControlProof!.ReadWorldControl(0);
            var x = swap ? chart.Min.Y : chart.Min.X;
            var y = swap ? chart.Min.X : chart.Min.Y;
            await Assert.That(corner.X.Low).IsLessThanOrEqualTo(x);
            await Assert.That(corner.X.High).IsGreaterThanOrEqualTo(x);
            await Assert.That(corner.Y.Low).IsLessThanOrEqualTo(y);
            await Assert.That(corner.Y.High).IsGreaterThanOrEqualTo(y);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_carry_the_nonrepresentable_weighted_corner_through_a_full_break_and_both_axis_splits(bool swap)
    {
        // At the full break .5 the first span ends at X = -2. The second span
        // starts at 1 and has Cartesian X = (1 + 6t)/(1 + 2t), t = (u - .5)/.5.
        HomogeneousPoint3d[] poles =
        [
            new(new(-3, 0, 0), 1), new(new(-3, 1, 0), 1),
            new(new(-2, 0, 0), 1), new(new(-2, 1, 0), 1),
            new(new(1, 0, 0), 1), new(new(1, 1, 0), 1),
            new(new(7, 0, 0), 3), new(new(7, 3, 0), 3),
        ];
        var source = new HomogeneousBSplineSurface(1, 1, poles, [0, 0, .5, .5, 1, 1], [0, 0, 1, 1]);
        if (swap)
            source = source.SwapUV();
        var chart = swap ? new Bounds2d(.125, .55, .875, .875) : new Bounds2d(.55, .125, .875, .875);
        var prepared = SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(source, chart);
        await Assert.That(prepared.Pieces.Length).IsEqualTo(1);
        var cell = prepared.Pieces.Span[0];
        var along = swap ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;
        var other = swap ? SurfaceParameterAxis.U : SurfaceParameterAxis.V;
        var first = cell.Split(along).Lower;
        var cornerCell = first.Split(other).Lower;

        // For the exact stored binary64 .55, t = .1000000000000000888...
        // The exact quotient lies strictly between these adjacent doubles.
        var low = Math.BitIncrement(4d / 3);
        var high = Math.BitIncrement(low);
        foreach (var piece in new[] { cell, first, cornerCell })
        {
            var corner = piece.ControlProof!.ReadWorldControl(0);
            await Assert.That(corner.X.Low).IsLessThanOrEqualTo(low);
            await Assert.That(corner.X.High).IsGreaterThanOrEqualTo(high);
            await Assert.That(corner.X.High - corner.X.Low).IsLessThan(1e-11);
            await Assert.That(corner.Y.Low).IsLessThanOrEqualTo(.125);
            await Assert.That(corner.Y.High).IsGreaterThanOrEqualTo(.125);
            await Assert.That(piece.ReadIntersectionHull().Min.X).IsLessThanOrEqualTo(low);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_a_zero_corner_weight_but_keep_the_adjacent_positive_source_rectangle(bool swap)
    {
        // The untouched chart has signed weights. The lower clipped edge
        // has W = 2t - 1, and both axes must be restricted before division.
        HomogeneousPoint3d[] poles =
        [
            new(new(0, 0, 0), -1), new(new(0, -1, 0), -1),
            new(new(1, 0, 0), 1), new(new(1, 1, 0), 1),
        ];
        var source = new HomogeneousBSplineSurface(1, 1, poles, [0, 0, 1, 1], [0, 0, 1, 1]);
        if (swap)
            source = source.SwapUV();
        var singular = swap ? new Bounds2d(.25, .5, .75, 1) : new Bounds2d(.5, .25, 1, .75);
        await Assert.That(() => SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(source, singular))
            .Throws<ArithmeticException>();
        var positive = swap ? new Bounds2d(.25, .75, .75, 1) : new Bounds2d(.75, .25, 1, .75);
        var patch = SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(source, positive);
        await Assert.That(patch.Surface.ActiveSurfaceBounds).IsEqualTo(positive);
        await Assert.That(patch.Pieces.Length).IsEqualTo(1);
        var point = patch.EvaluateIntersectionSource(positive.Min);
        await Assert.That(point).IsEqualTo(new Point3d(1.5, .25, 0));
    }
}
