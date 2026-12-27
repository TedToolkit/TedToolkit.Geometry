// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the loft in surface/extend/tests.rs::curvature_s_bound_does_not_grow_with_the_rows_across_the_side
// through the sheet feature and exercises the homogeneous projection in surface/extend.rs::mirror.

namespace TedToolkit.Geometry.Tests;

internal sealed class CurvatureReachSheetParityTests
{
    private static readonly double[] Cubic = [0, 0, 0, 0, 1, 1, 1, 1];
    private const SurfaceBoundarySides Right = SurfaceBoundarySides.MaximumU;

    [Test]
    [Arguments(1d)]
    [Arguments(5d)]
    [Arguments(10d)]
    [Arguments(22d)]
    [Arguments(40d)]
    public async Task Should_carry_every_reachable_ten_row_distance_through_the_sheet_feature(double distance)
    {
        var points = new Point3d[40];
        var v = new double[12];
        for (var j = 0; j < 10; j++)
        {
            var z = 120d * j / 9;
            points[j] = new(0, 0, z);
            points[10 + j] = new(30, 8, z);
            points[20 + j] = new(60, -4, z);
            points[30 + j] = new(100, 2.4, z);
            v[j + 1] = j / 9d;
        }
        v[^1] = 1;
        var source = new BSplineSurface(3, 1, points, Cubic, v);
        await Assert.That(source.IsExtensionDistanceUniform(Right)).IsTrue();
        var sheet = BrepPrimitives.CreateSurfaceSheet(source);
        var proposal = sheet.ExtendSheetFeature(new(1), distance, SheetExtensionMode.Curvature);
        await Assert.That(proposal.MiddleOnly).IsNull();
        var grown = await CheckSheet(proposal.Result);
        await Assert.That(grown.ControlPoints[..40].SequenceEqual(points)).IsTrue();
        var h = grown.DomainU.End - 1;
        await Assert.That(h > 0 && h < 1).IsTrue();

        // P3-P2=(40,6.4) and P3-2P2+P1=(10,18.4). At a step h the
        // new second pole is P3 + 2h(P3-P2) + h²(P3-2P2+P1) in every row.
        for (var row = 0; row < 10; row++)
        {
            var q = grown.ControlPoints[50 + row];
            await Assert.That(q.X).IsEqualTo(100 + h * (80 + 10 * h)).Within(1e-10);
            await Assert.That(q.Y).IsEqualTo(2.4 + h * (12.8 + 18.4 * h)).Within(1e-10);
            await Assert.That(q.Z).IsEqualTo(120d * row / 9).Within(1e-10);
        }
        var length = grown.GetLengthAcrossSide(Right, source.ActiveSurfaceBounds, 5e-10);
        var allowance = Math.Max(1e-9 * distance, length.Truncation + length.Rounding);
        await Assert.That(length.Converged).IsTrue();
        await Assert.That(length.Lower).IsGreaterThanOrEqualTo(distance - allowance);
        await Assert.That(length.Upper).IsLessThanOrEqualTo(distance + allowance);
    }

    [Test]
    [Arguments(0, 2d)]
    [Arguments(-256, 2d)]
    [Arguments(-275, -2d)]
    public async Task Should_reflect_a_rational_sheet_by_the_resolved_leg_until_its_square_vanishes(
        int exponent, double tipY)
    {
        // Each row has constant weight. The homogeneous terminal direction
        // is (w²,0,0), so its square is 2^-1024 on the first row at -256.
        // The tip multiplier is -6 even though the reciprocal of w⁴ overflows.
        // At -275 both rows instead use the pin's point reflection.
        var w = Math.ScaleB(1d, exponent);
        var source = new BSplineSurface(3, 1,
            [new(-3, 2, 0), new(-3, -1, 1), new(-2, 0, 0), new(-2, 0, 1),
             new(-1, 0, 0), new(-1, 0, 1), new(0, 0, 0), new(0, 0, 1)],
            Cubic, [0, 0, 1, 1], [w, 2 * w, w, 2 * w, w, 2 * w, w, 2 * w]);

        // At v=.5 the spatial coefficients mix 1:2. The two cubics in Y
        // cancel in either branch and the midpoint advances by exactly 3.
        var certificate = source.ExtendBoundaryByCertifiedDistance(3, Right, CertifiedSurfaceContinuation.Curvature);
        await Assert.That(certificate.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        var error = certificate.MaximumConstructionError ?? throw new InvalidOperationException();
        await Assert.That(double.IsFinite(error) && error >= 0 && error <= 3e-6).IsTrue();
        var sheet = BrepPrimitives.CreateSurfaceSheet(source);
        var proposal = sheet.ExtendSheetFeature(new(1), 3, SheetExtensionMode.Curvature, SheetExtensionMeasure.AtMiddle);
        var grown = await CheckSheet(proposal.Result);
        await Assert.That(grown.DomainU.End).IsEqualTo(2d).Within(1e-10);
        await Assert.That(grown.Weights[..8].SequenceEqual(source.Weights)).IsTrue();
        var last = grown.DomainU.End;
        var end = grown.Evaluate(last, 0);
        await Assert.That(end.X).IsEqualTo(3d).Within(1e-10);
        await Assert.That(end.Y).IsEqualTo(tipY).Within(1e-10);
        await Assert.That(grown.Evaluate(last, 1).Y).IsEqualTo(-.5 * tipY).Within(1e-10);
        var middle = grown.Evaluate(last, .5);
        await Assert.That(middle.X).IsEqualTo(3d).Within(1e-10);
        await Assert.That(middle.Y).IsEqualTo(0d).Within(1e-10);
        await Assert.That(middle.Z).IsEqualTo(2d / 3).Within(1e-10);
        var before = grown.EvaluateJet(1, 0, SplineKnotSide.Left);
        var after = grown.EvaluateJet(1, 0, SplineKnotSide.Right);
        await Assert.That(after.DerivativeU.Subtract(before.DerivativeU).Length).IsLessThan(1e-10);
        await Assert.That(after.DerivativeUU.Subtract(before.DerivativeUU).Length).IsLessThan(1e-10);
    }

    private static async Task<BSplineSurface> CheckSheet(BrepSheetExtension result)
    {
        await Assert.That(result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        var body = result.Body ?? throw new InvalidOperationException("Expected a continued sheet.");
        await Assert.That(body.IsOrientedSheet).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo(1);
        await Assert.That(body.CheckTopology().Length).IsEqualTo(0);
        return body.GetFace(new(0)).NurbsForm;
    }
}
