// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the point and curve tests in surface/surface/p1.rs and nurbs/nurbs_srf.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal (bool Point, bool Curve) CheckFaceSupportDegeneracy(Bounds2d bounds, bool natural, double tolerance,
        CancellationToken cancellationToken)
    {
        var pointDomain = bounds.Width + bounds.Height < SurfaceEffectiveZero *
            (1 + Math.Max(Math.Abs(bounds.Min.X), Math.Abs(bounds.Min.Y)));
        var point = natural ? HasPointSizedControlNet(tolerance, cancellationToken) : pointDomain;
        if (pointDomain)
            return (point, false);

        var narrowU = bounds.Width < SurfaceEffectiveZero * (1 + bounds.Width);
        var narrowV = bounds.Height < SurfaceEffectiveZero * (1 + bounds.Height);
        var lineDomain = narrowU != narrowV;
        if (natural && lineDomain)
            return (point, true);

        var start = Sample(0, 0);
        var end = natural ? default : Sample(1, 1);
        var cornerWithMaxV = lineDomain ? default : Sample(0, 1);
        var pointScale = ScaledNumber.From(1).Add(ScaledNumber.From(start.Point.MaximumMagnitude))
            .Add(ScaledNumber.From(end.Point.MaximumMagnitude));
        var pointLimit = GreaterTolerance(tolerance, pointScale.Multiply(ScaledNumber.From(1e-9)));
        var uvScale = ScaledNumber.From(Math.Max(bounds.Width, bounds.Height));
        var curveLimit = GreaterTolerance(tolerance, ScaledNumber.From(1 + Math.Max(start.Point.MaximumMagnitude,
            cornerWithMaxV.Point.MaximumMagnitude)).Multiply(ScaledNumber.From(SurfaceEffectiveZero)));
        var angularZero = ScaledNumber.From(SurfaceEffectiveZero);
        const double angularTolerance = 1e-4 * (Math.PI / 180);
        var pointFits = !natural;
        var smallU = !lineDomain;
        var smallV = !lineDomain;
        var parallel = !lineDomain;
        foreach (var (u, v) in PointDegeneracySamples)
        {
            if (!pointFits && !smallU && !smallV && !parallel)
                break;
            var sample = (u, v) switch
            {
                (0, 0) => start,
                (1, 1) when !natural => end,
                (0, 1) when !lineDomain => cornerWithMaxV,
                _ => Sample(u, v),
            };
            if (pointFits)
                pointFits = IsShorter(PositionOffset(sample.Point, start.Point).Length, pointLimit) &&
                    IsShorter(sample.U.Length.Multiply(uvScale), pointLimit) &&
                    IsShorter(sample.V.Length.Multiply(uvScale), pointLimit);
            CheckCurve(sample.U, sample.V);
        }
        foreach (var (u, v) in CurveDiagonalSamples)
        {
            if (!smallU && !smallV && !parallel)
                break;
            var (_, du, dv) = Sample(u, v);
            CheckCurve(du, dv);
        }
        return (point || pointFits, lineDomain || smallU || smallV || parallel);

        (Point3d Point, ScaledVector3d U, ScaledVector3d V) Sample(double u, double v)
        {
            cancellationToken.ThrowIfCancellationRequested();
            const SplineKnotSide left = SplineKnotSide.Left;
            var location = ReadScaledSurfaceTangents(bounds.U.Evaluate(u), bounds.V.Evaluate(v), left, left, out var du, out var dv);
            return (location, du.Coordinates, dv.Coordinates);
        }

        void CheckCurve(ScaledVector3d du, ScaledVector3d dv)
        {
            var u = du.Length;
            var v = dv.Length;
            smallU = smallU && u.MagnitudeWithin(curveLimit);
            smallV = smallV && v.MagnitudeWithin(curveLimit);
            parallel = parallel && !u.MagnitudeWithin(angularZero) && !v.MagnitudeWithin(angularZero) &&
                TangentsAreParallel(du, dv, u, v, angularTolerance);
        }
    }

    private bool HasPointSizedControlNet(double tolerance, CancellationToken cancellationToken)
    {
        var box = Bounds3d.Empty;
        foreach (var point in ControlPoints)
        {
            cancellationToken.ThrowIfCancellationRequested();
            box = box.Include(point);
        }
        return box.MaximumLength <= Math.Max(tolerance, 1e-9 * (1 + box.MaximumMagnitude));
    }
}
