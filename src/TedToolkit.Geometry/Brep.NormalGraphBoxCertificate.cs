// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Diagnostics.CodeAnalysis;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static bool TryRepresentNormalBoxBottom(BSplineSurface target, BSplineSurface top, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out BSplineSurface? bottom)
    {
        bottom = null;
        if (top.DegreeU != 3 || top.DegreeV != 3 || !top.Weights.IsEmpty ||
            !IsContinuousUnitCubic(top.KnotsU) || !IsContinuousUnitCubic(top.KnotsV) ||
            target.DegreeU != 2 || target.DegreeV != 2 || !target.Weights.IsEmpty || target.ControlPoints.Length != 9)
            return false;

        var points = new Point3d[top.ControlPoints.Length];
        var uBasis = ReadQuadraticBasisInCubicKnots(top.KnotsU);
        var vBasis = ReadQuadraticBasisInCubicKnots(top.KnotsV);
        for (var u = 0; u < uBasis.Length; u++)
        {
            token.ThrowIfCancellationRequested();
            for (var v = 0; v < vBasis.Length; v++)
            {
                var expected = default(RoundedVector3d);
                for (var i = 0; i < 3; i++)
                for (var j = 0; j < 3; j++)
                    expected += new RoundedVector3d(target.ControlPoints[i * 3 + j]) *
                        uBasis[u][i].TightMultiply(vBasis[v][j]);
                // The error of each rounded polar coefficient bounds the whole polynomial surface
                // because the cubic tensor basis is nonnegative and sums to one.
                var rounded = new Point3d(Midpoint(expected.X), Midpoint(expected.Y), Midpoint(expected.Z));
                if (!rounded.IsFinite || !((expected - new RoundedVector3d(rounded)).ScaledLength().High <= tolerance))
                    return false;
                points[u * vBasis.Length + v] = rounded;
            }
        }
        bottom = new(3, 3, points, top.KnotsU, top.KnotsV);
        return true;

        static double Midpoint(Interval interval) => interval.Low * .5 + interval.High * .5;
    }

    private static bool IsContinuousUnitCubic(ReadOnlySpan<double> knots)
    {
        if (knots.Length < 8 || knots[0] != 0 || knots[3] != 0 || knots[^4] != 1 || knots[^1] != 1 ||
            knots[4] <= 0 || knots[^5] >= 1)
            return false;
        for (var i = 4; i + 3 < knots.Length - 4; i++)
            if (knots[i] == knots[i + 3])
                return false;
        return true;
    }

    private static Interval[][] ReadQuadraticBasisInCubicKnots(ReadOnlySpan<double> knots)
    {
        var basis = new Interval[knots.Length - 4][];
        for (var i = 0; i < basis.Length; i++)
        {
            var row = new Interval[3];
            // The degree-elevated blossom is the average over the three pairs of cubic arguments.
            for (var a = 1; a <= 2; a++)
            for (var b = a + 1; b <= 3; b++)
            {
                Interval x = knots[i + a];
                Interval y = knots[i + b];
                var xBar = ((Interval)1).TightSubtract(x);
                var yBar = ((Interval)1).TightSubtract(y);
                row[0] = row[0].TightAdd(xBar.TightMultiply(yBar));
                row[1] = row[1].TightAdd(x.TightMultiply(yBar).TightAdd(xBar.TightMultiply(y)));
                row[2] = row[2].TightAdd(x.TightMultiply(y));
            }
            for (var j = 0; j < row.Length; j++)
                row[j] = row[j].TightDivide(3);
            basis[i] = row;
        }
        return basis;
    }

    private static bool ProveNormalBoxInterpolation(BSplineSurface lower, BSplineSurface upper, Bounds3d source,
        CancellationToken token)
    {
        var (lo, hi) = (source.Min, source.Max);
        var width = ((Interval)hi.X).TightSubtract(lo.X);
        var depth = ((Interval)hi.Y).TightSubtract(lo.Y);
        var height = ((Interval)hi.Z).TightSubtract(lo.Z);
        if (!(width.Low > 0 && depth.Low > 0 && height.Low > 0))
            return false;

        var difference = new Point3d[lower.ControlPoints.Length];
        var dx = default(Interval);
        var dy = default(Interval);
        var dz = default(Interval);
        for (var i = 0; i < difference.Length; i++)
        {
            var a = upper.ControlPoints[i];
            var b = lower.ControlPoints[i];
            var rounded = a.OffsetFrom(b);
            if (!rounded.IsFinite)
                return false;
            difference[i] = new(rounded.X, rounded.Y, rounded.Z);
            dx = dx.Hull(((Interval)a.X).TightSubtract(b.X).TightSubtract(rounded.X));
            dy = dy.Hull(((Interval)a.Y).TightSubtract(b.Y).TightSubtract(rounded.Y));
            dz = dz.Hull(((Interval)a.Z).TightSubtract(b.Z).TightSubtract(rounded.Z));
        }
        var ruling = new BSplineSurface(3, 3, difference, lower.KnotsU, lower.KnotsV);
        var differenceError = new RoundedVector3d(dx, dy, dz);
        var unit = new Interval(0, 1);
        var remaining = 131072;
        return ProveCell(unit, unit, 0);

        bool ProveCell(Interval u, Interval v, int level)
        {
            token.ThrowIfCancellationRequested();
            if (--remaining < 0)
                return false;
            if (SurfaceCertification.TryReadGapSurfaceJet(ruling, u, v, 0, out var ruled, useDifferenceNets: true) &&
                SurfaceCertification.TryReadGapSurfaceJet(lower, u, v, 1, out var b, useDifferenceNets: true) &&
                SurfaceCertification.TryReadGapSurfaceJet(upper, u, v, 1, out var t, useDifferenceNets: true))
            {
                var h = (ruled.Position + differenceError) / height;
                if (ProvesPositiveSymmetricPart(b.U / width, b.V / depth, h) &&
                    ProvesPositiveSymmetricPart(t.U / width, t.V / depth, h))
                    return true;
            }
            if (level == 24)
                return false;
            if ((level & 1) == 0)
            {
                var mid = (u.Low + u.High) * .5;
                return ProveCell(new(u.Low, mid), v, level + 1) && ProveCell(new(mid, u.High), v, level + 1);
            }
            var middle = (v.Low + v.High) * .5;
            return ProveCell(u, new(v.Low, middle), level + 1) && ProveCell(u, new(middle, v.High), level + 1);
        }

        static bool ProvesPositiveSymmetricPart(RoundedVector3d x, RoundedVector3d y, RoundedVector3d z)
        {
            // The Jacobian is affine through the layer. A positive symmetric part at both
            // end heights therefore holds throughout. Integrating along any line segment
            // in the stock gives strict monotonicity and excludes coincident images.
            var xy = x.Y.TightAdd(y.X).TightMultiply(.5).Magnitude;
            var xz = x.Z.TightAdd(z.X).TightMultiply(.5).Magnitude;
            var yz = y.Z.TightAdd(z.Y).TightMultiply(.5).Magnitude;
            return x.X.Low > ((Interval)xy).TightAdd(xz).High &&
                y.Y.Low > ((Interval)xy).TightAdd(yz).High &&
                z.Z.Low > ((Interval)xz).TightAdd(yz).High;
        }
    }
}
