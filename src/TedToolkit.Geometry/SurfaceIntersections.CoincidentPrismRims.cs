// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the identified seam and directed boundary in solidcore-kernel/src/surface/
// bspline_coincide/exact_verify.rs and solidcore-ssi/src/patches/bspline_coincide.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private static SplineSurfaceIntersection? CoincidentPrismRims(BSplineSurface first, BSplineSurface second,
        Bounds2d domain, double tolerance, CancellationToken cancellationToken)
    {
        // Only a full matching chart can identify the two sides of the seam. The test of
        // every projected vertex against every side below is quadratic in the ring size.
        const int maximumSides = 512;
        if (first.DegreeU != 1 || first.DegreeV != 1 ||
            first.DomainU != (domain.Min.X, domain.Max.X) || first.DomainV != (domain.Min.Y, domain.Max.Y))
            return null;
        var alongU = first.ControlPointCountV == 2;
        var count = alongU ? first.ControlPointCountU : first.ControlPointCountV;
        if ((!alongU && first.ControlPointCountU != 2) || count < 4 || count - 1 > maximumSides ||
            !HaveIdenticalSplineCharts(first, second))
            return null;
        var around = alongU ? first.KnotsU : first.KnotsV;
        var across = alongU ? first.KnotsV : first.KnotsU;
        if (around[0] != around[1] || around[^2] != around[^1] || across[0] != across[1] || across[2] != across[3])
            return null;

        int Index(int i, int side) => alongU ? 2 * i + side : side * count + i;
        Point3d Pole(int i, int side) => first.ControlPoints[Index(i, side)];
        if (Pole(0, 0) != Pole(count - 1, 0) || Pole(0, 1) != Pole(count - 1, 1))
            return null;

        // Each ruling has a constant weight along its length. The seam rows may differ
        // by a positive scale, so their raw weights need not agree with one another.
        var shift = Difference(Pole(0, 1), Pole(0, 0));
        if (!shift.High.IsFinite || !shift.Low.IsFinite)
            return null;
        var direction = new RoundedVector3d(Pole(0, 1)) - new RoundedVector3d(Pole(0, 0));
        var alongError = 0d;
        var coordinateError = 0d;
        for (var i = 0; i < count; i++)
        {
            if ((i > 0 && !(around[i] < around[i + 1])) || Difference(Pole(i, 1), Pole(i, 0)) != shift)
                return null;
            for (var side = 0; side <= 1; side++)
            {
                var point = Pole(i, side);
                var scale = Math.Max(Math.Max(Math.Abs(point.X), Math.Abs(point.Y)), Math.Abs(point.Z));
                coordinateError = Math.Max(coordinateError, Math.BitIncrement(scale) - scale);
            }
            var w = first.Weights.IsEmpty ? 1 : first.Weights[Index(i, 0)];
            if (!first.Weights.IsEmpty && w != first.Weights[Index(i, 1)])
                return null;
            if (i > 0)
            {
                // The speed of a rational linear span is at most its length times
                // the larger weight ratio, divided by its raw parameter width.
                var previous = first.Weights.IsEmpty ? 1 : first.Weights[Index(i - 1, 0)];
                var ratio = Math.Max(previous, w) / Math.Min(previous, w);
                var edge = new RoundedVector3d(Pole(i, 0)) - new RoundedVector3d(Pole(i - 1, 0));
                var fraction = RelativeSpacing(around[i], around[i + 1]) * ratio;
                if (!(fraction < 1d / 64))
                    return null;
                alongError = Math.Max(alongError, fraction * edge.ScaledLength().High);
            }
        }
        // Budget for the affine UV evaluation, both normalized bases and the spatial
        // sums. A one-ULP span or an ill-conditioned weight ratio can erase an entire
        // edge on lifting, even though the two real-valued curves agree identically.
        var acrossFraction = RelativeSpacing(across[1], across[2]);
        var liftBound = 64 * (coordinateError + alongError + acrossFraction * direction.ScaledLength().High);
        if (!(acrossFraction < 1d / 64 && liftBound <= tolerance))
            return null;

        // A strictly convex projection along the common ruling rules out folds,
        // repeated corners and self-intersection. An uncertain sign defers to general SSI.
        var winding = 0;
        for (var i = 0; i < count - 1; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var a = new RoundedVector3d(Pole(i, 0));
            var normal = direction.Cross(new RoundedVector3d(Pole(i + 1, 0)) - a);
            for (var j = 0; j < count - 1; j++)
            {
                if (j == i || j == (i + 1) % (count - 1))
                    continue;
                var distance = normal.Dot(new RoundedVector3d(Pole(j, 0)) - a);
                var sign = distance.Low > 0 ? 1 : distance.High < 0 ? -1 : 0;
                if (!distance.IsFinite || sign == 0 || winding != 0 && winding != sign)
                    return null;
                winding = sign;
            }
        }

        var cells = new SplineSurfaceOverlap[count - 1];
        for (var i = 0; i < cells.Length; i++)
        {
            var cell = alongU
                ? new Bounds2d(around[i + 1], domain.Min.Y, around[i + 2], domain.Max.Y)
                : new Bounds2d(domain.Min.X, around[i + 1], domain.Max.X, around[i + 2]);
            cells[i] = new(cell, cell);
        }
        return new([Rim(0), Rim(1)], [], cells, [],
            CoincidentSplineTrimCharts.ForWholeCurves(static curve => curve, static curve => curve));

        SplineSurfaceIntersectionCurve Rim(int side)
        {
            var knots = alongU ? first.KnotsU : first.KnotsV;
            var fixedParameter = alongU ? first.KnotsV[side * 2] : first.KnotsU[side * 2];
            var points = new Point3d[count];
            var uv = new Point3d[count];
            double[] weights = first.Weights.IsEmpty ? [] : new double[count];
            var stations = new double[count + 2];
            for (var j = 0; j < count; j++)
            {
                // Traverse with the common region on the left. Integer stations preserve both
                // one-sided seam parameters even when subtracting reversed knots would round.
                var i = alongU == (side == 0) ? j : count - 1 - j;
                stations[j + 1] = j;
                points[j] = Pole(i, side);
                if (weights.Length != 0)
                    weights[j] = first.Weights[Index(i, side)];
                uv[j] = alongU ? new(knots[i + 1], fixedParameter, 0) : new(fixedParameter, knots[i + 1], 0);
            }
            stations[^1] = count - 1;
            // The affine UV span lifts to exactly this rational linear span on each clamped side.
            var trim = new BSplineCurve(1, uv, stations);
            return new(new(1, points, stations, weights), trim, trim, liftBound, liftBound,
                SplineSectionKind.CoincidentBoundary);
        }

        static double RelativeSpacing(double a, double b)
        {
            var scale = Math.Max(Math.Abs(a), Math.Abs(b));
            return (Math.BitIncrement(scale) - scale) / (b - a);
        }

        static (Vector3d High, Vector3d Low) Difference(Point3d p, Point3d q)
        {
            // TwoDiff retains the residual so rounded differences alone cannot certify a translation.
            var d = new Vector3d(p.X - q.X, p.Y - q.Y, p.Z - q.Z);
            return (d, new(Error(p.X, q.X, d.X), Error(p.Y, q.Y, d.Y), Error(p.Z, q.Z, d.Z)));

            static double Error(double a, double b, double d)
            {
                var v = a - d;
                return (a - (d + v)) + (v - b);
            }
        }
    }
}
