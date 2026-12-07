// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the positive-weight convex-hull proof in SolidCore's b_spline_curve/affine.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Maps the curve and bounds its distance from the exact affine image over its entire domain.</summary>
    /// <param name="transform">The affine map, whose linear part must be provably nonsingular.</param>
    /// <param name="image">The mapped curve with the original degree, knots and weights on success.</param>
    /// <param name="deviationBound">An upper bound on the distance caused by rounding the mapped controls.</param>
    /// <returns>True when the image and a finite bound can be computed.</returns>
    public bool TryTransformAffineCertified(Transform3d transform,
        [NotNullWhen(true)] out BSplineCurve? image, out double deviationBound)
    {
        image = null;
        deviationBound = 0;
        if (transform.CheckAffineRegularity(0) != ToleranceVerdict.Yes)
            return false;
        if (transform == Transform3d.Identity)
        {
            image = this;
            return true;
        }

        var origin = transform.Origin;
        var x = transform.XAxis;
        var y = transform.YAxis;
        var z = transform.ZAxis;
        var points = new Point3d[_controlPoints.Length];
        var largestCoordinateError = 0d;
        for (var i = 0; i < points.Length; i++)
        {
            var p = _controlPoints[i];
            var q = transform.Transform(p);
            if (!q.IsFinite)
                return false;

            largestCoordinateError = Math.Max(largestCoordinateError, CoordinateError(p, q.X, origin.X, x.X, y.X, z.X));
            largestCoordinateError = Math.Max(largestCoordinateError, CoordinateError(p, q.Y, origin.Y, x.Y, y.Y, z.Y));
            largestCoordinateError = Math.Max(largestCoordinateError, CoordinateError(p, q.Z, origin.Z, x.Z, y.Z, z.Z));
            points[i] = q;
        }

        // Both curves have the same nonnegative normalized basis. Their difference is a convex
        // combination of the control errors, each with Euclidean norm at most twice its largest coordinate.
        var bound = 2 * largestCoordinateError;
        if (!double.IsFinite(bound))
            return false;

        image = FromControlNet(Degree, points, _knots, _weights);
        deviationBound = bound;
        return true;

        static double CoordinateError(Point3d p, double rounded, double offset, double x, double y, double z)
        {
            var exact = offset + (RoundedInterval)x * p.X + (RoundedInterval)y * p.Y + (RoundedInterval)z * p.Z;
            return (exact - rounded).Magnitude;
        }
    }
}
