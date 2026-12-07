// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmSurface::IsPlanar and IsPlanarPoint, the spline control-net box,
// and SmPseudoBox::IsPlanar in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Checks whether the entire control net fits a planar slab within the distance tolerance.</summary>
    /// <param name="tolerance">A finite, nonnegative model distance. The default scales with the control net.</param>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The candidate plane center exceeds the finite coordinate range.</exception>
    public bool IsPlanar(double tolerance = SurfaceEffectiveZero) => IsPlanar(out _, out _, tolerance);

    /// <summary>Estimates a candidate plane and compares its control-net deviation with the tolerance.</summary>
    /// <param name="plane">The central plane of the thinnest slab in the selected control-net basis.</param>
    /// <param name="deviation">The maximum absolute control-point distance to the candidate plane.</param>
    /// <param name="tolerance">A finite, nonnegative model distance. The value 1e-12 selects scaling by the control-net size.</param>
    /// <returns>Whether the deviation is strictly less than the resulting tolerance.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The candidate plane center exceeds the finite coordinate range.</exception>
    public bool IsPlanar(out Plane3d plane, out double deviation, double tolerance = SurfaceEffectiveZero)
    {
        ValidatePoleTolerance(tolerance, nameof(tolerance));
        var points = ControlPoints;
        var origin = points[0];
        var (first, second, third) = GetControlNetBasis(ReadControlNetChords(points), points);
        Span<ScaledVector3d> basis = [ScaledVector3d.From(first), ScaledVector3d.From(second), ScaledVector3d.From(third)];
        Span<ScaledNumber> minimum = stackalloc ScaledNumber[3];
        Span<ScaledNumber> maximum = stackalloc ScaledNumber[3];
        minimum.Clear();
        maximum.Clear();
        foreach (var point in points[1..])
        {
            var offset = PositionOffset(point, origin);
            for (var i = 0; i < basis.Length; i++)
            {
                var projection = offset.Dot(basis[i]);
                if (projection.Subtract(minimum[i]).Significand < 0)
                    minimum[i] = projection;
                if (projection.Subtract(maximum[i]).Significand > 0)
                    maximum[i] = projection;
            }
        }

        var thinnest = 2;
        var thickness = maximum[2].Subtract(minimum[2]);
        var longest = thickness;
        var half = ScaledNumber.From(.5);
        var x = ScaledNumber.From(origin.X);
        var y = ScaledNumber.From(origin.Y);
        var z = ScaledNumber.From(origin.Z);
        for (var i = 0; i < basis.Length; i++)
        {
            var width = maximum[i].Subtract(minimum[i]);
            if (IsShorter(width, thickness))
            {
                thinnest = i;
                thickness = width;
            }
            if (IsShorter(longest, width))
                longest = width;

            var middle = minimum[i].Add(maximum[i]).Multiply(half);
            x = x.Add(basis[i].X.Multiply(middle));
            y = y.Add(basis[i].Y.Multiply(middle));
            z = z.Add(basis[i].Z.Multiply(middle));
        }

        var center = new Point3d(x.ToDouble(), y.ToDouble(), z.ToDouble());
        if (!center.IsFinite)
            throw new ArithmeticException("The candidate plane center exceeds the finite coordinate range.");

        var normal = basis[thinnest];
        var centerProjection = PositionOffset(center, origin).Dot(normal);
        var lower = centerProjection.Subtract(minimum[thinnest]);
        var upper = maximum[thinnest].Subtract(centerProjection);
        var distance = IsShorter(lower, upper) ? upper : lower;
        plane = new(center, normal.ToVector());
        deviation = Math.Abs(distance.ToDouble());
        var limit = ScaledNumber.From(tolerance);
        if (tolerance == SurfaceEffectiveZero)
            limit = limit.Multiply(longest.Add(ScaledNumber.From(1)));
        return IsShorter(distance, limit);
    }

    /// <summary>Checks whether both principal curvature magnitudes are below 1e-6 in inverse model units.</summary>
    /// <param name="u">The U parameter.</param>
    /// <param name="v">The V parameter.</param>
    /// <param name="sideU">The side of an interior U knot. Endpoints use the in-domain side.</param>
    /// <param name="sideV">The side of an interior V knot. Endpoints use the in-domain side.</param>
    /// <returns>Whether the parameter is in the active domain, curvature is available, and both magnitudes fit the limit.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A knot side is invalid at an active-domain parameter.</exception>
    /// <exception cref="ArithmeticException">The surface point exceeds the finite coordinate range.</exception>
    public bool IsPlanarPoint(double u, double v, SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right)
    {
        if (!(u >= DomainU.Start && u <= DomainU.End && v >= DomainV.Start && v <= DomainV.End))
            return false;

        var limit = ScaledNumber.From(1e-6);
        return TryEvaluateCurvatureCore(u, v, sideU, sideV, out var result) &&
            IsShorter(result.MaximumCurvature, limit) && IsShorter(result.MinimumCurvature, limit);
    }

    private static (Vector3d First, Vector3d Second, Vector3d Third) GetControlNetBasis(
        (ScaledVector3d U, ScaledVector3d V) chords, ReadOnlySpan<Point3d> recoveryPoints = default)
    {
        var (alongU, alongV) = chords;
        var uLength = alongU.Length;
        var minimum = ScaledNumber.From(SurfaceEffectiveZero);
        if (!IsShorter(minimum, uLength))
        {
            if (recoveryPoints.IsEmpty)
                return (new(1, 0, 0), new(0, 1, 0), new(0, 0, 1));

            // Closed or folded corner chords can cancel on a two-dimensional net.
            foreach (var point in recoveryPoints[1..])
            {
                var offset = PositionOffset(point, recoveryPoints[0]);
                var length = offset.Length;
                if (IsShorter(uLength, length))
                {
                    alongU = offset;
                    uLength = length;
                }
            }
        }
        if (uLength.IsZero)
            return (new(1, 0, 0), new(0, 1, 0), new(0, 0, 1));

        var first = alongU.Unit(uLength);
        var normal = alongU.Cross(alongV);
        var normalLength = normal.Length;
        var hasNormal = IsShorter(minimum.Multiply(uLength), normalLength);
        if (!hasNormal && !recoveryPoints.IsEmpty)
        {
            foreach (var point in recoveryPoints[1..])
            {
                var cross = alongU.Cross(PositionOffset(point, recoveryPoints[0]));
                var length = cross.Length;
                if (IsShorter(normalLength, length))
                {
                    normal = cross;
                    normalLength = length;
                }
            }
            hasNormal = !normalLength.IsZero;
        }

        Vector3d third;
        if (!hasNormal)
        {
            if (!first.Cross(new(0, 1, 0)).TryUnitize(out third))
                first.Cross(new(0, 0, 1)).TryNormalizeDirection(out third);
        }
        else
        {
            third = normal.Unit(normalLength);
        }
        third.Cross(first).TryNormalizeDirection(out var second);
        return (first, second, third);
    }

    private (ScaledVector3d U, ScaledVector3d V) ReadControlNetChords(ReadOnlySpan<Point3d> points) =>
        ReadControlNetChords(points[0], points[^ControlPointCountV], points[ControlPointCountV - 1], points[^1]);

    private static (ScaledVector3d U, ScaledVector3d V) ReadControlNetChords(Point3d p00, Point3d p10, Point3d p01, Point3d p11)
    {
        // The sum and difference of the two diagonals give the native opposing-edge sums.
        var diagonal = PositionOffset(p00, p11);
        var other = PositionOffset(p01, p10);
        return (diagonal.Add(other), diagonal.Subtract(other));
    }
}
