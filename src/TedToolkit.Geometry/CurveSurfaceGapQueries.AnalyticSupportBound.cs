// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/implicit.rs::curve_off_bound in SolidCore.

namespace TedToolkit.Geometry;

public static partial class CurveGapQueries
{
    /// <summary>Certifies an upper bound on the distance of a spatial curve from an unbounded analytic support.</summary>
    /// <param name="curve">The curve with a finite positive-length active interval.</param>
    /// <param name="support">A plane, cylinder or cone.</param>
    /// <param name="upperBound">The model-space distance bound on success, or zero on refusal.</param>
    /// <param name="interval">The closed curve interval to measure, or null for the active domain.</param>
    /// <param name="cancellationToken">Cancels the comparison of Bézier segments.</param>
    /// <returns>Whether a finite bound was certified over the entire interval.</returns>
    /// <remarks>Rational spline weights must be positive. The proof supports Bernstein segments of degree
    /// up to eight, with at most 4096 enclosed segments. A cone segment reaching its apex, unsupported
    /// representations and nonfinite bounds yield false. Spheres and tori require a separate support proof.</remarks>
    public static bool TryBoundAnalyticSupportGap(this ICurve3d curve, ISurface3d support, out double upperBound,
        ParameterInterval? interval = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(curve);
        ArgumentNullException.ThrowIfNull(support);
        cancellationToken.ThrowIfCancellationRequested();
        upperBound = 0;
        var range = interval ?? new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        if (!(range.Length > 0 && ContainsGapRange(curve, range) && double.IsFinite(range.Min) && double.IsFinite(range.Max)) ||
            support is not (PlanarSurface3d or CylinderSurface3d or ConeSurface3d) ||
            !CanBoundCurve(curve))
            return false;

        try
        {
            if (!CertifiedCurveSegments.TryReadProfile(curve, range, out var nets) || nets.Count is 0 or > 4096)
                return false;
            var maximum = 0d;
            foreach (var net in nets)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (net.Length is 0 or > 9)
                    return false;
                double bound;
                var proved = support switch
                {
                    PlanarSurface3d plane => TryBoundPlaneCurveSegment(net, plane, out bound),
                    CylinderSurface3d cylinder => BSplineSurface.TryBoundRadialCurveSegment(net, cylinder.Frame,
                        cylinder.Radius, 0, out bound),
                    ConeSurface3d cone => BSplineSurface.TryBoundRadialCurveSegment(net, cone.Frame,
                        cone.RadiusAtOrigin, cone.Slope, out bound),
                    _ => throw new InvalidOperationException(),
                };
                if (!proved || !double.IsFinite(bound))
                    return false;
                maximum = Math.Max(maximum, bound);
            }
            upperBound = maximum;
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }

        static bool CanBoundCurve(ICurve3d source)
        {
            if (source is BSplineCurve spline)
                return spline.Degree <= 8 && spline.Knots.Length <= 8192;
            if (source is HomogeneousBSplineCurve homogeneous)
            {
                if (homogeneous.Degree > 8 || homogeneous.Knots.Length > 8192)
                    return false;
                foreach (var point in homogeneous.ControlPoints)
                    if (!(point.Weight > 0 && double.IsFinite(point.Weight)))
                        return false;
                return true;
            }
            return source is Line3d or LineSegment3d or Circle3d or CircularArc3d or Ellipse3d or EllipticalArc3d or
                Parabola3d or Hyperbola3d or HermiteCurve3d;
        }
    }

    private static bool TryBoundPlaneCurveSegment(RoundedSplineControl[] net, PlanarSurface3d plane, out double bound)
    {
        bound = 0;
        var normal = new RoundedVector3d(plane.AxisU).Cross(new(plane.AxisV));
        var length = normal.ScaledLength();
        if (!(length.Low > 0 && length.IsFinite))
            return false;

        var origin = new RoundedVector3d(plane.Origin);
        foreach (var control in net)
        {
            if (!(control.Weight.Low > 0 && control.Weight.IsFinite))
                return false;
            // Each point's signed distance is a convex combination of these
            // signed distances, with the positive normalized rational basis.
            var delta = new RoundedVector3d(control.X, control.Y, control.Z) - origin * control.Weight;
            var distance = delta.Dot(normal).TightDivide(control.Weight).TightDivide(length);
            if (!distance.IsFinite)
                return false;
            bound = Math.Max(bound, distance.Magnitude);
        }
        return true;
    }
}
