// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Plane::drop_curve in surface/plane/p1.rs.

namespace TedToolkit.Geometry;

public sealed partial class PlanarSurface3d
{
    /// <summary>Projects a spatial curve normally onto a bounded portion of the plane.</summary>
    /// <param name="curve">The source curve.</param>
    /// <param name="domain">A finite positive-area UV rectangle in the plane's parameters.</param>
    /// <param name="tolerance">The positive finite model-space projection tolerance.</param>
    /// <param name="interval">The finite positive source parameter interval, or null for the finite natural interval.</param>
    /// <param name="keepDistant">Whether to retain drops whose reported distance exceeds tolerance.</param>
    /// <returns>The positive-length traces, in the original curve parameterization and increasing parameter order.</returns>
    /// <remarks>
    /// Line projections are clipped directly. Spline projections retain their knots and weights,
    /// and the drop distance is bounded by the largest control point gap on each returned piece.
    /// The spline is split at the rectangle boundaries when its projected controls require a larger
    /// correction than the tolerance. Other curve implementations use the bounded surface drop algorithm.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance, interval, or rectangle is invalid.</exception>
    /// <exception cref="ArithmeticException">A required projection or trace exceeds the available precision.</exception>
    public SurfaceCurveDrop[] DropCurve(ICurve3d curve, Bounds2d domain, double tolerance,
        ParameterInterval? interval = null, bool keepDistant = true)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        ValidateRectangle(domain, nameof(domain));
        var range = BSplineSurface.ResolveIntersectionCurveDomain(curve, tolerance, interval);
        if (!(range.Length > 0))
            throw new ArgumentOutOfRangeException(nameof(interval));
        var support = CreatePatch(domain);
        if (curve is Line3d or LineSegment3d ||
            curve is BSplineCurve { Degree: 1 } linear && linear.ControlPoints.Length == 2 &&
            (linear.Weights.IsEmpty || linear.Weights[0] == linear.Weights[1]))
            return DropLinearCurve(curve, range, domain, support, tolerance, keepDistant);
        if (curve is BSplineCurve spline)
            return DropSplineCurve(spline.Extract(range), domain, support, tolerance, keepDistant);

        var traces = support.DropAndTrimCurve(curve, tolerance, range, domain, keepDistant);
        return keepDistant ? traces : Array.FindAll(traces, trace => trace.MaximumSampledDistance <= tolerance);
    }

    private SurfaceCurveDrop[] DropLinearCurve(ICurve3d curve, ParameterInterval range, Bounds2d domain,
        BSplineSurface support, double tolerance, bool keepDistant)
    {
        var first = GetParameters(curve.Evaluate(range.Min));
        var second = GetParameters(curve.Evaluate(range.Max, SplineKnotSide.Left));
        var delta = second.OffsetFrom(first);
        if (!domain.TryIntersectLine(first, delta, out var projected, tolerance / AxisU.Length, tolerance / AxisV.Length) ||
            !projected.TryIntersect(new(0, 1), out var clipped) || !(clipped.Length > 0))
            return [];
        var uv0 = ClampToRectangle(first.Along(delta, clipped.Min), domain);
        var uv1 = ClampToRectangle(first.Along(delta, clipped.Max), domain);
        var t0 = range.Evaluate(clipped.Min);
        var t1 = range.Evaluate(clipped.Max);
        if (uv0.DistanceTo(uv1) <= Line3d.EffectiveZero || !(t1 > t0))
            return [];
        var start = curve.Evaluate(t0);
        var end = curve.Evaluate(t1, SplineKnotSide.Left);
        var distance = Math.Max(ReadDistance(start, Evaluate(uv0.X, uv0.Y)), ReadDistance(end, Evaluate(uv1.X, uv1.Y)));
        if (!keepDistant && distance > tolerance)
            return [];
        var deviation = Math.Max(ProjectionCorrection(start, uv0), ProjectionCorrection(end, uv1));
        var uvCurve = new BSplineCurve(1, [new(uv0.X, uv0.Y, 0), new(uv1.X, uv1.Y, 0)], [t0, t0, t1, t1]);
        return [new(new(support, uvCurve, domain), distance, deviation)];
    }

    private SurfaceCurveDrop[] DropSplineCurve(BSplineCurve curve, Bounds2d domain, BSplineSurface support,
        double tolerance, bool keepDistant)
    {
        var controls = curve.ControlPoints;
        var projected = new Point3d[controls.Length];
        var clamped = new Point3d[controls.Length];
        var maximumDistance = 0d;
        var maximumDeviation = 0d;
        for (var index = 0; index < controls.Length; index++)
        {
            var point = controls[index];
            var uv = GetParameters(point);
            var bounded = ClampToRectangle(uv, domain);
            projected[index] = new(uv.X, uv.Y, 0);
            clamped[index] = new(bounded.X, bounded.Y, 0);
            maximumDistance = Math.Max(maximumDistance, ReadDistance(point, Evaluate(bounded.X, bounded.Y)));
            if (bounded != uv)
                maximumDeviation = Math.Max(maximumDeviation,
                    ReadDistance(Evaluate(uv.X, uv.Y), Evaluate(bounded.X, bounded.Y)));
        }

        if (maximumDeviation <= tolerance)
        {
            if (!keepDistant && maximumDistance >= tolerance)
                return [];
            var uv = BSplineCurve.FromControlNet(curve.Degree, clamped, curve.Knots, curve.Weights);
            return [new(new(support, uv, domain), maximumDistance, maximumDeviation)];
        }

        var raw = BSplineCurve.FromControlNet(curve.Degree, projected, curve.Knots, curve.Weights);
        var (parts, _, _) = BSplineSurface.ClipUvCurveToRectangle(raw, domain);
        var results = new List<SurfaceCurveDrop>(parts.Count);
        var normal = ScaledVector3d.From(Normal);
        var origin = ScaledPosition(Origin);
        foreach (var part in parts)
        {
            var distance = 0d;
            foreach (var point in curve.Extract(part).ControlPoints)
                distance = Math.Max(distance, Math.Abs(ScaledPosition(point).Subtract(origin).Dot(normal).ToDouble()));
            if (keepDistant || distance <= tolerance)
            {
                if (!double.IsFinite(distance))
                    throw new ArithmeticException("The projected curve distance exceeds double precision.");
                results.Add(new(new(support, raw.Extract(part), domain), distance, 0));
            }
        }
        return results.ToArray();
    }

    private double ProjectionCorrection(Point3d point, Point2d bounded)
    {
        var uv = GetParameters(point);
        return uv == bounded ? 0 : ReadDistance(Evaluate(uv.X, uv.Y), Evaluate(bounded.X, bounded.Y));
    }

    private static Point2d ClampToRectangle(Point2d point, Bounds2d domain) =>
        new(domain.U.Clamp(point.X), domain.V.Clamp(point.Y));
}
