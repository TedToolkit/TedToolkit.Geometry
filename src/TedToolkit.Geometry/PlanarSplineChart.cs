// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's eval/planar_tensor.rs and SurfaceEval::opposed_to in eval/surface.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>An orthonormal plane chart recognized from a tensor-product spline.</summary>
public sealed class PlanarSplineChart
{
    private PlanarSplineChart(PlanarSurface3d plane) => Plane = plane;

    /// <summary>Gets the plane centered on the source chart, with its first axis along the source U tangent.</summary>
    public PlanarSurface3d Plane { get; }

    /// <summary>Recognizes a complete positive-weight spline control hull lying on a plane to roundoff.</summary>
    /// <param name="surface">A Cartesian or homogeneous tensor-product spline.</param>
    /// <param name="chart">The recognized plane chart on success.</param>
    /// <param name="domain">An optional rectangle selecting the center used to orient the chart.</param>
    /// <returns>True when the entire control hull is planar and the tangents at the chart center define a frame.</returns>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    public static bool TryCreate(ISurface3d surface, [NotNullWhen(true)] out PlanarSplineChart? chart, Bounds2d? domain = null)
    {
        ArgumentNullException.ThrowIfNull(surface);
        chart = null;
        ReadOnlySpan<Point3d> points = default;
        ReadOnlySpan<HomogeneousPoint3d> homogeneous = default;
        Bounds2d natural;
        switch (surface)
        {
            case BSplineSurface spline:
                points = spline.ControlPoints;
                if (!spline.Weights.IsEmpty)
                    foreach (var weight in spline.Weights)
                        if (weight <= 0)
                            return false;
                natural = spline.ActiveSurfaceBounds;
                break;
            case HomogeneousBSplineSurface spline:
                homogeneous = spline.ControlPoints;
                natural = new(spline.DomainU.Start, spline.DomainV.Start, spline.DomainU.End, spline.DomainV.End);
                break;
            default:
                return false;
        }

        var box = domain ?? natural;
        if (!IsFiniteRectangle(box) || !box.IsContainedBy(natural) || !box.Midpoint.IsFinite)
            return false;
        try
        {
            var midpoint = box.Midpoint;
            var (origin, du, dv) = surface.EvaluateWithDerivatives(midpoint.X, midpoint.Y);
            if (!du.TryNormalizeDirection(out var u) || !dv.TryNormalizeDirection(out var v) ||
                !u.Cross(v).TryNormalizeDirection(out var normal))
                return false;

            var anchor = points.IsEmpty ? default : points[0];
            if (points.IsEmpty && !TryProject(homogeneous[0], out anchor))
                return false;
            var scale = 0d;
            var distance = Math.Abs(origin.OffsetFrom(anchor).Dot(normal));
            foreach (var point in points)
                Include(point);
            foreach (var control in homogeneous)
            {
                if (!TryProject(control, out var point))
                    return false;
                Include(point);
            }
            if (!double.IsFinite(scale) || !(distance <= 64 * 2.2204460492503131e-16 * scale))
                return false;
            chart = new(new(origin, u, normal.Cross(u)));
            return true;

            void Include(Point3d point)
            {
                var offset = point.OffsetFrom(anchor);
                scale = Math.Max(scale, offset.Length);
                distance = Math.Max(distance, Math.Abs(offset.Dot(normal)));
            }
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    /// <summary>Projects a spline's complete control net into the chart in the original curve parameters.</summary>
    /// <param name="curve">The Cartesian or homogeneous spatial spline.</param>
    /// <returns>A polynomial or homogeneous UV spline retaining the degree, knots and weights.</returns>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="NotSupportedException">The curve is of another type.</exception>
    /// <exception cref="ArithmeticException">The projected coordinates exceed the finite range.</exception>
    public ICurve2d ProjectCurve(ICurve3d curve)
    {
        ArgumentNullException.ThrowIfNull(curve);
        return ProjectSpline(Plane, curve);
    }

    internal static ICurve2d ProjectSpline(PlanarSurface3d plane, ICurve3d curve)
    {
        var origin = plane.Origin.OffsetFrom(default);
        if (curve is BSplineCurve polynomial && polynomial.Weights.IsEmpty)
        {
            var controls = new Point2d[polynomial.ControlPoints.Length];
            for (var i = 0; i < controls.Length; i++)
            {
                var point = Coordinates(polynomial.ControlPoints[i].OffsetFrom(plane.Origin));
                controls[i] = new(point.X, point.Y);
            }
            return new BSplineCurve2d(polynomial.Degree, controls, polynomial.Knots);
        }

        var spline = curve switch
        {
            HomogeneousBSplineCurve homogeneous => homogeneous,
            BSplineCurve rational => rational.ToHomogeneousCurve(),
            _ => throw new NotSupportedException("Only spline control nets can be projected into this chart."),
        };
        var projected = new HomogeneousPoint2d[spline.ControlPoints.Length];
        for (var i = 0; i < projected.Length; i++)
        {
            var (numerator, weight) = spline.ControlPoints[i];
            projected[i] = new(Coordinates(numerator.Subtract(origin.Scale(weight))), weight);
        }
        return new HomogeneousBSplineCurve2d(spline.Degree, projected, spline.Knots);

        Vector2d Coordinates(Vector3d offset)
        {
            var u = offset.Dot(plane.AxisU);
            var v = offset.Dot(plane.AxisV);
            if (!double.IsFinite(u) || !double.IsFinite(v))
                throw new ArithmeticException("The spline projection exceeds the finite coordinate range.");
            return new(u, v);
        }
    }

    /// <summary>Bounds the complete control hulls of planar polynomial and positive-weight trim splines.</summary>
    /// <param name="curves">The trim splines in chart coordinates.</param>
    /// <param name="bounds">The positive-area control hull box on success.</param>
    /// <returns>True when both coordinate ranges have finite endpoints and positive length.</returns>
    public static bool TryGetTrimBounds(ReadOnlySpan<ICurve2d> curves, out Bounds2d bounds)
    {
        bounds = default;
        var left = double.PositiveInfinity;
        var bottom = double.PositiveInfinity;
        var right = double.NegativeInfinity;
        var top = double.NegativeInfinity;
        foreach (var curve in curves)
        {
            var controls = new TrimControlPoints(curve);
            if (controls.Count == 0)
                return false;
            for (var i = 0; i < controls.Count; i++)
            {
                if (!controls.TryRead(i, out var point))
                    return false;
                left = Math.Min(left, point.X);
                bottom = Math.Min(bottom, point.Y);
                right = Math.Max(right, point.X);
                top = Math.Max(top, point.Y);
            }
        }
        if (!(left < right && bottom < top))
            return false;
        bounds = new(left, bottom, right, top);
        return true;
    }

    /// <summary>Checks that each complete trim control hull lies along a single side of the given rectangle.</summary>
    /// <param name="curves">The polynomial or positive-weight spline trims of a single loop.</param>
    /// <param name="bounds">The finite rectangle in the trim parameters.</param>
    /// <returns>True when every trim qualifies and all four sides are represented.</returns>
    /// <remarks>Each axis uses the greater of 1e-9 and one millionth of its length as its tolerance.</remarks>
    public static bool IsRectangularTrim(ReadOnlySpan<ICurve2d> curves, Bounds2d bounds)
    {
        if (!IsFiniteRectangle(bounds))
            return false;
        var epsilonU = Math.Max(bounds.Width * 1e-6, 1e-9);
        var epsilonV = Math.Max(bounds.Height * 1e-6, 1e-9);
        var used = 0;
        foreach (var curve in curves)
        {
            var controls = new TrimControlPoints(curve);
            if (controls.Count == 0)
                return false;
            var sides = 15;
            for (var i = 0; i < controls.Count; i++)
            {
                if (!controls.TryRead(i, out var point))
                    return false;
                var mask = 0;
                if (point.Y >= bounds.Min.Y - epsilonV && point.Y <= bounds.Max.Y + epsilonV)
                {
                    if (Math.Abs(point.X - bounds.Min.X) <= epsilonU)
                        mask |= 1;
                    if (Math.Abs(point.X - bounds.Max.X) <= epsilonU)
                        mask |= 2;
                }
                if (point.X >= bounds.Min.X - epsilonU && point.X <= bounds.Max.X + epsilonU)
                {
                    if (Math.Abs(point.Y - bounds.Min.Y) <= epsilonV)
                        mask |= 4;
                    if (Math.Abs(point.Y - bounds.Max.Y) <= epsilonV)
                        mask |= 8;
                }
                sides &= mask;
                if (sides == 0)
                    return false;
            }
            // When a trim fits more than one side within tolerance, the lowest side owns it.
            used |= sides & -sides;
        }
        return used == 15;
    }

    /// <summary>Compares the natural orientations of two already qualified coplanar surface charts.</summary>
    /// <param name="surface">The first support.</param>
    /// <param name="domain">Its chart rectangle.</param>
    /// <param name="support">The second support.</param>
    /// <param name="supportDomain">Its chart rectangle.</param>
    /// <returns>Whether the natural normals oppose, or null when a regular interior normal cannot be evaluated.</returns>
    /// <exception cref="ArgumentNullException">Either support is null.</exception>
    public static bool? HaveOpposedOrientations(ISurface3d surface, Bounds2d domain, ISurface3d support, Bounds2d supportDomain)
    {
        ArgumentNullException.ThrowIfNull(surface);
        ArgumentNullException.ThrowIfNull(support);
        return TryNormal(surface, domain, out var first) && TryNormal(support, supportDomain, out var second)
            ? first.Dot(second) < 0
            : null;

        static bool TryNormal(ISurface3d surface, Bounds2d domain, out Vector3d normal)
        {
            normal = default;
            if (!IsFiniteRectangle(domain))
                return false;
            try
            {
                var (_, du, dv) = surface.EvaluateWithDerivatives(domain.Min.X + .37 * domain.Width, domain.Min.Y + .37 * domain.Height);
                return du.Cross(dv).TryNormalizeDirection(out normal);
            }
            catch (Exception error) when (error is ArithmeticException or ArgumentOutOfRangeException)
            {
                return false;
            }
        }
    }

    private static bool IsFiniteRectangle(Bounds2d box) =>
        box.IsValid && box.IsBounded && double.IsFinite(box.Width) && double.IsFinite(box.Height) && box.Width > 0 && box.Height > 0;

    private static bool TryProject(HomogeneousPoint3d control, out Point3d point)
    {
        point = default;
        return control.Weight > 0 && control.TryGetCartesianPoint(out point);
    }

    private readonly ref struct TrimControlPoints
    {
        private readonly ReadOnlySpan<Point2d> _points;
        private readonly ReadOnlySpan<HomogeneousPoint2d> _homogeneous;

        internal TrimControlPoints(ICurve2d curve)
        {
            _points = curve is BSplineCurve2d polynomial ? polynomial.ControlPoints : default;
            _homogeneous = curve is HomogeneousBSplineCurve2d rational ? rational.ControlPoints : default;
        }

        internal int Count => _points.Length + _homogeneous.Length;

        internal bool TryRead(int index, out Point2d point)
        {
            if (!_points.IsEmpty)
            {
                point = _points[index];
                return point.IsFinite;
            }
            var (numerator, weight) = _homogeneous[index];
            point = new(numerator.X / weight, numerator.Y / weight);
            return weight > 0 && point.IsFinite;
        }
    }
}
