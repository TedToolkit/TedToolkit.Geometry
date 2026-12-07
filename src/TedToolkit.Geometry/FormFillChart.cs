// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts tensor chart preparation and exact evaluation in geom/form_fill/rechart/chart.rs.

namespace TedToolkit.Geometry;

/// <summary>A positive-weight tensor chart in its original parameters, with a reusable projection grid.</summary>
public sealed partial class FormFillChart
{
    private const int MaximumKnots = 1 << 14;
    private const int MaximumEvaluationKnots = 1 << 12;
    private const int MaximumEvaluationControls = 1 << 18;
    private const int MaximumAtlasCells = 256;
    private const double MinimumNormalWeight = 2.2250738585072014e-308;
    private const double DomainRounding = 8 * 2.2204460492503131e-16;

    private readonly SurfaceProjector _projector;

    /// <summary>Retains an immutable positive-weight spline and prepares repeated source queries.</summary>
    /// <exception cref="ArgumentException">The tensor degree, size or weights exceed the supported chart limits.</exception>
    public FormFillChart(HomogeneousBSplineSurface surface)
    {
        ValidateSurface(surface);
        if (surface.ControlPoints.Length > MaximumEvaluationControls || surface.KnotsU.Length > MaximumEvaluationKnots ||
            surface.KnotsV.Length > MaximumEvaluationKnots)
            throw new ArgumentException("The source exceeds the evaluator's knot or control limits.", nameof(surface));
        Surface = surface;
        Domain = ReadDomain(surface);
        _projector = new(surface);
    }

    /// <summary>Gets the exact source spline.</summary>
    public HomogeneousBSplineSurface Surface { get; }

    /// <summary>Gets the original active parameter rectangle.</summary>
    public Bounds2d Domain { get; }

    /// <summary>Splits a finite rectangle at its two parameter midpoints, in U-outer, V-inner order.</summary>
    /// <exception cref="ArgumentException">The rectangle endpoints are invalid.</exception>
    /// <exception cref="ArithmeticException">A midpoint cannot be represented strictly between its endpoints.</exception>
    public static Bounds2d[] GetQuarters(Bounds2d domain)
    {
        ValidateDomain(domain);
        var (lo, hi) = (domain.Min, domain.Max);
        var u = lo.X + (hi.X - lo.X) * .5;
        var v = lo.Y + (hi.Y - lo.Y) * .5;
        if (!(lo.X < u && u < hi.X && lo.Y < v && v < hi.Y))
            throw new ArithmeticException("Both chart axes require a representable midpoint.");
        return [new(lo.X, lo.Y, u, v), new(lo.X, v, u, hi.Y), new(u, lo.Y, hi.X, v), new(u, v, hi.X, hi.Y)];
    }

    /// <summary>Splits a rectangle at the distinct interior knots, in U-outer, V-inner order.</summary>
    /// <exception cref="ArgumentException">The domain or knot sequences are invalid, or the rectangle produces more than 256 cells.</exception>
    public static Bounds2d[] GetKnotCells(ReadOnlySpan<double> knotsU, ReadOnlySpan<double> knotsV, Bounds2d domain)
    {
        ValidateDomain(domain);
        var u = ReadCellStops(knotsU, domain.Min.X, domain.Max.X);
        var v = ReadCellStops(knotsV, domain.Min.Y, domain.Max.Y);
        var count = (u.Count - 1) * (v.Count - 1);
        if (count > MaximumAtlasCells)
            throw new ArgumentException("The rectangle produces more than 256 knot cells.", nameof(domain));
        var cells = new Bounds2d[count];
        for (var i = 0; i < u.Count - 1; i++)
        for (var j = 0; j < v.Count - 1; j++)
            cells[i * (v.Count - 1) + j] = new(u[i], v[j], u[i + 1], v[j + 1]);
        return cells;
    }

    /// <summary>Extracts one exact tensor chart in the source parameter coordinates.</summary>
    /// <exception cref="ArgumentException">The tensor exceeds the chart limits or the rectangle is outside the source domain.</exception>
    /// <exception cref="ArithmeticException">The restricted net cannot be represented in finite precision.</exception>
    public static HomogeneousBSplineSurface Restrict(HomogeneousBSplineSurface surface, Bounds2d domain)
    {
        ValidateSurface(surface);
        var result = surface.Extract(domain);
        ValidateSurface(result);
        return result;
    }

    /// <summary>Returns the first corner with two nonzero but nearly parallel one-sided tangents.</summary>
    /// <returns>The first such corner in boundary order, or <see cref="SurfaceCorners.None"/>.</returns>
    /// <exception cref="ArgumentException">The tensor exceeds the chart limits.</exception>
    public static SurfaceCorners FindFirstSingularCorner(HomogeneousBSplineSurface surface)
    {
        ValidateSurface(surface);
        var domain = ReadDomain(surface);
        ReadOnlySpan<Point2d> points = [domain.Min, new(domain.Max.X, domain.Min.Y), domain.Max, new(domain.Min.X, domain.Max.Y)];
        ReadOnlySpan<SurfaceCorners> corners = [SurfaceCorners.MinimumUMinimumV, SurfaceCorners.MaximumUMinimumV,
            SurfaceCorners.MaximumUMaximumV, SurfaceCorners.MinimumUMaximumV];
        var limit = Math.Sin(.5 * Math.PI / 180);
        for (var i = 0; i < points.Length; i++)
        {
            if (TryTangents(surface, points[i], out var du, out var dv) && TryUnit(du, out var u) && TryUnit(dv, out var v) &&
                Math.Sqrt(u.Cross(v).LengthSquared) < limit)
                return corners[i];
        }
        return SurfaceCorners.None;
    }

    /// <summary>Evaluates a bounded homogeneous chart in ordered basis accumulation, with endpoint rounding allowance.</summary>
    /// <returns>False for an incompatible net, an invalid parameter, or a point outside the finite Cartesian range.</returns>
    public static bool TryEvaluatePoint(HomogeneousBSplineSurface surface, Point2d parameter, out Point3d point)
    {
        ArgumentNullException.ThrowIfNull(surface);
        point = default;
        return IsWithinChartLimits(surface) && TryReadPoint(surface, parameter, out point);
    }

    /// <summary>Evaluates a source point in the original active chart.</summary>
    /// <exception cref="ArithmeticException">The parameter or point cannot be evaluated in the active chart.</exception>
    public Point3d EvaluatePoint(Point2d parameter) => TryReadPoint(Surface, parameter, out var point)
        ? point : throw new ArithmeticException("The point cannot be evaluated in the source chart.");

    /// <summary>Evaluates the source normal and the direction obtained by crossing it with the supplied seam tangent.</summary>
    /// <returns>False when the parameter or tangent is invalid, or the surface frame is singular.</returns>
    public bool TryEvaluateFrame(Point2d parameter, Vector3d tangent, out Vector3d leave, out Vector3d normal)
    {
        leave = normal = default;
        if (!tangent.IsFinite || !(parameter.X >= Domain.Min.X && parameter.X <= Domain.Max.X &&
            parameter.Y >= Domain.Min.Y && parameter.Y <= Domain.Max.Y) || !TryTangents(Surface, parameter, out var u, out var v) ||
            !TryUnit(u, out var du) || !TryUnit(v, out var dv) || !TryUnit(du.Cross(dv), out var direction))
            return false;
        var across = direction.Cross(tangent);
        if (!across.IsFinite)
            return false;
        leave = across;
        normal = direction;
        return true;
    }

    /// <summary>Finds a source witness with the cached damped surface projector.</summary>
    /// <returns>False when a finite witness is unavailable.</returns>
    public bool TryProject(Point3d point, out SurfaceProjection projection)
    {
        projection = default;
        return point.IsFinite && _projector.TryProject(point, out projection);
    }

    private static bool TryReadPoint(HomogeneousBSplineSurface surface, Point2d parameter, out Point3d point)
    {
        point = default;
        var p = surface.DegreeU;
        var q = surface.DegreeV;
        Span<ScaledNumber> u = stackalloc ScaledNumber[p + 1], v = stackalloc ScaledNumber[q + 1];
        if (!TryReadBasis(surface.KnotsU, p, surface.DomainU, parameter.X, u, out var firstU) ||
            !TryReadBasis(surface.KnotsV, q, surface.DomainV, parameter.Y, v, out var firstV))
            return false;

        var countV = surface.KnotsV.Length - q - 1;
        var sum = default(HomogeneousPoint3d);
        for (var j = 0; j <= q; j++)
        for (var i = 0; i <= p; i++)
        {
            var control = surface.ControlPoints[(firstU + i) * countV + firstV + j];
            sum = SplineSpace.AddScaled(sum, control, u[i].ToDouble() * v[j].ToDouble());
        }
        return Math.Abs(sum.Weight) > MinimumNormalWeight && sum.TryGetCartesianPoint(out point);
    }

    private static bool TryReadBasis(ReadOnlySpan<double> knots, int degree, (double Start, double End) domain,
        double parameter, Span<ScaledNumber> values, out int first)
    {
        first = 0;
        var (lo, hi) = domain;
        var slack = DomainRounding * Math.Max(1, Math.Max(Math.Abs(lo), Math.Abs(hi)));
        if (!double.IsFinite(parameter) || parameter < lo - slack || parameter > hi + slack)
            return false;
        var t = Math.Clamp(parameter, lo, hi);
        var span = SplineBasis.FindSpan(knots, degree, t);
        SplineBasis.EvaluateTaylor(knots, degree, span, t, 0, values);
        first = span - degree;
        return true;
    }

    private static bool TryTangents(HomogeneousBSplineSurface surface, Point2d uv, out Vector3d u, out Vector3d v)
    {
        u = v = default;
        try
        {
            (_, u, v) = surface.EvaluateWithDerivatives(uv.X, uv.Y);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static bool TryUnit(Vector3d value, out Vector3d unit)
    {
        var length = Math.Sqrt(value.LengthSquared);
        if (length > 1e-9 && double.IsFinite(length))
        {
            unit = value.Divide(length);
            return true;
        }
        unit = default;
        return false;
    }

    private static List<double> ReadCellStops(ReadOnlySpan<double> knots, double start, double end)
    {
        if (knots.Length > MaximumKnots)
            throw new ArgumentException("The knot sequence exceeds the chart limit.", nameof(knots));
        var stops = new List<double> { start };
        var previous = double.NegativeInfinity;
        foreach (var knot in knots)
        {
            if (!double.IsFinite(knot) || knot < previous)
                throw new ArgumentException("The knots must be finite and nondecreasing.", nameof(knots));
            if (knot > start && knot < end && knot != previous)
                stops.Add(knot);
            previous = knot;
        }
        stops.Add(end);
        return stops;
    }

    internal static void ValidateDomain(Bounds2d domain)
    {
        if (!(domain.Min.IsFinite && domain.Max.IsFinite && domain.Min.X < domain.Max.X && domain.Min.Y < domain.Max.Y))
            throw new ArgumentException("The chart domain must have finite increasing endpoints.", nameof(domain));
    }

    private static bool IsWithinChartLimits(HomogeneousBSplineSurface surface) =>
        surface.DegreeU is >= 1 and <= SplineSpace.MaximumDegree && surface.DegreeV is >= 1 and <= SplineSpace.MaximumDegree &&
        surface.KnotsU.Length <= MaximumKnots && surface.KnotsV.Length <= MaximumKnots && surface.ControlPoints.Length <= FormFill.MaximumControls;

    private static void ValidateSurface(HomogeneousBSplineSurface surface)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (!IsWithinChartLimits(surface))
            throw new ArgumentException("The degree or chart size exceeds the supported bounds.", nameof(surface));
        foreach (var control in surface.ControlPoints)
            if (!(control.Weight > 0))
                throw new ArgumentException("A fill chart requires positive weights.", nameof(surface));
    }

    private static Bounds2d ReadDomain(HomogeneousBSplineSurface surface) =>
        new(surface.DomainU.Start, surface.DomainV.Start, surface.DomainU.End, surface.DomainV.End);
}
