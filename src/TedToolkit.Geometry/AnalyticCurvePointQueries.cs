// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts the analytic GlobalPointSolveSTEP operations in USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>The geometric condition used to select curve-point solutions.</summary>
public enum CurvePointQuery
{
    /// <summary>Finds the nearest points on the closed search interval.</summary>
    Closest,

    /// <summary>Finds the farthest points on the closed search interval.</summary>
    Farthest,

    /// <summary>Finds parameters where the displacement to the target is perpendicular to the tangent.</summary>
    Normal,

    /// <summary>Finds local distance minima at or below the distance tolerance.</summary>
    Intersect,

    /// <summary>Finds points or ranges at the requested distance on a B-spline.</summary>
    AtDistance,
}

/// <summary>Controls a curve-point search.</summary>
/// <param name="Query">The geometric condition.</param>
/// <param name="DistanceTolerance">The nonnegative model-space distance used for intersection and equivalent extrema.</param>
/// <param name="SingleResult">Keeps the best distance, breaking exact ties by lowest parameter. A range remains one result.</param>
/// <param name="DistanceLimit">An optional maximum for closest points or minimum for farthest points, with tolerance.</param>
public readonly record struct CurvePointSearchOptions(CurvePointQuery Query = CurvePointQuery.Closest,
    double DistanceTolerance = 0, bool SingleResult = false, double? DistanceLimit = null)
{
    /// <summary>The nonnegative model-space distance for an <see cref="CurvePointQuery.AtDistance"/> search.</summary>
    public double TargetDistance { get; init; }
}

/// <summary>A point or interval of solutions to a curve-point query.</summary>
/// <param name="Parameters">The closed parameter interval, with equal ends for a point.</param>
/// <param name="Point">The position at the first parameter.</param>
/// <param name="Distance">The Euclidean distance to the target in model units.</param>
public readonly record struct CurvePointSolution(ParameterInterval Parameters, Point3d Point, double Distance)
{
    /// <summary>The evaluation side at the first parameter, including a one-sided spline knot solution.</summary>
    public SplineKnotSide Side { get; init; } = SplineKnotSide.Right;

    /// <summary>Whether the result describes a continuous interval of solutions.</summary>
    public bool IsRange => Parameters.Length > 0;
}

/// <summary>Finds bounded point-query results on analytic curves and B-splines.</summary>
public static class AnalyticCurvePointQueries
{
    private const double Roundoff = 2.220446049250313e-16;
    private const double AngleRoundoff = 16 * Roundoff;

    /// <summary>Finds point-query results in increasing curve-parameter order.</summary>
    /// <param name="curve">A B-spline, line, segment, polyline, circle, circular arc, ellipse, elliptical arc, parabola, or hyperbola.
    /// A homogeneous spline is supported when its controls have one strict weight sign and finite Cartesian projections.</param>
    /// <param name="point">The finite target point.</param>
    /// <param name="options">The query, distance tolerance, selection, and optional bound.</param>
    /// <param name="interval">A closed subinterval of the curve domain. Required for an infinite line.</param>
    /// <remarks>
    /// Parameters use the input curve's parameterization. Endpoint extrema use the in-domain side.
    /// A normal query includes stationary endpoints and both parameters of a periodic seam when applicable.
    /// An explicit circle or ellipse interval can start at any finite angle and cover up to one turn.
    /// Intersection finds local drops within tolerance. An equidistant interval is represented by one range.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentException">The target is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval is invalid, or the options are inconsistent.</exception>
    /// <exception cref="NotSupportedException">The curve or operation is unsupported.</exception>
    /// <exception cref="ArithmeticException">The geometry cannot be evaluated at the available precision.</exception>
    public static CurvePointSolution[] SolvePoint(this ICurve3d curve, Point3d point,
        CurvePointSearchOptions options = default, ParameterInterval? interval = null)
    {
        var domain = ValidateSearch(curve, point, options, interval);
        if (curve is BSplineCurve spline)
            return spline.SolvePointInSpans(point, options, domain);
        if (curve is HomogeneousBSplineCurve homogeneous && homogeneous.TryToBSplineCurve(out var cartesian))
            return cartesian.SolvePointInSpans(point, options, domain);
        if (curve is Polyline3d polyline)
            return polyline.ToBSplineCurve().SolvePointInSpans(point, options, domain);
        if (options.Query == CurvePointQuery.AtDistance)
            throw new NotSupportedException("Target-distance queries require a B-spline.");

        var stationary = new List<double>(6);
        var isEquidistant = CollectStationary(curve, point, domain, stationary);
        if (isEquidistant)
        {
            var range = EvaluateSolution(curve, point, domain);
            return MeetsDistanceLimit(range.Distance, options) ? [range] : [];
        }

        stationary.Sort();
        for (var i = stationary.Count - 1; i > 0; i--)
        {
            if (stationary[i] == stationary[i - 1])
                stationary.RemoveAt(i);
        }
        if (options.Query == CurvePointQuery.Normal)
            return SelectResults(stationary.Select(t => EvaluateSolution(curve, point, new(t))).ToList(), options);

        if (stationary.Count == 0 || stationary[0] != domain.Min)
            stationary.Insert(0, domain.Min);
        if (stationary[^1] != domain.Max)
            stationary.Add(domain.Max);
        var candidates = new List<CurvePointSolution>(stationary.Count);
        var farthest = options.Query == CurvePointQuery.Farthest;
        var leftSlope = 0;
        for (var i = 0; i < stationary.Count; i++)
        {
            var parameter = stationary[i];
            var rightSlope = i + 1 < stationary.Count
                ? DistanceSlope(curve, point, parameter + (stationary[i + 1] - parameter) * .5) : 0;
            if (farthest ? leftSlope >= 0 && rightSlope <= 0 : leftSlope <= 0 && rightSlope >= 0)
            {
                var solution = EvaluateSolution(curve, point, new(parameter));
                if (MeetsDistanceLimit(solution.Distance, options))
                    candidates.Add(solution);
            }
            leftSlope = rightSlope;
        }
        return SelectResults(candidates, options);
    }

    internal static ParameterInterval ValidateSearch(ICurve3d curve, Point3d point, CurvePointSearchOptions options,
        ParameterInterval? interval)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!point.IsFinite)
            throw new ArgumentException("The target point must be finite.", nameof(point));
        if (!Enum.IsDefined(options.Query) || !(options.DistanceTolerance >= 0 && double.IsFinite(options.DistanceTolerance)) ||
            (options.Query == CurvePointQuery.AtDistance && !(options.TargetDistance >= 0 && double.IsFinite(options.TargetDistance))) ||
            options.DistanceLimit is { } limit && (!(limit >= 0 && double.IsFinite(limit)) ||
                options.Query is not (CurvePointQuery.Closest or CurvePointQuery.Farthest)))
            throw new ArgumentOutOfRangeException(nameof(options));
        var domain = interval ?? ParameterInterval.FromEndpoints(curve.DomainStart, curve.DomainEnd);
        var within = curve is Circle3d or Ellipse3d
            ? PlanarConic.IsSingleTurn(domain)
            : curve.DomainStart <= domain.Min && domain.Max <= curve.DomainEnd && double.IsFinite(domain.Length);
        if (!within)
            throw new ArgumentOutOfRangeException(nameof(interval), "The search interval must be finite and inside the curve domain.");
        return domain;
    }

    internal static CurvePointSolution[] SelectResults(List<CurvePointSolution> results, CurvePointSearchOptions options)
    {
        if (results.Count <= 1 ||
            (!options.SingleResult && options.Query is CurvePointQuery.Normal or CurvePointQuery.Intersect or CurvePointQuery.AtDistance))
            return [.. results];
        var farthest = options.Query == CurvePointQuery.Farthest;
        var best = results[0];
        foreach (var solution in results)
        {
            var isBetter = options.Query == CurvePointQuery.AtDistance
                ? Math.Abs(solution.Distance - options.TargetDistance) < Math.Abs(best.Distance - options.TargetDistance)
                : farthest ? solution.Distance > best.Distance : solution.Distance < best.Distance;
            if (isBetter)
                best = solution;
        }
        if (options.SingleResult)
            return [best];
        var band = options.DistanceTolerance + 8 * Roundoff * best.Distance;
        return results.Where(solution => Math.Abs(solution.Distance - best.Distance) <= band).ToArray();
    }

    internal static bool MeetsDistanceLimit(double distance, CurvePointSearchOptions options) => options.Query switch
    {
        CurvePointQuery.Intersect => distance <= options.DistanceTolerance,
        CurvePointQuery.AtDistance => Math.Abs(distance - options.TargetDistance) <= options.DistanceTolerance +
            8 * Roundoff * Math.Max(distance, options.TargetDistance),
        CurvePointQuery.Closest when options.DistanceLimit is { } maximum => distance - maximum <= options.DistanceTolerance,
        CurvePointQuery.Farthest when options.DistanceLimit is { } minimum => minimum - distance <= options.DistanceTolerance,
        _ => true,
    };

    private static int DistanceSlope(ICurve3d curve, Point3d point, double parameter)
    {
        var jet = curve.EvaluateJet(parameter, SplineKnotSide.Right);
        var displacement = jet.Position.OffsetFrom(point);
        if (!displacement.IsFinite || !jet.FirstDerivative.IsFinite)
            throw new ArithmeticException("The curve-point slope exceeds the finite range.");
        return displacement.TryNormalizeDirection(out var delta) && jet.FirstDerivative.TryNormalizeDirection(out var tangent)
            ? Math.Sign(delta.Dot(tangent)) : 0;
    }

    private static CurvePointSolution EvaluateSolution(ICurve3d curve, Point3d point, ParameterInterval parameters)
    {
        var location = curve.EvaluateJet(parameters.Min, SplineKnotSide.Right).Position;
        var distance = location.OffsetFrom(point).Length;
        if (!double.IsFinite(distance))
            throw new ArithmeticException("The curve-point distance exceeds the finite range.");
        return new(parameters, location, distance);
    }

    private static bool CollectStationary(ICurve3d curve, Point3d point, ParameterInterval domain, List<double> roots)
    {
        switch (curve)
        {
            case Line3d line:
                return LineRoots(line.Origin, line.Direction, point, domain, roots);
            case LineSegment3d segment:
                return LineRoots(segment.Start, segment.End.OffsetFrom(segment.Start), point, domain, roots);
            case Circle3d circle:
                return AngularRoots(circle.Frame, circle.Radius, circle.Radius, 0, 1, point, domain, roots);
            case CircularArc3d arc:
                return AngularRoots(arc.Circle.Frame, arc.Circle.Radius, arc.Circle.Radius, 0, 1, point, domain, roots);
            case Ellipse3d ellipse:
                return AngularRoots(ellipse.Frame, ellipse.XRadius, ellipse.YRadius, 0, 1, point, domain, roots);
            case EllipticalArc3d arc:
                return AngularRoots(arc.Ellipse.Frame, arc.Ellipse.XRadius, arc.Ellipse.YRadius,
                    arc.StartAngleRadians, arc.SweepRadians, point, domain, roots);
            case Parabola3d parabola:
                ParabolaRoots(parabola, point, domain, roots);
                return false;
            case Hyperbola3d hyperbola:
                HyperbolaRoots(hyperbola, point, domain, roots);
                return false;
            default:
                throw new NotSupportedException("The curve type has no analytic point solver.");
        }
    }

    private static bool LineRoots(Point3d origin, Vector3d direction, Point3d point, ParameterInterval domain, List<double> roots)
    {
        var scale = direction.MaximumMagnitude;
        if (scale == 0)
            return true;
        var offset = point.OffsetFrom(origin);
        if (!offset.IsFinite || !direction.IsFinite)
            throw new ArithmeticException("The line and target displacement must be representable.");
        var relative = direction.Divide(scale);
        var offsetScale = offset.MaximumMagnitude;
        var projection = offsetScale == 0 ? 0 : offset.Divide(offsetScale).Dot(relative) / relative.LengthSquared;
        var scaleRatio = offsetScale / scale;
        var parameter = scaleRatio > 0 && double.IsFinite(scaleRatio)
            ? projection * scaleRatio : projection * offsetScale / scale;
        if (domain.Min <= parameter && parameter <= domain.Max)
            roots.Add(parameter);
        return false;
    }

    private static bool AngularRoots(Frame3d frame, double a, double b, double angleAtZero, double rate,
        Point3d point, ParameterInterval domain, List<double> roots)
    {
        if (rate == 0 || (a == 0 && b == 0))
            return true;
        var (x, y) = LocalCoordinates(frame, point);
        if (a == b && x == 0 && y == 0)
            return true;
        var startAngle = angleAtZero + rate * domain.Min;
        var (sinStart, cosStart) = Math.SinCos(startAngle);
        var phase = Math.Atan2(sinStart, cosStart);
        var sweep = Math.Abs(rate) * domain.Length;

        if (a == b)
        {
            var angle = Math.Atan2(y, x);
            AddAngle(angle);
            AddAngle(angle + Math.PI);
            return false;
        }

        // Use the tangent half-angle substitution on each quadrant.
        // Rotating the coordinates keeps the four root searches in [0, 1].
        Span<double> polynomial = stackalloc double[5];
        Span<double> values = stackalloc double[8];
        for (var quadrant = 0; quadrant < 4; quadrant++)
        {
            var (aa, bb, ax, by) = NormalizedProducts(a, b, x, y);
            var difference = bb - aa;
            polynomial[0] = -by;
            polynomial[1] = 2 * (difference + ax);
            polynomial[2] = 0;
            polynomial[3] = 2 * (ax - difference);
            polynomial[4] = by;
            var count = PolynomialRoots.IsolateBounded(polynomial, 0, 1, values);
            for (var i = 0; i < count; i++)
            {
                var angle = values[i] == 1 ? (quadrant + 1) * (Math.PI * .5)
                    : quadrant * (Math.PI * .5) + 2 * Math.Atan(values[i]);
                AddAngle(angle);
            }
            (a, b, x, y) = (b, a, y, -x);
        }
        return false;

        void AddAngle(double angle)
        {
            var offset = ((angle - phase) * Math.Sign(rate)) % Math.Tau;
            if (offset < 0)
                offset += Math.Tau;
            if (offset > Math.Tau - AngleRoundoff)
                offset = 0;
            if (offset <= AngleRoundoff)
            {
                roots.Add(domain.Min);
                if (sweep >= Math.Tau - AngleRoundoff)
                    roots.Add(domain.Max);
            }
            else if (Math.Abs(offset - sweep) <= AngleRoundoff)
            {
                roots.Add(domain.Max);
            }
            else if (offset < sweep)
            {
                roots.Add(Math.Clamp(domain.Min + offset / Math.Abs(rate), domain.Min, domain.Max));
            }
        }
    }

    private static void ParabolaRoots(Parabola3d curve, Point3d point, ParameterInterval domain, List<double> roots)
    {
        var (x, y) = LocalCoordinates(curve.Frame, point);
        var scale = Math.Max(curve.FocalDistance, Math.Max(Math.Abs(x), Math.Abs(y)));
        var focus = curve.FocalDistance / scale;
        Span<double> coefficients = [-y / scale, 2 * focus - x / scale, 0, focus];
        Span<double> values = stackalloc double[8];
        var count = PolynomialRoots.IsolateBounded(coefficients, domain.Min, domain.Max, values);
        foreach (var root in values[..count])
            roots.Add(root);
    }

    private static void HyperbolaRoots(Hyperbola3d curve, Point3d point, ParameterInterval domain, List<double> roots)
    {
        var (x, y) = LocalCoordinates(curve.Frame, point);
        var (aa, bb, ax, by) = NormalizedProducts(curve.SemiAxis, curve.SemiImaginaryAxis, x, y);
        var sum = aa + bb;
        if (domain.Max >= 0)
            AddHyperbolaRoots(sum, ax, by, Math.Max(0, domain.Min), domain.Max, 1, domain, roots);
        if (domain.Min < 0)
            AddHyperbolaRoots(sum, ax, -by, Math.Max(0, -domain.Max), -domain.Min, -1, domain, roots);
    }

    private static void AddHyperbolaRoots(double sum, double ax, double by, double min, double max, int sign,
        ParameterInterval domain, List<double> roots)
    {
        // With z = exp(-abs(t)), the stationarity equation on each half-branch is quartic in z.
        Span<double> coefficients = [sum, -2 * (ax + by), 0, 2 * (ax - by), -sum];
        Span<double> values = stackalloc double[8];
        var lower = Math.Exp(-max);
        var upper = Math.Exp(-min);
        var count = PolynomialRoots.IsolateBounded(coefficients, lower, upper, values);
        foreach (var root in values[..count])
        {
            if (root > 0)
            {
                var parameter = root == lower ? max : root == upper ? min : -Math.Log(root);
                roots.Add(Math.Clamp(sign * parameter, domain.Min, domain.Max));
            }
        }
    }

    private static Point2d LocalCoordinates(Frame3d frame, Point3d point)
    {
        var local = frame.DropToPlane(point);
        if (!double.IsFinite(local.X) || !double.IsFinite(local.Y))
            throw new ArithmeticException("The target's local conic coordinates exceed the finite range.");
        return local;
    }

    private static (double AA, double BB, double AX, double BY) NormalizedProducts(double a, double b, double x, double y)
    {
        var axisScale = Math.Max(a, b);
        var scale = Math.Max(axisScale, Math.Max(Math.Abs(x), Math.Abs(y)));
        var na = a / axisScale;
        var nb = b / axisScale;
        return (na * (a / scale), nb * (b / scale), na * (x / scale), nb * (y / scale));
    }
}
