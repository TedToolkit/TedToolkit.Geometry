// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's nurbs/crv_geom.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>Specifies how a spline approximation or measurement tolerance is scaled.</summary>
public enum SplineCurveToleranceKind
{
    /// <summary>The tolerance is given in model units.</summary>
    Absolute,
    /// <summary>The tolerance is a fraction of the reference length specified by the operation.</summary>
    Relative,
}

/// <summary>The outcome of a closest-point search from a seed parameter.</summary>
public enum SplineClosestPointStatus
{
    /// <summary>The allowed number of evaluations was exhausted.</summary>
    IterationLimit,
    /// <summary>The search met a convergence criterion.</summary>
    Converged,
    /// <summary>The curve derivatives or a Newton step could not be resolved.</summary>
    NumericalFailure,
}

/// <summary>The best sample visited by a seeded closest-point search and its status.</summary>
/// <param name="Best">The nearest evaluated point, or null if no finite sample was found.</param>
/// <param name="Status">The reason the search stopped.</param>
public readonly record struct SplineClosestPointSearch(CurvePointSolution? Best, SplineClosestPointStatus Status);

/// <summary>A vertex sampled on a spline and its parameter.</summary>
/// <param name="Parameter">The parameter on the source spline.</param>
/// <param name="Point">The sampled model-space position.</param>
/// <param name="StartsPolyline">True for the first vertex and the right-hand limit at a positional jump.</param>
public readonly record struct SplinePolylineVertex(double Parameter, Point3d Point, bool StartsPolyline);

public sealed partial class BSplineCurve
{
    /// <summary>Searches for a nearby closest point by Newton iteration from a seed parameter.</summary>
    /// <param name="point">The finite target in model space.</param>
    /// <param name="initialParameter">The first parameter to evaluate in the closed active domain.</param>
    /// <param name="distanceTolerance">The nonnegative tolerance for coincidence and step length in model units.</param>
    /// <param name="cosineTolerance">The nonnegative absolute cosine tolerance for orthogonality, at most one.</param>
    /// <param name="maximumIterations">The nonnegative maximum number of curve evaluations.</param>
    /// <returns>The best visited sample and the convergence status.</returns>
    /// <remarks>
    /// This is a local search. Open curves clamp a step to the active domain. Curves with coincident endpoints can wrap.
    /// At an interior knot the search uses the span on the higher-parameter side.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">A parameter, tolerance, or count is outside its supported range.</exception>
    /// <exception cref="ArgumentException">The target is nonfinite.</exception>
    public SplineClosestPointSearch SearchClosestPointFrom(Point3d point, double initialParameter,
        double distanceTolerance, double cosineTolerance, int maximumIterations = 50)
    {
        if (!point.IsFinite)
            throw new ArgumentException("The target must be finite.", nameof(point));
        if (!(DomainStart <= initialParameter && initialParameter <= DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(initialParameter));
        if (!(distanceTolerance >= 0 && double.IsFinite(distanceTolerance)))
            throw new ArgumentOutOfRangeException(nameof(distanceTolerance));
        if (!(cosineTolerance >= 0 && cosineTolerance <= 1))
            throw new ArgumentOutOfRangeException(nameof(cosineTolerance));
        ArgumentOutOfRangeException.ThrowIfNegative(maximumIterations);
        if (maximumIterations == 0)
            return new(null, SplineClosestPointStatus.IterationLimit);

        CurvePointSolution? best = null;
        var parameter = initialParameter;
        var distanceLimit = ScaledNumber.From(distanceTolerance);
        var cosineLimit = ScaledNumber.From(cosineTolerance);
        var wrappedRejections = 0;
        Span<Vector3d> derivatives = stackalloc Vector3d[2];
        try
        {
            var closed = Evaluate(DomainStart) == Evaluate(DomainEnd);
            for (var i = 0; i < maximumIterations; i++)
            {
                var side = parameter == DomainEnd ? SplineKnotSide.Left : SplineKnotSide.Right;
                var position = EvaluateDerivatives(parameter, derivatives, side);
                var residual = ScaledVector3d.From(position.OffsetFrom(default)).Subtract(ScaledVector3d.From(point.OffsetFrom(default)));
                var distance = residual.Length;
                var finiteDistance = distance.ToDouble();
                if (!double.IsFinite(finiteDistance))
                    break;
                if (best is null || finiteDistance < best.Value.Distance)
                    best = new CurvePointSolution(new(parameter), position, finiteDistance) { Side = side };
                if (distance.MagnitudeWithin(distanceLimit))
                    return new(best, SplineClosestPointStatus.Converged);

                var tangent = ScaledVector3d.From(derivatives[0]);
                var speed = tangent.Length;
                if (speed.IsZero)
                    break;
                var slope = tangent.Dot(residual);
                var atBest = finiteDistance == best.Value.Distance;
                if (atBest && slope.MagnitudeWithin(speed.Multiply(distance).Multiply(cosineLimit)))
                    return new(best, SplineClosestPointStatus.Converged);

                var curvature = tangent.Dot(tangent).Add(ScaledVector3d.From(derivatives[1]).Dot(residual));
                if (curvature.IsZero)
                    break;
                var next = parameter - slope.Divide(curvature).ToDouble();
                if (!double.IsFinite(next))
                    break;
                if (closed && (next < DomainStart || next > DomainEnd))
                {
                    var width = DomainEnd - DomainStart;
                    var below = next < DomainStart;
                    var excess = below ? DomainStart - next : next - DomainEnd;
                    if (excess / width < 100)
                    {
                        var remainder = excess % width;
                        next = remainder == 0 ? (below ? DomainStart : DomainEnd) :
                            (below ? DomainEnd - remainder : DomainStart + remainder);
                        wrappedRejections = 0;
                    }
                    else if (wrappedRejections++ < 2)
                    {
                        next = parameter;
                    }
                    else
                    {
                        break;
                    }
                }
                else
                {
                    next = Math.Clamp(next, DomainStart, DomainEnd);
                    wrappedRejections = 0;
                }
                var change = ScaledNumber.From(next).Subtract(ScaledNumber.From(parameter));
                if (atBest && change.Multiply(speed).MagnitudeWithin(distanceLimit))
                    return new(best, SplineClosestPointStatus.Converged);
                parameter = next;
                if (i == maximumIterations - 1)
                    return new(best, SplineClosestPointStatus.IterationLimit);
            }
        }
        catch (ArithmeticException)
        {
            return new(best, SplineClosestPointStatus.NumericalFailure);
        }
        return new(best, SplineClosestPointStatus.NumericalFailure);
    }

    /// <summary>Measures spline arc length with an absolute or control-box-scaled accuracy.</summary>
    /// <param name="interval">The closed interval in the active domain.</param>
    /// <param name="tolerance">The finite positive accuracy for the integration.</param>
    /// <param name="kind">Relative accuracy scales by the diagonal of the clipped control polygon's bounding box.</param>
    /// <returns>The sum of the arc lengths inside the interval, excluding positional jumps at knots.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The interval, tolerance, or tolerance kind is invalid.</exception>
    /// <exception cref="ArithmeticException">The requested accuracy or length cannot be represented.</exception>
    public double GetArcLength(ParameterInterval interval, double tolerance, SplineCurveToleranceKind kind)
    {
        ValidateCurveGeometryTolerance(tolerance, kind);
        if (!(DomainStart <= interval.Min && interval.Min <= interval.Max && interval.Max <= DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(interval));
        if (interval.Min == interval.Max)
            return 0;
        if (kind == SplineCurveToleranceKind.Relative)
        {
            var controls = Extract(interval).ControlPoints;
            var bounds = new Bounds3d(controls[0]);
            foreach (var control in controls[1..])
                bounds = bounds.Include(control);
            if (bounds.Min == bounds.Max)
                return 0;
            var diagonal = ScaledVector3d.From(bounds.Max.OffsetFrom(default))
                .Subtract(ScaledVector3d.From(bounds.Min.OffsetFrom(default))).Length;
            tolerance = diagonal.Multiply(ScaledNumber.From(tolerance)).ToDouble();
            if (!(tolerance > 0 && double.IsFinite(tolerance)))
                throw new ArithmeticException("The control-box-scaled tolerance is outside the finite positive range.");
        }
        return MeasureArcLengthAbsolute(interval, tolerance);
    }

    /// <summary>Approximates the active spline with parameterized polylines.</summary>
    /// <param name="tolerance">The finite positive maximum distance from the curve to its approximating segments.</param>
    /// <param name="kind">Relative tolerance scales by the measured total arc length.</param>
    /// <returns>Vertices in parameter order, with a vertex at each distinct knot in the active domain.</returns>
    /// <remarks>Each continuous piece starts with a marked vertex. A positional jump has a separate vertex for each limit.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance or tolerance kind is invalid.</exception>
    /// <exception cref="ArithmeticException">Finite control bounds or the requested accuracy could not be resolved.</exception>
    public SplinePolylineVertex[] ApproximatePolyline(double tolerance, SplineCurveToleranceKind kind = SplineCurveToleranceKind.Absolute)
    {
        ValidateCurveGeometryTolerance(tolerance, kind);
        if (kind == SplineCurveToleranceKind.Relative)
        {
            tolerance *= GetArcLength();
            if (!double.IsFinite(tolerance))
                throw new ArithmeticException("The length-scaled tolerance exceeds the finite range.");
        }

        var range = new ParameterInterval(DomainStart, DomainEnd);
        if (!CertifiedCurveSegments.TryRead(this, range, reversed: false, subdivisionDepth: 0, out var nets))
            throw new ArithmeticException("Finite Bézier control bounds are required for polyline approximation.");
        var vertices = new List<SplinePolylineVertex>();
        var remainingSplits = 100_000;
        var net = 0;
        for (var span = Degree; span < _controlPoints.Length; span++)
        {
            var start = _knots[span];
            var end = _knots[span + 1];
            if (start == end)
                continue;
            var first = Evaluate(start, SplineKnotSide.Right);
            var last = Evaluate(end, SplineKnotSide.Left);
            if (vertices.Count == 0 || (HasPointQueryBreak(start) && vertices[^1].Point != first))
                vertices.Add(new(start, first, true));
            else
                first = vertices[^1].Point;

            if (net == nets.Count)
                throw new ArithmeticException("The active knot spans could not be enclosed individually.");
            var polygon = nets[net++];
            if (first != last || _controlPoints.AsSpan(span - Degree, Degree + 1).IndexOfAnyExcept(first) >= 0)
                AppendSegments(polygon, new(start, end), first, last, 0);
            else
                vertices.Add(new(end, last, false));
        }
        if (net != nets.Count)
            throw new ArithmeticException("The active knot spans could not be enclosed individually.");
        return vertices.ToArray();

        void AppendSegments(RoundedSplineControl[] polygon, ParameterInterval interval, Point3d first, Point3d last, int depth)
        {
            if (IsWithinPolylineChord(polygon, first, last, tolerance))
            {
                vertices.Add(new(interval.Max, last, false));
                return;
            }
            var middle = double.Lerp(interval.Min, interval.Max, .5);
            if (depth >= 64 || remainingSplits-- == 0 || !(interval.Min < middle && middle < interval.Max))
                throw new ArithmeticException("The polyline tolerance could not be met within the subdivision limit.");

            var center = Evaluate(middle);
            var fraction = ((RoundedInterval)middle - interval.Min) / ((RoundedInterval)interval.Max - interval.Min);
            var (left, right) = SplineControlNet.SplitBezier<RoundedSplineControl, RoundedInterval>(polygon, fraction,
                static (a, b, t) => RoundedSplineControl.Blend(a, b, t));
            AppendSegments(left, new(interval.Min, middle), first, center, depth + 1);
            AppendSegments(right, new(middle, interval.Max), center, last, depth + 1);
        }
    }

    private static bool IsWithinPolylineChord(RoundedSplineControl[] controls, Point3d first, Point3d last, double tolerance)
    {
        var origin = new RoundedVector3d(first);
        var chord = new RoundedVector3d(last) - origin;
        var direction = last.OffsetFrom(first);
        var hasDirection = direction.TryGetLengthAndDirection(out var length, out var unit) && double.IsFinite(length);
        foreach (var control in controls)
        {
            if (!(control.Weight.Low > 0))
                return false;
            var offset = control.Project() - origin;
            var fraction = hasDirection ? offset.Dot(new RoundedVector3d(unit)).Low / length : 0;
            var witness = double.IsNaN(fraction) ? 0 : Math.Clamp(fraction, 0, 1);
            // A rational span with positive weights stays in its projected control hull.
            // Distance to a finite line segment is convex, so control distance bounds also bound curve sag.
            if (!((offset - chord * witness).ScaledLength().High <= tolerance))
                return false;
        }
        return true;
    }

    private static void ValidateCurveGeometryTolerance(double tolerance, SplineCurveToleranceKind kind)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (kind is not (SplineCurveToleranceKind.Absolute or SplineCurveToleranceKind.Relative))
            throw new ArgumentOutOfRangeException(nameof(kind));
    }
}
