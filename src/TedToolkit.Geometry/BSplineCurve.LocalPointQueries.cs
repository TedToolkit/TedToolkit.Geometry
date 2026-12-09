// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the seeded SmCurve::LocalPointSolve operations in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    private const double LocalPointZero = 1e-12;

    /// <summary>Finds a curve-point solution by iterating from an initial parameter.</summary>
    /// <param name="point">The finite target in model space.</param>
    /// <param name="initialParameter">A finite starting parameter, clamped to the search interval.</param>
    /// <param name="options">The objective and its distance tolerances and limits.</param>
    /// <param name="interval">A closed subinterval of the active spline domain, or null for the whole domain.</param>
    /// <returns>The accepted point and knot side, or null when the local solve finds no qualifying solution.</returns>
    /// <remarks>
    /// Closest and farthest searches can finish at a bound. A normal search requires stationarity.
    /// Intersection requires a local drop within the distance tolerance, and an at-distance search aims for
    /// the prescribed Euclidean distance. A seed which already satisfies the objective can be returned.
    /// Use a global point search when all branches or an interval of solutions are needed.
    /// </remarks>
    /// <exception cref="ArgumentException">The target is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The seed, interval, or options are invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry cannot be evaluated at the available precision.</exception>
    public CurvePointSolution? SolveLocalPoint(Point3d point, double initialParameter, CurvePointSearchOptions options = default,
        ParameterInterval? interval = null)
    {
        var domain = AnalyticCurvePointQueries.ValidateSearch(this, point, options, interval);
        if (!double.IsFinite(initialParameter))
            throw new ArgumentOutOfRangeException(nameof(initialParameter));
        var seed = domain.Clamp(initialParameter);
        if (options.Query != CurvePointQuery.AtDistance)
            return SolveLocalPointExtremum(this, point, seed, options, domain);

        var metric = new PointQueryMetric(point);
        if (domain.Length != 0)
            return SolveLocalPointAtDistance(metric, seed, domain, options);
        var fixedPoint = SamplePointQuery(metric, seed, LocalPointSide(seed, domain));
        return AnalyticCurvePointQueries.MeetsDistanceLimit(fixedPoint.Distance, options) ? fixedPoint : null;
    }

    internal static CurvePointSolution? SolveLocalPointExtremum(ICurve3d curve, Point3d target, double seed,
        CurvePointSearchOptions options, ParameterInterval domain)
    {
        if (domain.Length == 0)
            return AcceptedPoint(seed);

        var scale = 0.0;
        var local = new LocalSolver1d(EvaluateSlope);
        var result = local.Solve(seed, 1e-8, domain);
        if (!result.HasSolution && (result.Outcome != LocalSolveOutcome.OutOfBounds || options.Query == CurvePointQuery.Normal))
            return null;
        return AcceptedPoint(result.Parameter);

        CurvePointSolution? AcceptedPoint(double parameter)
        {
            var side = GetLocalPointSide(curve, parameter, domain);
            var point = curve switch
            {
                BSplineCurve spline => spline.Evaluate(parameter, side),
                CurveOnSurface embedded => embedded.EvaluateFitBoundary(parameter, side).Point,
                _ => curve.EvaluateJet(parameter, side).Position,
            };
            var gap = point.OffsetFrom(target);
            var distance = gap.Length;
            if (!double.IsFinite(distance))
                throw new ArithmeticException("The curve-point distance exceeds the finite range.");
            if (options.Query == CurvePointQuery.Normal &&
                !IsLocalOrthogonal(gap, GetLocalPointJet(curve, parameter, side, stabilizeOffsetTangent: true).Tangent, 1e-8))
                return null;
            return AnalyticCurvePointQueries.MeetsDistanceLimit(distance, options)
                ? new CurvePointSolution(new(parameter), point, distance) { Side = side }
                : null;
        }

        bool EvaluateSlope(double parameter, bool signalErrors, out LocalFunctionSample sample)
        {
            var (position, tangent, second) = GetLocalPointJet(curve, parameter, GetLocalPointSide(curve, parameter, domain),
                stabilizeOffsetTangent: true);
            var gap = position.OffsetFrom(target);
            if (scale == 0)
            {
                scale = 1;
                var speed = tangent.Length;
                while (speed > 100 && double.IsFinite(speed))
                {
                    speed /= 10;
                    scale *= 10;
                }
            }
            gap = gap.Divide(scale);
            tangent = tangent.Divide(scale);
            second = second.Divide(scale);
            var speedSquared = tangent.LengthSquared;
            var slope = gap.Dot(tangent);
            var curvature = speedSquared + Math.Max(gap.Dot(second), -.95 * speedSquared);
            var farthest = options.Query == CurvePointQuery.Farthest;
            var coincident = gap.Length < LocalPointZero;
            sample = new(slope, farthest ? -curvature : curvature,
                coincident || IsLocalOrthogonal(gap, tangent, LocalPointZero));
            if (tangent == default)
            {
                var constant = curve switch
                {
                    BSplineCurve spline => spline.ControlPoints.IndexOfAnyExcept(spline.ControlPoints[0]) < 0,
                    CurveOnSurface embedded => embedded.HasConstantPointDropGeometry,
                    LineSegment3d segment => segment.Start == segment.End,
                    _ => false,
                };
                sample = new(0, 0, constant);
                return constant;
            }
            return !farthest || !coincident;
        }
    }

    /// <summary>Finds a nearby stationary approach to a supporting line or forward ray.</summary>
    /// <param name="origin">The finite point at zero longitudinal distance.</param>
    /// <param name="direction">The finite nonzero direction, normalized for distance measurements.</param>
    /// <param name="initialParameter">A finite starting parameter, clamped to the search interval.</param>
    /// <param name="options">The line or ray objective and its distance tolerance and bound.</param>
    /// <param name="interval">A closed subinterval of the active spline domain, or null for the whole domain.</param>
    /// <returns>The accepted point, or null when the local branch fails the constraints.</returns>
    /// <remarks>
    /// The seed selects a branch by local iteration on transverse separation.
    /// The result is a single point even when the supporting line is parallel to the local span.
    /// </remarks>
    /// <exception cref="ArgumentException">The origin or direction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The seed, interval, or options are invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry cannot be evaluated at the available precision.</exception>
    public DirectedPointSolution? SolveLocalSpatialDirectedPoint(Point3d origin, Vector3d direction, double initialParameter,
        SpatialDirectedPointSearchOptions options = default, ParameterInterval? interval = null)
    {
        var (domain, transverse) = ValidateSpatialPointSearch(origin, direction, options, interval);
        if (!double.IsFinite(initialParameter))
            throw new ArgumentOutOfRangeException(nameof(initialParameter));
        var local = new LocalSolver1d(EvaluateProjectedSlope);
        var result = local.Solve(initialParameter, 1e-6, domain, desiredAccuracy: LocalPointZero * LocalPointZero);
        return result.HasSolution
            ? SampleSpatialApproach(result.Parameter, LocalPointSide(result.Parameter, domain), transverse, options)
            : null;

        bool EvaluateProjectedSlope(double parameter, bool signalErrors, out LocalFunctionSample sample)
        {
            Span<Vector3d> derivatives = stackalloc Vector3d[2];
            var point = EvaluateDerivatives(parameter, derivatives, LocalPointSide(parameter, domain));
            var offset = transverse.Offset(point);
            var tangent = transverse.Measure(LocalPointTangent(parameter, point, derivatives));
            var speed = tangent.Length;
            if (!(speed > LocalPointZero))
            {
                sample = new(0, 0);
                return offset.IsFinite && tangent.IsFinite;
            }
            var unit = tangent.Divide(speed);
            var second = transverse.Measure(derivatives[1]);
            var derivativeOfUnitTangent = second.Subtract(unit.Scale(unit.Dot(second))).Divide(speed);
            sample = new(unit.Dot(offset), speed + derivativeOfUnitTangent.Dot(offset),
                offset.Length < 10 * LocalPointZero || IsLocalOrthogonal(offset, unit, LocalPointZero));
            return true;
        }
    }

    private CurvePointSolution? SolveLocalPointAtDistance(PointQueryMetric metric, double seed, ParameterInterval domain,
        CurvePointSearchOptions options)
    {
        var initial = SamplePointQuery(metric, seed, LocalPointSide(seed, domain));
        if (Math.Abs(initial.Distance - options.TargetDistance) <= 8 * PointQueryRoundoff * Math.Max(initial.Distance, options.TargetDistance))
            return initial;
        var magnitude = Math.Max(initial.Distance, options.TargetDistance);
        var scale = magnitude is < 1e-6 or > 1e6 ? magnitude : 1;
        var radius = options.TargetDistance / scale;
        var bounds = new ParameterDomain([domain, ParameterInterval.Unbounded, ParameterInterval.Unbounded, ParameterInterval.Unbounded]);
        var local = new LocalSolverNd(EvaluateDistance, bounds);
        Span<double> solved = stackalloc double[4];
        var result = local.Solve([seed, .1, .1, .1], LocalPointZero, solved);
        if (!result.HasSolution || !domain.Contains(solved[0]))
            return null;

        var parameter = solved[0];
        var candidate = SamplePointQuery(metric, parameter, LocalPointSide(parameter, domain));
        // Clear any additional roundoff introduced by the three auxiliary coordinates.
        for (var i = 0; i < 8 && !AnalyticCurvePointQueries.MeetsDistanceLimit(candidate.Distance, options); i++)
        {
            var (_, tangent) = EvaluateWithDerivative(parameter, candidate.Side);
            var gap = metric.Offset(candidate.Point);
            if (!gap.TryNormalizeDirection(out var unit))
                break;
            var next = parameter - (candidate.Distance - options.TargetDistance) / unit.Dot(tangent);
            if (!double.IsFinite(next) || !domain.Contains(next) || next == parameter)
                break;
            var refined = SamplePointQuery(metric, next, LocalPointSide(next, domain));
            if (Math.Abs(refined.Distance - options.TargetDistance) >= Math.Abs(candidate.Distance - options.TargetDistance))
                break;
            (parameter, candidate) = (next, refined);
        }
        // Evaluation may round the spatial point before the distance is measured.
        var coordinateScale = Math.Max(candidate.Point.MaximumMagnitude, metric.Target.MaximumMagnitude);
        var tolerance = options.DistanceTolerance + 8 * PointQueryRoundoff *
            Math.Max(coordinateScale, Math.Max(candidate.Distance, options.TargetDistance));
        return Math.Abs(candidate.Distance - options.TargetDistance) <= tolerance ? candidate : null;

        bool EvaluateDistance(ReadOnlySpan<double> values, Span<double> equations, DenseMatrix? jacobian,
            ParameterDomain? _, out LocalSystemEvaluation evaluation)
        {
            evaluation = default;
            var parameter = values[0];
            if (!domain.Contains(parameter))
                return false;
            var (position, first) = EvaluateWithDerivative(parameter, LocalPointSide(parameter, domain));
            var tangent = first.Divide(scale);
            var gap = metric.Offset(position).Divide(scale);
            equations[0] = gap.X * gap.X - values[1];
            equations[1] = gap.Y * gap.Y - values[2];
            equations[2] = gap.Z * gap.Z - values[3];
            equations[3] = values[1] + values[2] + values[3] - radius * radius;
            if (jacobian is not null)
            {
                jacobian[0, 0] = 2 * gap.X * tangent.X;
                jacobian[1, 0] = 2 * gap.Y * tangent.Y;
                jacobian[2, 0] = 2 * gap.Z * tangent.Z;
                for (var i = 1; i <= 3; i++)
                {
                    for (var row = 0; row < 3; row++)
                        jacobian[row, i] = row == i - 1 ? -1 : 0;
                    jacobian[3, i] = 1;
                }
                jacobian[3, 0] = 0;
            }
            return tangent.IsFinite;
        }
    }

    internal static (Point3d Point, Vector3d Tangent, Vector3d Second) GetLocalPointJet(ICurve3d curve, double parameter,
        SplineKnotSide side, bool stabilizeOffsetTangent = false)
    {
        if (curve is CurveOnSurface embedded)
            return embedded.EvaluatePointDropJet(parameter, side);
        if (curve is BSplineCurve spline)
        {
            Span<Vector3d> derivatives = stackalloc Vector3d[2];
            var point = spline.EvaluateDerivatives(parameter, derivatives, side);
            return (point, spline.LocalPointTangent(parameter, point, derivatives), derivatives[1]);
        }

        var jet = curve.EvaluateJet(parameter, side);
        var tangent = jet.FirstDerivative;
        if (stabilizeOffsetTangent && curve is OffsetCurve3d offset)
        {
            // SolidCore's OffsetCurve::evaluate uses the base parameter to orient the optional tangent.
            var midpoint = offset.DomainStart + offset.Domain.Length * .5;
            var pastSourceMidpoint = offset.IsReversed ? parameter < midpoint : parameter > midpoint;
            tangent = StabilizeLocalPointTangent(jet.Position, tangent, jet.SecondDerivative, pastSourceMidpoint);
        }
        return (jet.Position, tangent, jet.SecondDerivative);
    }

    private Vector3d LocalPointTangent(double parameter, Point3d point, ReadOnlySpan<Vector3d> derivatives) =>
        StabilizeLocalPointTangent(point, derivatives[0], derivatives[1],
            parameter > DomainStart + (DomainEnd - DomainStart) * .5);

    private static Vector3d StabilizeLocalPointTangent(Point3d point, Vector3d tangent, Vector3d second,
        bool pastMidpoint)
    {
        var minimumSpeed = 1.1 * LocalPointZero * (1 + point.MaximumMagnitude);
        if (tangent.Length >= minimumSpeed || second.Length <= minimumSpeed || !second.TryNormalizeDirection(out var unit))
            return tangent;
        return unit.Scale(pastMidpoint ? -minimumSpeed : minimumSpeed);
    }

    private static bool IsLocalOrthogonal(Vector3d gap, Vector3d tangent, double tolerance) =>
        !gap.TryNormalizeDirection(out var direction) || !tangent.TryNormalizeDirection(out var unit) ||
        Math.Abs(direction.Dot(unit)) < tolerance;

    private SplineKnotSide LocalPointSide(double parameter, ParameterInterval domain) => GetLocalPointSide(this, parameter, domain);

    private static SplineKnotSide GetLocalPointSide(ICurve3d curve, double parameter, ParameterInterval domain) =>
        parameter == curve.DomainEnd || (domain.Length > 0 && parameter >= domain.Min + domain.Length * .5 && parameter != domain.Min)
            ? SplineKnotSide.Left
            : SplineKnotSide.Right;
}
