// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the constructions and arc-length budgets in solidcore/src/geom/datum/curve.rs.

namespace TedToolkit.Geometry;

/// <summary>A curve and the increasing parameter limits used in a datum query.</summary>
/// <param name="Curve">The curve in its original parameterization.</param>
/// <param name="Start">The finite start parameter.</param>
/// <param name="End">The finite end parameter.</param>
public readonly record struct DatumCurveSpan(ICurve3d Curve, double Start, double End);

/// <summary>A location on a curve with its forward unit tangent and positional error bound.</summary>
/// <param name="Point">The evaluated location.</param>
/// <param name="Tangent">The unit tangent in the direction of increasing parameters.</param>
/// <param name="ErrorBound">The bound in model units on the station's arc-length error and the position's evaluation roundoff.</param>
public readonly record struct CurveDatumLocation(Point3d Point, Vector3d Tangent, double ErrorBound);

/// <summary>Reads exact supports and locates points by arc length on spatial curves.</summary>
public static class DatumCurveQueries
{
    /// <summary>Reads a curve's directed line, or certifies its spline control hull within the model tolerance of its chord.</summary>
    /// <exception cref="ArgumentException">A line endpoint or projected spline control is invalid.</exception>
    /// <exception cref="DatumConstructionException">A line has no direction, or the curve has no certified straight support.</exception>
    public static Line3d GetLine(ICurve3d curve, DatumTolerances? tolerances = null)
    {
        ArgumentNullException.ThrowIfNull(curve);
        var tolerance = (tolerances ?? DatumTolerances.Default).Linear;
        switch (curve)
        {
            case Line3d line:
                return ReadLine(line.Origin, line.Direction, tolerance);
            case LineSegment3d segment:
                CheckFinite(segment.End);
                return ReadLine(segment.Start, segment.End.OffsetFrom(segment.Start), tolerance);
            case BSplineCurve spline:
                return StraightSpline(spline.ControlPoints, tolerance);
            case HomogeneousBSplineCurve spline:
                var controls = spline.ControlPoints;
                var points = new Point3d[controls.Length];
                for (var index = 0; index < controls.Length; index++)
                {
                    if (!(controls[index].Weight > 0) || !controls[index].TryGetCartesianPoint(out points[index]))
                        throw new ArgumentException("The homogeneous controls need finite points and positive weights.", nameof(curve));
                }
                return StraightSpline(points, tolerance);
            default:
                throw new DatumConstructionException(DatumFailure.NotStraight, "The curve has no certified straight support.");
        }
    }

    /// <summary>Reads the oriented circle represented by an exact circle or circular arc.</summary>
    /// <exception cref="ArgumentException">The circle has an invalid center or radius.</exception>
    /// <exception cref="DatumConstructionException">The curve has no exact circle or the circle has no normal.</exception>
    public static Circle3d GetCircle(ICurve3d curve)
    {
        ArgumentNullException.ThrowIfNull(curve);
        var circle = curve switch
        {
            Circle3d exact => exact,
            CircularArc3d arc => arc.Circle,
            _ => throw new DatumConstructionException(DatumFailure.NotCircular, "The curve has no exact circle definition."),
        };
        CheckFinite(circle.Center);
        if (!(circle.Radius > 0 && double.IsFinite(circle.Radius)))
            throw new ArgumentException("A datum circle requires a positive finite radius.", nameof(curve));
        _ = Unit(circle.Frame.ZAxis);
        return circle;
    }

    /// <summary>Locates a fraction of the arc length between two parameters, measured from the start.</summary>
    /// <remarks>Lines and circles are evaluated in closed form. Other curves require a length enclosure within the linear tolerance.</remarks>
    /// <exception cref="ArgumentException">The fraction or the increasing finite parameter range is invalid.</exception>
    /// <exception cref="DatumConstructionException">The fraction is outside [0, 1], the direction is undefined, or the available tolerance cannot certify a location.</exception>
    /// <exception cref="NotSupportedException">The curve representation cannot supply a length certificate.</exception>
    public static CurveDatumLocation GetPointAtFraction(DatumCurveSpan span, double fraction,
        DatumTolerances? tolerances = null, CancellationToken cancellationToken = default)
    {
        CheckFraction(fraction);
        var tolerance = (tolerances ?? DatumTolerances.Default).Linear;
        return PointWithin(span, fraction, tolerance, tolerance, cancellationToken);
    }

    /// <summary>Locates a fraction of the total arc length of a head-to-tail chain, measured from its first piece.</summary>
    /// <remarks>Successive endpoints must meet within the linear tolerance. At an exact station tie the earlier piece supplies the tangent.</remarks>
    /// <exception cref="ArgumentException">The chain is empty, or a fraction or parameter range is invalid.</exception>
    /// <exception cref="DatumConstructionException">A chain gap, insufficient precision, or a missing tangent prevents a certified answer.</exception>
    /// <exception cref="NotSupportedException">A piece cannot supply a length certificate.</exception>
    public static CurveDatumLocation GetPointAtFraction(ReadOnlySpan<DatumCurveSpan> spans, double fraction,
        DatumTolerances? tolerances = null, CancellationToken cancellationToken = default)
    {
        CheckFraction(fraction);
        if (spans.IsEmpty)
            throw new ArgumentException("The curve chain must have at least one piece.", nameof(spans));
        var budget = (tolerances ?? DatumTolerances.Default).Linear;
        var brackets = new CurveLengthBounds[spans.Length];
        var totalLower = 0d;
        var totalUpper = 0d;
        Point3d? previous = null;
        for (var index = 0; index < spans.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var piece = Prepare(spans[index]);
            var start = CurveParameterEvaluation.ReadFirst(piece.Curve, piece.Start).Position;
            if (previous is { } end && start.OffsetFrom(end).Length > budget)
                throw new DatumConstructionException(DatumFailure.ChainNotConnected,
                    "The curve pieces are separated by more than the linear tolerance.", afterPiece: index - 1);
            previous = CurveParameterEvaluation.ReadFirst(piece.Curve, piece.End).Position;
            brackets[index] = ReadLength(piece, budget / (4 * (double)spans.Length), cancellationToken);
            totalLower += brackets[index].Lower;
            totalUpper += brackets[index].Upper;
        }
        if (totalUpper <= budget)
            throw NoDirection();

        var target = fraction * Midpoint(totalLower, totalUpper);
        var slack = fraction * HalfWidth(totalLower, totalUpper);
        var rounding = Gamma(spans.Length + 6d) * totalUpper;
        var before = 0d;
        var prior = 0d;
        for (var index = 0; index < spans.Length; index++)
        {
            var length = brackets[index];
            var middle = Midpoint(length.Lower, length.Upper);
            var halfWidth = HalfWidth(length.Lower, length.Upper);
            if (target > before + middle && index < spans.Length - 1)
            {
                before += middle;
                prior += halfWidth;
                continue;
            }

            var carried = prior + slack + halfWidth + rounding;
            if (!(carried < budget))
                throw BelowFloor(budget, carried);
            var local = middle > 0 ? Math.Clamp(target - before, 0, middle) / middle : 0;
            try
            {
                var location = PointWithin(spans[index], local, budget - carried, budget, cancellationToken);
                var bound = carried + location.ErrorBound;
                return bound <= budget ? location with { ErrorBound = bound } : throw BelowFloor(budget, bound);
            }
            catch (DatumConstructionException error) when (error.Reason == DatumFailure.LengthBelowFloor &&
                error.RequestedAccuracy == budget - carried && error.ReachedBound is { } bound)
            {
                throw BelowFloor(budget, carried + bound);
            }
        }
        throw new InvalidOperationException("The cumulative curve length did not select a piece.");
    }

    private static Line3d ReadLine(Point3d origin, Vector3d direction, double tolerance)
    {
        CheckFinite(origin);
        if (!double.IsFinite(direction.MaximumMagnitude))
            throw new ArgumentException("The line direction must be finite.");
        if (direction.Length <= tolerance)
            throw NoDirection();
        return new(origin, Unit(direction));
    }

    private static Line3d StraightSpline(ReadOnlySpan<Point3d> controls, double tolerance)
    {
        var chord = new Line3d(controls[0], controls[^1].OffsetFrom(controls[0]));
        if (chord.Direction.Length > tolerance)
        {
            foreach (var point in controls)
                if (chord.ClosestPointTo(point).Distance > tolerance)
                    throw NotStraight();
            return new(chord.Origin, Unit(chord.Direction));
        }
        throw NotStraight();
    }

    private static CurveDatumLocation PointWithin(DatumCurveSpan input, double fraction, double budget,
        double linear, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var span = Prepare(input);
        var start = span.Start;
        var end = span.End;
        var parameter = start + fraction * (end - start);
        if (span.Curve is LineSegment3d segment)
        {
            CheckFinite(segment.End);
            var line = ReadLine(segment.Start, segment.End.OffsetFrom(segment.Start), linear);
            return new(segment.Evaluate(parameter), line.Direction, Gamma(6) * (Magnitude(segment.Start) + Magnitude(segment.End)));
        }
        if (span.Curve is Line3d infinite)
        {
            var line = ReadLine(infinite.Origin, infinite.Direction, linear);
            var scale = Magnitude(infinite.Origin) + Math.Max(Math.Abs(start), Math.Abs(end)) * infinite.Direction.MaximumMagnitude;
            return new(infinite.Evaluate(parameter), line.Direction, Gamma(6) * scale);
        }
        if (span.Curve is Circle3d or CircularArc3d)
        {
            var circle = GetCircle(span.Curve);
            var (sin, cos) = Math.SinCos(parameter);
            var tangent = Unit(circle.Frame.YAxis.Scale(cos).Subtract(circle.Frame.XAxis.Scale(sin)));
            return new(circle.Evaluate(parameter), tangent, Gamma(10) * (Magnitude(circle.Center) + circle.Radius));
        }

        var whole = ReadLength(span, budget / 4, cancellationToken);
        if (whole.Upper <= linear)
            throw NoDirection();
        if (fraction is 0 or 1)
            return ReadLocation(span.Curve, fraction == 0 ? start : end, 0, budget);
        var target = fraction * Midpoint(whole.Lower, whole.Upper);
        var slack = (new RoundedInterval(whole.Lower, whole.Upper) * fraction - target).Magnitude;
        if (slack >= budget)
            throw BelowFloor(budget, slack);
        var (station, displacement) = EncloseStation(span, target, budget / 2, cancellationToken);
        return ReadLocation(span.Curve, station, displacement + slack, budget);
    }

    private static (double Parameter, double Error) EncloseStation(DatumCurveSpan span, double target, double accuracy,
        CancellationToken cancellationToken)
    {
        var share = accuracy / 8;
        var whole = ReadLength(span, share, cancellationToken);
        if (whole.Upper < target)
            return (span.End, 0);

        // Prove the two inequalities separately so an uncertain prefix can straddle the station.
        var prefixes = new Dictionary<double, CurveLengthBounds>();
        var near = FindLimit(useUpper: true);
        var far = FindLimit(useUpper: false);
        var middle = Midpoint(near, far);
        var left = ReadLength(span with { Start = Math.Min(near, middle), End = Math.Max(near, middle) }, share, cancellationToken);
        var right = ReadLength(span with { Start = Math.Min(far, middle), End = Math.Max(far, middle) }, share, cancellationToken);
        return (middle, Math.Max(left.Upper, right.Upper));

        double FindLimit(bool useUpper)
        {
            var low = span.Start;
            var high = span.End;
            var lowLength = 0d;
            var highLength = useUpper ? whole.Upper : whole.Lower;
            if (useUpper && highLength <= target)
                return high;
            while (highLength - lowLength > share)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var sample = Midpoint(low, high);
                if (sample == low || sample == high)
                    throw Unsolved();
                if (!prefixes.TryGetValue(sample, out var prefix))
                {
                    prefix = ReadLength(span with { End = sample }, share, cancellationToken);
                    prefixes.Add(sample, prefix);
                }
                var length = useUpper ? prefix.Upper : prefix.Lower;
                if (length < target || (useUpper && length == target))
                {
                    low = sample;
                    lowLength = length;
                }
                else
                {
                    high = sample;
                    highLength = length;
                }
            }
            return useUpper ? low : high;
        }
    }

    private static CurveDatumLocation ReadLocation(ICurve3d curve, double parameter, double displacement, double budget)
    {
        var jet = CurveParameterEvaluation.ReadFirst(curve, parameter);
        if (!CertifiedCurveSegments.TryGetPoint(curve, parameter, SplineKnotSide.Right, out var exact))
            throw new NotSupportedException("The curve position has no finite certificate.");
        var bound = Math.BitIncrement(displacement + (exact - new RoundedVector3d(jet.Position)).ScaledLength().High);
        if (bound > budget)
            throw BelowFloor(budget, bound);
        return new(jet.Position, Unit(jet.FirstDerivative), bound);
    }

    private static DatumCurveSpan Prepare(DatumCurveSpan span)
    {
        ArgumentNullException.ThrowIfNull(span.Curve);
        if (!(double.IsFinite(span.Start) && double.IsFinite(span.End) && span.Start < span.End &&
            double.IsFinite(span.End - span.Start)))
            throw new ArgumentException("The parameter range must be finite and increasing.", nameof(span));
        if (span.Curve is HomogeneousBSplineCurve rational)
        {
            foreach (var control in rational.ControlPoints)
                if (!(control.Weight > 0))
                    throw new ArgumentException("Arc-length datum splines require positive weights.", nameof(span));
        }
        if (span.Curve is BSplineCurve { Degree: 0 } or HomogeneousBSplineCurve { Degree: 0 })
            throw new ArgumentException("Arc-length datum splines require a positive degree.", nameof(span));
        if (span.Curve is Ellipse3d ellipse && (span.Start < 0 || span.End > Math.Tau))
            return new(new EllipticalArc3d(ellipse, span.Start, span.End - span.Start), 0, 1);
        return span;
    }

    private static CurveLengthBounds ReadLength(DatumCurveSpan span, double width, CancellationToken cancellationToken)
    {
        if (!CurveLength.TryReadStationLength(span.Curve, span.Start, span.End, width, cancellationToken, out var bounds))
            throw new NotSupportedException("The curve representation cannot supply a finite length certificate.");
        return bounds;
    }

    private static void CheckFraction(double fraction)
    {
        if (!double.IsFinite(fraction))
            throw new ArgumentOutOfRangeException(nameof(fraction), "The fraction must be finite.");
        if (fraction < 0 || fraction > 1)
            throw new DatumConstructionException(DatumFailure.PastEnd, "The fraction must be within the closed unit interval.",
                fraction: fraction);
    }

    private static void CheckFinite(Point3d point)
    {
        if (!point.IsFinite)
            throw new ArgumentException("The curve requires finite coordinates.");
    }

    private static double Midpoint(double lower, double upper) => lower + (upper - lower) / 2;
    private static double HalfWidth(double lower, double upper) => (upper - lower) / 2;
    private static double Magnitude(Point3d point) => Math.Max(Math.Abs(point.X), Math.Max(Math.Abs(point.Y), Math.Abs(point.Z)));

    private static double Gamma(double operations)
    {
        var accumulated = operations * 1.1102230246251565e-16;
        return accumulated / (1 - accumulated);
    }

    private static Vector3d Unit(Vector3d direction) => direction.TryNormalizeDirection(out var unit) ? unit : throw NoDirection();

    private static DatumConstructionException NoDirection() =>
        new(DatumFailure.NoDirection, "The curve does not determine a direction.");

    private static DatumConstructionException NotStraight() =>
        new(DatumFailure.NotStraight, "The spline controls do not certify a straight support.");

    private static DatumConstructionException Unsolved() =>
        new(DatumFailure.ArcLengthNotSolved, "No representable parameter encloses the requested arc-length station.");

    private static DatumConstructionException BelowFloor(double requested, double reached) =>
        new(DatumFailure.LengthBelowFloor, "The available arc-length enclosure exceeds the requested accuracy.",
            requestedAccuracy: requested, reachedBound: reached);
}
