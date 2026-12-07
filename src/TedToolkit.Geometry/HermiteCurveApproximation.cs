// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts smooth_pieces, fourth, remainder, nodes and cubic in solidcore/src/develop/hermite.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Upper bounds on the magnitudes of the first four derivatives.</summary>
/// <param name="First">The first derivative bound.</param>
/// <param name="Second">The second derivative bound.</param>
/// <param name="Third">The third derivative bound.</param>
/// <param name="Fourth">The fourth derivative bound.</param>
public readonly record struct HermiteDerivativeBounds(double First, double Second, double Third, double Fourth)
{
    internal bool IsFinite => double.IsFinite(First) && double.IsFinite(Second) && double.IsFinite(Third) && double.IsFinite(Fourth);
    internal bool IsNonNegative => First >= 0 && Second >= 0 && Third >= 0 && Fourth >= 0;
}

/// <summary>A smooth interval of a spatial curve with derivative and position error bounds.</summary>
public sealed class HermiteSmoothSpan
{
    private readonly Func<double, (Point3d Point, Vector3d Derivative)> _evaluate;

    internal HermiteSmoothSpan(ParameterInterval parameters, HermiteDerivativeBounds derivativeBounds, double positionSlack,
        Func<double, (Point3d Point, Vector3d Derivative)> evaluate)
    {
        Parameters = parameters;
        DerivativeBounds = derivativeBounds;
        PositionSlack = positionSlack;
        _evaluate = evaluate;
    }

    /// <summary>Gets the closed parameter interval in the source parameterization.</summary>
    public ParameterInterval Parameters { get; }

    /// <summary>Gets bounds valid throughout the interval, from the side of this span at each endpoint.</summary>
    public HermiteDerivativeBounds DerivativeBounds { get; }

    /// <summary>Gets the position error bound for constructing and evaluating this span.</summary>
    public double PositionSlack { get; }

    /// <summary>Evaluates the point and first derivative from this interval's own side.</summary>
    /// <param name="parameter">The finite parameter inside the closed interval.</param>
    /// <param name="sample">The position and first derivative on success.</param>
    /// <returns>Whether a finite position and derivative could be evaluated within the span.</returns>
    public bool TryEvaluate(double parameter, out (Point3d Point, Vector3d Derivative) sample)
    {
        sample = default;
        if (!(parameter >= Parameters.Min && parameter <= Parameters.Max))
            return false;
        var value = _evaluate(parameter);
        if (!value.Point.IsFinite || !value.Derivative.IsFinite)
            return false;
        sample = value;
        return true;
    }
}

/// <summary>Provides smooth curve spans and error bounds for piecewise cubic Hermite approximation.</summary>
public static partial class HermiteCurveApproximation
{
    internal const double Rounding = 64 * 2.220446049250313e-16;
    internal const double MinimumNormal = 2.2250738585072014e-308;
    private const int MaximumPieces = 1 << 14;

    /// <summary>Gets the smooth spans that cover a finite parameter interval in order.</summary>
    /// <param name="curve">A line, conic, polyline, or spline with positive weights and no interior positional breaks.</param>
    /// <param name="parameters">The interval to cover. A line segment, circle, or ellipse uses its extended support.</param>
    /// <returns>The bounded smooth spans, or an empty array when coverage or finite bounds are unavailable.</returns>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    public static ImmutableArray<HermiteSmoothSpan> GetSmoothSpans(ICurve3d curve, ParameterInterval parameters)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!IsFiniteInterval(parameters))
            return [];
        if (curve is not (LineSegment3d or Circle3d or Ellipse3d) &&
            !(parameters.Min >= curve.DomainStart && parameters.Max <= curve.DomainEnd))
            return [];

        try
        {
            ImmutableArray<HermiteSmoothSpan> spans = curve switch
            {
                Line3d line => [CreateLine(line.Origin, line.Direction, 0, parameters)],
                LineSegment3d line => [CreateLine(line.Start, line.End.OffsetFrom(line.Start), 0, parameters)],
                Polyline3d line => CreatePolylineSpans(line, parameters),
                Circle3d circle => [CreateConic(circle.Frame, circle.Radius, circle.Radius, parameters)],
                CircularArc3d arc => [CreateConic(arc.Circle.Frame, arc.Circle.Radius, arc.Circle.Radius, parameters)],
                Ellipse3d ellipse => [CreateConic(ellipse.Frame, ellipse.XRadius, ellipse.YRadius, parameters)],
                EllipticalArc3d arc => [CreateConic(arc.Ellipse.Frame, arc.Ellipse.XRadius, arc.Ellipse.YRadius,
                    parameters, arc.StartAngleRadians, arc.SweepRadians)],
                BSplineCurve spline => HomogeneousBSplineCurve.FromCartesianCurve(spline).GetHermiteSpans(parameters),
                HomogeneousBSplineCurve spline => spline.GetHermiteSpans(parameters),
                _ => [],
            };
            if (spans.IsEmpty || spans[0].Parameters.Min != parameters.Min || spans[^1].Parameters.Max != parameters.Max)
                return [];
            var end = parameters.Min;
            foreach (var span in spans)
            {
                if (span.Parameters.Min != end || !span.DerivativeBounds.IsFinite || !double.IsFinite(span.PositionSlack))
                    return [];
                end = span.Parameters.Max;
            }
            return spans;
        }
        catch (ArithmeticException)
        {
            return [];
        }
    }

    /// <summary>Bounds the fourth derivative of a map composed with a curve.</summary>
    /// <param name="curve">Nonnegative derivative magnitude bounds for the curve.</param>
    /// <param name="map">Nonnegative operator norm bounds for the map's derivatives along the curve.</param>
    /// <returns>The fourth derivative bound, or positive infinity when finite nonnegative inputs are unavailable.</returns>
    public static double GetCompositionFourthDerivativeBound(HermiteDerivativeBounds curve, HermiteDerivativeBounds map)
    {
        if (!(curve.IsFinite && curve.IsNonNegative && map.IsFinite && map.IsNonNegative))
            return double.PositiveInfinity;
        var c1 = ScaledNumber.From(curve.First);
        var c2 = ScaledNumber.From(curve.Second);
        var c3 = ScaledNumber.From(curve.Third);
        var c4 = ScaledNumber.From(curve.Fourth);
        var c1Squared = c1.Multiply(c1);
        var second = c1.Multiply(c3).Multiply(ScaledNumber.From(4)).Add(c2.Multiply(c2).Multiply(ScaledNumber.From(3)));
        var third = c1Squared.Multiply(c2).Multiply(ScaledNumber.From(6));
        var fourth = c1Squared.Multiply(c1Squared);
        var bound = c4.Multiply(ScaledNumber.From(map.First))
            .Add(second.Multiply(ScaledNumber.From(map.Second)))
            .Add(third.Multiply(ScaledNumber.From(map.Third)))
            .Add(fourth.Multiply(ScaledNumber.From(map.Fourth)));
        return RoundBound(bound);
    }

    /// <summary>Bounds the interpolation error of one cubic Hermite piece with exact endpoint data.</summary>
    /// <param name="step">The width of the source parameter interval.</param>
    /// <param name="fourthDerivativeBound">A nonnegative bound on the fourth derivative throughout that interval.</param>
    /// <returns>The upper bound at equal parameter fractions, or positive infinity for unbounded inputs.</returns>
    public static double GetCubicErrorBound(double step, double fourthDerivativeBound)
    {
        if (!double.IsFinite(step) || !(fourthDerivativeBound >= 0 && double.IsFinite(fourthDerivativeBound)))
            return double.PositiveInfinity;
        var relativeStep = ScaledNumber.From(Math.Abs(step));
        var squared = relativeStep.Multiply(relativeStep);
        var bound = squared.Multiply(squared).Multiply(ScaledNumber.From(fourthDerivativeBound)).Divide(ScaledNumber.From(384));
        return RoundBound(bound);
    }

    /// <summary>Bisects intervals until the supplied error bound fits the tolerance on each piece.</summary>
    /// <param name="parameters">The finite, positive-width interval to subdivide.</param>
    /// <param name="tolerance">The finite nonnegative error limit for each piece.</param>
    /// <param name="getErrorBound">Returns an upper bound, or null when that interval has no bound.</param>
    /// <param name="subdivision">The ordered parameter nodes including both endpoints on success.</param>
    /// <param name="cancellationToken">Cancels subdivision before processing the next interval.</param>
    /// <returns>Whether the bound fits within the representable subdivision budget of 16,384 pieces.</returns>
    /// <exception cref="ArgumentNullException">The bound callback is null.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryGetSubdivision(ParameterInterval parameters, double tolerance, Func<ParameterInterval, double?> getErrorBound,
        out ImmutableArray<double> subdivision, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(getErrorBound);
        cancellationToken.ThrowIfCancellationRequested();
        subdivision = [];
        if (!IsFiniteInterval(parameters) || !(tolerance >= 0 && double.IsFinite(tolerance)))
            return false;

        var result = ImmutableArray.CreateBuilder<double>();
        result.Add(parameters.Min);
        var pending = new Stack<ParameterInterval>();
        pending.Push(parameters);
        while (pending.TryPop(out var span))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (getErrorBound(span) is >= 0 and var bound && bound <= tolerance)
            {
                result.Add(span.Max);
                continue;
            }
            var middle = .5 * span.Min + .5 * span.Max;
            if (!(middle > span.Min && middle < span.Max) || result.Count + pending.Count >= MaximumPieces)
                return false;
            pending.Push(new(middle, span.Max));
            pending.Push(new(span.Min, middle));
        }
        subdivision = result.ToImmutable();
        return true;
    }

    /// <summary>Creates a planar cubic matching the endpoint points and parameter derivatives.</summary>
    /// <param name="start">The first endpoint.</param>
    /// <param name="startDerivative">The derivative with respect to the source parameter at the first endpoint.</param>
    /// <param name="end">The second endpoint.</param>
    /// <param name="endDerivative">The derivative with respect to the source parameter at the second endpoint.</param>
    /// <param name="step">The signed step from the start parameter to the end parameter.</param>
    /// <returns>The cubic in normalized parameter fractions.</returns>
    public static ProfileBezier CreateCubic(Point2d start, Vector2d startDerivative, Point2d end, Vector2d endDerivative, double step) =>
        new([start, start.Along(startDerivative, step / 3), end.Along(endDerivative, -step / 3), end]);

    private static bool IsFiniteInterval(ParameterInterval span) =>
        span.Min < span.Max && double.IsFinite(span.Min) && double.IsFinite(span.Max);

    private static double RoundBound(ScaledNumber value) => ToBound(value.Multiply(ScaledNumber.From(1 + Rounding)));

    private static double ToBound(ScaledNumber value)
    {
        var rounded = value.ToDouble();
        return !value.IsZero && rounded < MinimumNormal ? Math.BitIncrement(rounded) : rounded;
    }

    private static HermiteSmoothSpan CreateLine(Point3d origin, Vector3d direction, double from, ParameterInterval span)
    {
        var speed = direction.Length;
        var reach = Math.Max(Math.Abs(span.Min - from), Math.Abs(span.Max - from));
        var slack = Rounding * (origin.OffsetFrom(default).Length + speed * reach);
        return new(span, new(speed * (1 + Rounding), 0, 0, 0), slack,
            parameter => (origin.Along(direction, parameter - from), direction));
    }

    private static ImmutableArray<HermiteSmoothSpan> CreatePolylineSpans(Polyline3d polyline, ParameterInterval span)
    {
        var points = polyline.Points;
        var first = (int)Math.Floor(span.Min);
        var end = (int)Math.Ceiling(span.Max);
        var spans = ImmutableArray.CreateBuilder<HermiteSmoothSpan>(end - first);
        for (var i = first; i < end; i++)
        {
            var interval = new ParameterInterval(Math.Max(i, span.Min), Math.Min(i + 1, span.Max));
            spans.Add(CreateLine(points[i], points[i + 1].OffsetFrom(points[i]), i, interval));
        }
        return spans.MoveToImmutable();
    }

    private static HermiteSmoothSpan CreateConic(Frame3d frame, double radiusX, double radiusY, ParameterInterval span,
        double phase = 0, double frequency = 1)
    {
        var center = frame.Origin;
        var x = frame.XAxis.Scale(radiusX);
        var y = frame.YAxis.Scale(radiusY);
        var scale = Math.Max(x.MaximumMagnitude, y.MaximumMagnitude);
        var radius = 0d;
        if (scale > 0)
        {
            var u = x.Divide(scale);
            var v = y.Divide(scale);
            var norm = Math.Sqrt(Math.Max(u.LengthSquared, v.LengthSquared) + Math.Abs(u.Dot(v)));
            radius = RoundBound(ScaledNumber.From(scale).Multiply(ScaledNumber.From(norm)));
        }
        var f = Math.Abs(frequency);
        var f2 = f * f;
        var bounds = new HermiteDerivativeBounds(radius * f, radius * f2, radius * f2 * f, radius * f2 * f2);
        var slack = Rounding * (center.OffsetFrom(default).Length + radius);
        return new(span, bounds, slack, Evaluate);

        (Point3d Point, Vector3d Derivative) Evaluate(double parameter)
        {
            var (sin, cos) = Math.SinCos(phase + parameter * frequency);
            return (center.Along(x, cos).Along(y, sin), y.Scale(cos).Subtract(x.Scale(sin)).Scale(frequency));
        }
    }
}
