// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SmCurve::ApproximateCurve, sm_TestSpanAccuracy, and sm_AddToCurve in USD BRep v1.0.2.
// The span check follows SolidCore's curve/curve/p1.rs::test_span_accuracy.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

/// <summary>Controls when an exact source spline is reused by a curve approximation.</summary>
public enum SplineApproximationRetention
{
    /// <summary>Use the exact source when the fitted spline would have more controls.</summary>
    PreferFewerControls,
    /// <summary>Reuse the exact source spline or the requested subcurve immediately.</summary>
    ReuseSource,
    /// <summary>Return the fitted spline regardless of the source control count.</summary>
    AlwaysFit,
}

/// <summary>Controls the Hermite approximation of a spatial curve.</summary>
/// <param name="MatchParameterization">Measure deviation at corresponding parameters. Otherwise use a point drop on the fitted span.</param>
/// <param name="RecognizeCircularArcs">Try to replace the cubic fit with a rational circular spline that passes the validation samples.</param>
/// <param name="SplineRetention">When to return an exact spline in place of the fit.</param>
/// <param name="SegmentBudget">The positive maximum count of fitted spans.</param>
public sealed record CurveApproximationOptions(bool MatchParameterization = false, bool RecognizeCircularArcs = true,
    SplineApproximationRetention SplineRetention = SplineApproximationRetention.PreferFewerControls, int SegmentBudget = 100_000);

/// <summary>The fitted spline or exact source and the observed deviation of the returned geometry.</summary>
/// <param name="Curve">A Cartesian or homogeneous B-spline on the requested parameter interval.</param>
/// <param name="MaximumSampledDeviation">The largest measured deviation at the validation samples. Zero when the exact source is retained.</param>
/// <param name="RetainedSource">Whether the result retains the exact source spline or its requested cut.</param>
public readonly record struct CurveApproximationResult(ICurve3d Curve, double MaximumSampledDeviation, bool RetainedSource);

/// <summary>The sampled accuracy of an endpoint Hermite span.</summary>
/// <param name="Passes">Whether the samples meet the tolerance or the span is below the minimum refinement width.</param>
/// <param name="MaximumSampledDeviation">The largest distance in the samples preceding a failure, or in all samples on success.</param>
public readonly record struct HermiteSpanAccuracy(bool Passes, double MaximumSampledDeviation);

/// <summary>Approximates spatial curves by piecewise cubic Hermite interpolation.</summary>
public static partial class CurveApproximation
{
    private static readonly ParameterInterval UnitInterval = new(0, 1);

    /// <summary>Checks the Hermite cubic through a curve interval's endpoints and first derivatives.</summary>
    /// <param name="curve">The curve to sample.</param>
    /// <param name="interval">A finite positive-width interval within the curve's domain.</param>
    /// <param name="tolerance">The finite nonnegative model-space distance.</param>
    /// <param name="matchParameterization">Measures equal parameters when true. Otherwise uses a local drop onto the cubic.</param>
    /// <returns>The decision and maximum sampled deviation up to the first failed sample.</returns>
    /// <remarks>Ordinary spans use three interior samples. Spans shorter than 1/1500 of the curve domain, or below
    /// its numerical refinement scale, use seven samples and pass even when their deviation exceeds the tolerance.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">An evaluated point, derivative or cubic control exceeds double precision.</exception>
    public static HermiteSpanAccuracy CheckHermiteSpan(this ICurve3d curve, ParameterInterval interval, double tolerance,
        bool matchParameterization = false)
    {
        ArgumentNullException.ThrowIfNull(curve);
        return CheckHermiteSpanCore(curve, interval, curve.DomainEnd - curve.DomainStart, tolerance, matchParameterization);
    }

    /// <summary>Checks the Hermite cubic within a requested fitting interval of the curve.</summary>
    /// <param name="curve">The curve to sample.</param>
    /// <param name="interval">The finite positive-width span to measure.</param>
    /// <param name="fitDomain">The finite positive-width fitting interval containing the span, inside the curve domain.</param>
    /// <param name="tolerance">The finite nonnegative model-space distance.</param>
    /// <param name="matchParameterization">Measures equal parameters when true. Otherwise uses a local drop onto the cubic.</param>
    /// <returns>The decision and maximum sampled deviation up to the first failed sample.</returns>
    /// <remarks>The fitting interval sets the relative minimum width used by adaptive fitting.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The span, fitting interval, or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">An evaluated point, derivative or cubic control exceeds double precision.</exception>
    public static HermiteSpanAccuracy CheckHermiteSpan(this ICurve3d curve, ParameterInterval interval, ParameterInterval fitDomain,
        double tolerance, bool matchParameterization = false)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!(curve.DomainStart <= fitDomain.Min && fitDomain.Min <= interval.Min && interval.Max <= fitDomain.Max &&
            fitDomain.Max <= curve.DomainEnd && fitDomain.Length > 0 && double.IsFinite(fitDomain.Length)))
            throw new ArgumentOutOfRangeException(nameof(fitDomain));
        return CheckHermiteSpanCore(curve, interval, fitDomain.Length, tolerance, matchParameterization);
    }

    private static HermiteSpanAccuracy CheckHermiteSpanCore(ICurve3d curve, ParameterInterval interval, double fitLength,
        double tolerance, bool matchParameterization)
    {
        if (!(double.IsFinite(tolerance) && tolerance >= 0))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (!(interval.Min >= curve.DomainStart && interval.Max <= curve.DomainEnd && interval.Length > 0 && double.IsFinite(interval.Length)))
            throw new ArgumentOutOfRangeException(nameof(interval));
        var start = Sample(curve, interval.Min, SplineKnotSide.Right);
        var end = Sample(curve, interval.Max, SplineKnotSide.Left);
        if (!CubicSpan.TryCreate(start, end, out var span))
            throw new ArithmeticException("A cubic Hermite control point is not finite.");
        var terminal = IsMinimumFitWidth(interval.Length, interval.Max, fitLength);
        return MeasureSpan(curve, span, matchParameterization, terminal, tolerance);
    }

    /// <summary>Constructs a spline approximation over a sequence of source-parameter cuts.</summary>
    /// <param name="curve">The spatial curve to approximate.</param>
    /// <param name="tolerance">The finite positive model-space tolerance at the validation samples.</param>
    /// <param name="breakParameters">Nondecreasing cuts. The first and last define the interval. An empty span uses the natural domain.</param>
    /// <param name="options">Deviation, arc recognition, and source-retention choices, or null to use their defaults.</param>
    /// <returns>The approximation and its sampled deviation. The deviation can exceed the tolerance on a minimum-width span.</returns>
    /// <remarks>
    /// Repeated cuts are collapsed. Cubic spans interpolate the one-sided source positions and first derivatives at the cuts.
    /// A curve on a surface also includes its natural break parameters inside the selected interval.
    /// Circular replacement of a curve on a surface preserves the positions at its natural and requested cuts.
    /// The deviation criterion samples finitely many source points and measures their distances to the fit.
    /// Use explicit cuts at known discontinuities of custom curves.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance, cuts, or options are invalid.</exception>
    /// <exception cref="ArithmeticException">The projection, fit, or sampled deviation cannot be represented, or the segment budget is exceeded.</exception>
    public static CurveApproximationResult ApproximateAsSpline(this ICurve3d curve, double tolerance,
        ReadOnlySpan<double> breakParameters = default, CurveApproximationOptions? options = null)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        return ApproximateSplineCore(curve, tolerance, breakParameters, options ?? new());
    }

    internal static BSplineCurve ApproximateTangentField(SurfaceTangentField3d field, double tolerance, ReadOnlySpan<double> cuts) =>
        (BSplineCurve)ApproximateSplineCore(field, tolerance, cuts, new(RecognizeCircularArcs: false, SegmentBudget: 8192)).Curve;

    private static CurveApproximationResult ApproximateSplineCore(ICurve3d curve, double tolerance,
        ReadOnlySpan<double> breakParameters, CurveApproximationOptions options)
    {
        ValidateOptions(options);

        var domain = GetDomain(curve, breakParameters);
        ValidateFiniteProjection(curve, domain);
        var sourceCount = GetSplineControlCount(curve);
        if (options.SplineRetention == SplineApproximationRetention.ReuseSource && sourceCount != 0)
            return RetainSource(curve, domain);

        var cuts = FindCuts(curve, domain, breakParameters);
        var embedded = curve as CurveOnSurface;
        if (embedded is not null && embedded.TryGetSpatialApproximation(tolerance, options, cuts, out var cached))
            return cached;

        var spans = FitSpans(curve, domain, cuts, tolerance, options, out var deviation);
        BSplineCurve approximation;
        if (IsConstant(spans))
            approximation = new BSplineCurve(1, [spans[0].Start.Point, spans[0].Start.Point],
                [domain.Min, domain.Min, domain.Max, domain.Max]);
        else if (options.RecognizeCircularArcs && TryRecognizeCircle(curve, domain, spans, tolerance, options.MatchParameterization,
            out var circular, out var circularDeviation) && (embedded is null || embedded.InterpolatesCuts(circular, cuts)))
        {
            approximation = circular;
            if (curve is not SurfaceLiftTrace)
                deviation = circularDeviation;
        }
        else
            approximation = JoinSpans(spans);

        if (options.SplineRetention == SplineApproximationRetention.PreferFewerControls &&
            sourceCount > 0 && approximation.ControlPoints.Length > sourceCount)
            return RetainSource(curve, domain);
        var result = new CurveApproximationResult(approximation, deviation, false);
        embedded?.SaveSpatialApproximation(tolerance, options, cuts, result);
        return result;
    }

    internal static void ValidateOptions(CurveApproximationOptions options)
    {
        if (!Enum.IsDefined(options.SplineRetention) || options.SegmentBudget <= 0 || options.SegmentBudget > (Array.MaxLength - 4) / 4)
            throw new ArgumentOutOfRangeException(nameof(options));
    }

    internal static void ValidateFiniteProjection(ICurve3d curve, ParameterInterval domain)
    {
        switch (curve)
        {
            case HomogeneousBSplineCurve homogeneous:
                homogeneous.ValidateFiniteProjection(domain);
                break;
            case CompositeCurve3d composite:
                composite.ValidateFiniteProjection(domain);
                break;
            case OffsetCurve3d offset:
                offset.ValidateFiniteProjection(domain);
                break;
        }
    }

    private static ParameterInterval GetDomain(ICurve3d curve, ReadOnlySpan<double> breakParameters)
    {
        var start = breakParameters.IsEmpty ? curve.DomainStart : breakParameters[0];
        var end = breakParameters.IsEmpty ? curve.DomainEnd : breakParameters[^1];
        if (!(curve.DomainStart <= start && start < end && end <= curve.DomainEnd && double.IsFinite(end - start)))
            throw new ArgumentOutOfRangeException(nameof(breakParameters), "Approximation requires a finite interval of positive width inside the curve domain.");
        var previous = start;
        foreach (var parameter in breakParameters)
        {
            if (!(previous <= parameter && parameter <= end))
                throw new ArgumentOutOfRangeException(nameof(breakParameters), "Break parameters must be nondecreasing.");
            previous = parameter;
        }
        return new(start, end);
    }

    private static SortedSet<double> FindCuts(ICurve3d curve, ParameterInterval domain, ReadOnlySpan<double> requested)
    {
        var cuts = new SortedSet<double> { domain.Min, domain.Max };
        foreach (var parameter in requested)
            cuts.Add(parameter);
        if (curve is BSplineCurve spline)
            AddOneSidedKnots(spline.Knots, spline.Degree);
        else if (curve is HomogeneousBSplineCurve homogeneous)
            AddOneSidedKnots(homogeneous.Knots, homogeneous.Degree);
        else if (curve is CompositeCurve3d composite)
            foreach (var parameter in composite.GetKnots(domain))
                cuts.Add(parameter);
        else if (curve is OffsetCurve3d offset)
            foreach (var parameter in offset.GetKnots(domain))
                cuts.Add(parameter);
        else if (curve is CurveOnSurface embedded)
            foreach (var item in embedded.GetBreaks(domain))
                cuts.Add(item.Parameter);
        return cuts;

        void AddOneSidedKnots(ReadOnlySpan<double> knots, int degree)
        {
            for (var i = degree + 1; i < knots.Length - degree - 1;)
            {
                var parameter = knots[i];
                var next = i + 1;
                while (next < knots.Length && knots[next] == parameter)
                    next++;
                if (domain.Min < parameter && parameter < domain.Max && next - i >= degree)
                    cuts.Add(parameter);
                i = next;
            }
        }
    }

    private static List<CubicSpan> FitSpans(ICurve3d curve, ParameterInterval domain, SortedSet<double> cuts,
        double tolerance, CurveApproximationOptions options, out double maximumDeviation)
    {
        var spans = new List<CubicSpan>();
        var pending = new Stack<(Boundary Start, Boundary End)>();
        var first = domain.Min;
        maximumDeviation = 0;
        foreach (var last in cuts)
        {
            if (last == first)
                continue;
            var start = Sample(curve, first, SplineKnotSide.Right);
            var end = Sample(curve, last, SplineKnotSide.Left);
            if (curve is SurfaceTangentField3d field)
            {
                start = ReadFieldEndpoint(field, start, last - first);
                end = ReadFieldEndpoint(field, end, first - last);
            }
            pending.Push((start, end));
            while (pending.TryPop(out var interval))
            {
                var width = interval.End.Parameter - interval.Start.Parameter;
                var midpoint = interval.Start.Parameter + width / 2;
                var terminal = IsMinimumFitWidth(width, interval.End.Parameter, domain.Length) ||
                    !(interval.Start.Parameter < midpoint && midpoint < interval.End.Parameter);
                if (CubicSpan.TryCreate(interval.Start, interval.End, out var span))
                {
                    var accuracy = MeasureSpan(curve, span, options.MatchParameterization, terminal, tolerance);
                    if (accuracy.Passes)
                    {
                        if (spans.Count == options.SegmentBudget)
                            throw new ArithmeticException("The approximation exceeds the segment budget.");
                        spans.Add(span);
                        maximumDeviation = Math.Max(maximumDeviation, accuracy.MaximumSampledDeviation);
                        continue;
                    }
                }
                else if (terminal)
                    throw new ArithmeticException("A cubic Hermite control point is not finite.");

                var middle = Sample(curve, midpoint, SplineKnotSide.Right);
                pending.Push((middle, interval.End));
                pending.Push((interval.Start, middle));
            }
            first = last;
        }
        return spans;
    }

    private static bool IsMinimumFitWidth(double width, double end, double fitLength) =>
        width < Math.Max(fitLength / 1500, 1e-12 * (1 + Math.Abs(end)));

    private static HermiteSpanAccuracy MeasureSpan(ICurve3d curve, CubicSpan span, bool matchParameters,
        bool terminal, double tolerance)
    {
        var candidate = matchParameters ? null : span.ToUnitSpline();
        var sampleCount = terminal ? 7 : 3;
        var maximum = 0d;
        for (var i = 1; i <= sampleCount; i++)
        {
            var fraction = i / (sampleCount + 1d);
            var parameter = span.Start.Parameter + fraction * (span.End.Parameter - span.Start.Parameter);
            fraction = (parameter - span.Start.Parameter) / (span.End.Parameter - span.Start.Parameter);
            var point = curve.Evaluate(parameter, parameter == span.End.Parameter ? SplineKnotSide.Left : SplineKnotSide.Right);
            if (!point.IsFinite)
                throw new ArithmeticException("The sampled curve position is not finite.");
            var deviation = span.Evaluate(fraction).OffsetFrom(point).Length;
            if (candidate is not null && deviation > 0)
                deviation = Math.Min(deviation, candidate.DropPoint(point, new(InitialParameter: fraction)).Solution?.Distance ?? deviation);
            if (!double.IsFinite(deviation))
                throw new ArithmeticException("The sampled curve deviation is not finite.");
            if (!terminal && deviation > tolerance)
                return new(false, maximum);
            maximum = Math.Max(maximum, deviation);
        }
        return new(true, maximum);
    }

    private static Boundary Sample(ICurve3d curve, double parameter, SplineKnotSide side)
    {
        var (point, derivative) = curve switch
        {
            BSplineCurve spline => spline.EvaluateWithDerivative(parameter, side),
            HomogeneousBSplineCurve homogeneous => homogeneous.EvaluateWithDerivative(parameter, side),
            HermiteCurve3d hermite => hermite.EvaluateWithDerivative(parameter, side),
            OffsetCurve3d offset => offset.EvaluateWithDerivative(parameter, side),
            SurfaceLiftTrace trace => trace.EvaluateWithDerivative(parameter, side),
            CurveOnSurface embedded => embedded.EvaluateFitBoundary(parameter, side),
            SurfaceTangentField3d field => FieldSample(field, parameter),
            _ => FirstOrder(curve.EvaluateJet(parameter, side)),
        };
        if (!point.IsFinite || !derivative.IsFinite)
            throw new ArithmeticException("A curve position or first derivative is not finite.");
        return new(parameter, point, derivative);

        static (Point3d, Vector3d) FirstOrder(CurveDerivatives3d jet) => (jet.Position, jet.FirstDerivative);
        static (Point3d, Vector3d) FieldSample(SurfaceTangentField3d field, double parameter)
        {
            var (value, derivative) = field.EvaluateWithDerivative(parameter);
            return (value.AsPoint(), derivative);
        }
    }

    // SolidCore's approximate_tangent_field retains the endpoint value and reads
    // a nearby derivative if the field's endpoint continuation makes it zero.
    private static Boundary ReadFieldEndpoint(SurfaceTangentField3d field, Boundary endpoint, double towardSpan)
    {
        var tangent = endpoint.Derivative;
        for (var step = .0001; step <= .5 && tangent.LengthSquared < 1e-19; step *= 2)
            tangent = field.EvaluateWithDerivative(endpoint.Parameter + step * towardSpan).Derivative;
        return endpoint with { Derivative = tangent };
    }

    private static BSplineCurve JoinSpans(List<CubicSpan> spans)
    {
        var first = spans[0].Start;
        var controls = new List<Point3d> { first.Point };
        var knots = new List<double> { first.Parameter, first.Parameter, first.Parameter, first.Parameter };
        var previous = first.Point;
        for (var i = 0; i < spans.Count; i++)
        {
            var span = spans[i];
            if (span.Start.Point != previous)
            {
                knots.Add(span.Start.Parameter);
                controls.Add(span.Start.Point);
            }
            controls.Add(span.FirstHandle);
            controls.Add(span.SecondHandle);
            controls.Add(span.End.Point);
            for (var j = 0; j < 3; j++)
                knots.Add(span.End.Parameter);
            previous = span.End.Point;
        }
        knots.Add(spans[^1].End.Parameter);
        return BSplineCurve.FromControlNet(3, CollectionsMarshal.AsSpan(controls), CollectionsMarshal.AsSpan(knots));
    }

    private static bool IsConstant(List<CubicSpan> spans)
    {
        var point = spans[0].Start.Point;
        foreach (var span in spans)
            if (span.Start.Point != point || span.FirstHandle != point || span.SecondHandle != point || span.End.Point != point)
                return false;
        return true;
    }

    private static int GetSplineControlCount(ICurve3d curve) => curve switch
    {
        BSplineCurve spline => spline.ControlPoints.Length,
        HomogeneousBSplineCurve homogeneous => homogeneous.ControlPoints.Length,
        _ => 0,
    };

    private static CurveApproximationResult RetainSource(ICurve3d curve, ParameterInterval domain)
    {
        var exact = domain.Min == curve.DomainStart && domain.Max == curve.DomainEnd ? curve : curve switch
        {
            BSplineCurve spline => spline.Extract(domain),
            HomogeneousBSplineCurve homogeneous => homogeneous.Extract(domain),
            _ => throw new InvalidOperationException("Only spline sources can be retained."),
        };
        return new(exact, 0, true);
    }

    private readonly record struct Boundary(double Parameter, Point3d Point, Vector3d Derivative);

    private readonly record struct CubicSpan(Boundary Start, Boundary End, Point3d FirstHandle, Point3d SecondHandle)
    {
        public static bool TryCreate(Boundary start, Boundary end, out CubicSpan span)
        {
            var success = HermiteCurve3d.TryGetBezierHandles(start.Point, start.Derivative, end.Point, end.Derivative,
                end.Parameter - start.Parameter, out var first, out var second);
            span = new(start, end, first, second);
            return success;
        }

        public BSplineCurve ToUnitSpline() => HermiteCurve3d.CreateBezierSpline(Start.Point, FirstHandle, SecondHandle, End.Point);

        public Point3d Evaluate(double fraction) => HermiteCurve3d.EvaluateBezier(Start.Point, FirstHandle, SecondHandle, End.Point, fraction);
    }
}
