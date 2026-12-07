// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SmCurve::TessellateByBisection, SmBSplineCurve::Tessellate, and SmHermiteCurve::ComputeChordHeight.

namespace TedToolkit.Geometry;

/// <summary>Controls spatial curve sampling. A zero tolerance disables its criterion.</summary>
/// <param name="ChordHeight">The absolute distance from the chord used in the Hermite and interior sample checks.</param>
/// <param name="AngleRadians">The maximum sampled tangent change in radians, in [0, π].</param>
/// <param name="MaximumSegmentLength">The maximum distance between consecutive points in a polyline.</param>
/// <param name="MinimumSegments">The minimum number of parameter subdivisions for a nonconstant curve.</param>
/// <param name="SegmentBudget">The maximum number of output segments. Zero uses 100,000.</param>
public readonly record struct CurveTessellationOptions(double ChordHeight = 0, double AngleRadians = 0,
    double MaximumSegmentLength = 0, int MinimumSegments = 0, int SegmentBudget = 0);

/// <summary>An ordered sample of a spatial curve.</summary>
/// <param name="Parameter">The original curve parameter.</param>
/// <param name="Point">The evaluated position.</param>
/// <param name="Derivative">The first derivative in the original parameter units.</param>
/// <param name="StartsPolyline">Whether this sample begins a separate polyline.</param>
public readonly record struct CurveTessellationSample(double Parameter, Point3d Point, Vector3d Derivative, bool StartsPolyline);

/// <summary>Samples spatial curves using geometric step criteria.</summary>
public static class CurveTessellation
{
    /// <summary>Tessellates a finite interval in increasing parameter order.</summary>
    /// <param name="curve">The evaluated curve.</param>
    /// <param name="options">Chord, angular, and length criteria and a subdivision budget.</param>
    /// <param name="interval">A finite interval contained in the curve domain. Null uses the entire domain.</param>
    /// <returns>
    /// Samples including the interval boundaries. Constant curves yield one point. A spline position break
    /// starts a separate polyline at the same parameter. At continuous joints the sample uses the outgoing derivative.
    /// </returns>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The options or interval are outside their supported ranges.</exception>
    /// <exception cref="ArithmeticException">The sampling criteria exceed the available parameter resolution or segment budget.</exception>
    public static CurveTessellationSample[] Tessellate(this ICurve3d curve, CurveTessellationOptions options = default,
        ParameterInterval? interval = null)
    {
        ArgumentNullException.ThrowIfNull(curve);
        var domain = interval ?? ParameterInterval.FromEndpoints(curve.DomainStart, curve.DomainEnd);
        if (!(domain.Min >= curve.DomainStart && domain.Max <= curve.DomainEnd && domain.Min <= domain.Max &&
              double.IsFinite(domain.Max - domain.Min)))
            throw new ArgumentOutOfRangeException(nameof(interval), "Sampling requires a finite interval within the curve domain.");
        var budget = options.SegmentBudget == 0 ? 100_000 : options.SegmentBudget;
        var minimum = Math.Max(1, options.MinimumSegments);
        if (!(options.ChordHeight >= 0 && double.IsFinite(options.ChordHeight)) ||
            !(options.AngleRadians >= 0 && options.AngleRadians <= Math.PI) ||
            !(options.MaximumSegmentLength >= 0 && double.IsFinite(options.MaximumSegmentLength)) ||
            options.MinimumSegments < 0 || minimum > budget || budget >= Array.MaxLength - 1)
            throw new ArgumentOutOfRangeException(nameof(options));

        var start = Sample(curve, domain.Min, SplineKnotSide.Right);
        if (domain.Min == domain.Max || IsConstant(curve, start.Point))
            return [start with { StartsPolyline = true }];
        if (curve is Line3d or LineSegment3d || curve is BSplineCurve { Degree: 1, ControlPoints.Length: 2, Weights.IsEmpty: true })
        {
            var uniform = TessellateLine(curve, domain, start, minimum, budget, options.MaximumSegmentLength);
            if (uniform is not null)
                return uniform;
        }

        var spline = curve as BSplineCurve;
        var cuts = FindCuts(curve, domain, minimum);
        var samples = new List<CurveTessellationSample> { start with { StartsPolyline = true } };
        var segments = 0;
        foreach (var cut in cuts)
        {
            var end = Sample(curve, cut, SplineKnotSide.Left);
            TessellateInterval(curve, spline, start, end, options, samples, budget, ref segments);
            if (cut == domain.Max)
                break;
            start = Sample(curve, cut, SplineKnotSide.Right);
            if (start.Point == end.Point)
                samples[^1] = start;
            else
                samples.Add(start with { StartsPolyline = true });
        }
        return [.. samples];
    }

    private static bool IsConstant(ICurve3d curve, Point3d point)
    {
        if (curve is Polyline3d polyline)
        {
            foreach (var vertex in polyline.Points)
                if (vertex != point)
                    return false;
            return true;
        }
        if (curve is BSplineCurve spline)
        {
            foreach (var control in spline.ControlPoints)
                if (control != point)
                    return false;
            return true;
        }
        return curve is Circle3d { Radius: 0 } or CircularArc3d { Circle.Radius: 0 } or EllipticalArc3d { SweepRadians: 0 } ||
            curve is LineSegment3d segment && segment.Start == segment.End ||
            curve is Line3d line && line.Direction == default;
    }

    private static CurveTessellationSample[]? TessellateLine(ICurve3d curve, ParameterInterval interval,
        CurveTessellationSample start, int minimum, int budget, double maximumLength)
    {
        var end = Sample(curve, interval.Max, SplineKnotSide.Left);
        var length = end.Point.OffsetFrom(start.Point).Length;
        var needed = maximumLength > 0 ? Math.Max(minimum, Math.Ceiling(length / maximumLength)) : minimum;
        if (!(needed <= budget))
            throw new ArithmeticException("The line exceeds the segment budget.");
        var count = (int)needed;
        var result = new CurveTessellationSample[count + 1];
        result[0] = start with { StartsPolyline = true };
        result[^1] = end;
        for (var i = 1; i < count; i++)
        {
            var parameter = interval.Evaluate(i / (double)count);
            if (!(parameter > result[i - 1].Parameter && parameter < interval.Max))
                throw new ArithmeticException("The line's subdivision parameters cannot be separated.");
            result[i] = Sample(curve, parameter, SplineKnotSide.Right);
        }
        if (maximumLength > 0)
        {
            // A uniform partition can round to unequal chords at large coordinate offsets.
            for (var i = 1; i < result.Length; i++)
                if (result[i].Point.OffsetFrom(result[i - 1].Point).Length > maximumLength)
                    return null;
        }
        return result;
    }

    private static SortedSet<double> FindCuts(ICurve3d curve, ParameterInterval domain, int minimum)
    {
        var cuts = new SortedSet<double> { domain.Max };
        var previous = domain.Min;
        for (var i = 1; i < minimum; i++)
        {
            var parameter = domain.Evaluate(i / (double)minimum);
            if (!(parameter > previous && parameter < domain.Max))
                throw new ArithmeticException("The subdivision parameters cannot be separated.");
            cuts.Add(parameter);
            previous = parameter;
        }
        if (curve is CompositeCurve3d composite)
            foreach (var parameter in composite.GetKnots(domain))
                if (parameter > domain.Min)
                    cuts.Add(parameter);
        if (curve is OffsetCurve3d offset)
            foreach (var parameter in offset.GetKnots(domain))
                if (parameter > domain.Min)
                    cuts.Add(parameter);
        if (curve is CurveOnSurface embedded)
            foreach (var cut in embedded.GetBreaks(domain))
                if (cut.Parameter > domain.Min)
                    cuts.Add(cut.Parameter);
        if (curve is Polyline3d)
            for (var parameter = (int)domain.Min + 1; parameter < domain.Max; parameter++)
                cuts.Add(parameter);
        if (curve is not BSplineCurve spline)
            return cuts;

        var knots = spline.Knots;
        for (var i = spline.Degree + 1; i < spline.ControlPoints.Length;)
        {
            var parameter = knots[i];
            var last = i + 1;
            while (last < spline.ControlPoints.Length && knots[last] == parameter)
                last++;
            if (domain.Min < parameter && parameter < domain.Max && last - i >= spline.Degree)
            {
                var left = Sample(spline, parameter, SplineKnotSide.Left);
                var right = Sample(spline, parameter, SplineKnotSide.Right);
                if (left.Point != right.Point || !TryTangentAngle(left.Derivative, right.Derivative, out var angle) || angle > 1e-12)
                    cuts.Add(parameter);
            }
            i = last;
        }
        return cuts;
    }

    private static void TessellateInterval(ICurve3d curve, BSplineCurve? spline, CurveTessellationSample start,
        CurveTessellationSample end, CurveTessellationOptions options, List<CurveTessellationSample> output,
        int budget, ref int segments)
    {
        var step = end.Parameter - start.Parameter;
        while (start.Parameter < end.Parameter)
        {
            if (segments == budget)
                throw new ArithmeticException("Curve tessellation exceeded the segment budget.");

            var remaining = end.Parameter - start.Parameter;
            var parameter = Math.Min(start.Parameter + step, end.Parameter);
            parameter = Math.Max(parameter, Math.BitIncrement(start.Parameter));
            CurveTessellationSample? previousFit = null;
            CurveTessellationSample candidate;
            while (true)
            {
                candidate = parameter == end.Parameter ? end : Sample(curve, parameter, SplineKnotSide.Right);
                var fit = TestStep(curve, spline, start, candidate, options);
                if (fit == StepFit.Cut)
                {
                    if (previousFit is { } accepted)
                    {
                        candidate = accepted;
                        break;
                    }
                    var midpoint = start.Parameter + (parameter - start.Parameter) * .5;
                    if (!(midpoint > start.Parameter && midpoint < parameter))
                        throw new ArithmeticException("Curve tessellation reached the available parameter resolution.");
                    parameter = midpoint;
                    continue;
                }
                if (fit == StepFit.Accept || parameter == end.Parameter)
                    break;

                previousFit = candidate;
                var wider = start.Parameter + Math.Min(2 * (parameter - start.Parameter), remaining);
                if (!(wider > parameter))
                    break;
                parameter = Math.Min(wider, end.Parameter);
            }
            segments++;
            output.Add(candidate);
            step = candidate.Parameter - start.Parameter;
            start = candidate;
        }
    }

    private static StepFit TestStep(ICurve3d curve, BSplineCurve? spline, CurveTessellationSample first,
        CurveTessellationSample last, CurveTessellationOptions options)
    {
        var chord = last.Point.OffsetFrom(first.Point);
        var length = chord.Length;
        var unit = length > 0 ? chord.Divide(length) : default;
        var fit = TestLimit(length, options.MaximumSegmentLength);
        if (fit == StepFit.Cut)
            return fit;

        var width = last.Parameter - first.Parameter;
        var near = first.Derivative == default && (options.ChordHeight > 0 || options.AngleRadians > 0)
            ? Sample(curve, first.Parameter + .001 * width, SplineKnotSide.Right).Derivative : first.Derivative;
        var far = last.Derivative == default && (options.ChordHeight > 0 || options.AngleRadians > 0)
            ? Sample(curve, last.Parameter - .01 * width, SplineKnotSide.Left).Derivative : last.Derivative;
        if (options.ChordHeight > 0)
        {
            // Endpoint Hermite data define two interior cubic control points relative to the chord start.
            var a = near.Scale(width / 3);
            var b = chord.Subtract(far.Scale(width / 3));
            var height = length == 0 ? a.Length + b.Subtract(a).Length + b.Length
                : Math.Max(DistanceFromChord(a, chord, unit, length), DistanceFromChord(b, chord, unit, length));
            fit = Combine(fit, TestLimit(height, options.ChordHeight));
        }
        if (options.AngleRadians > 0 && TryTangentAngle(near, far, out var spanAngle))
            fit = Combine(fit, TestLimit(spanAngle, options.AngleRadians));
        if (fit == StepFit.Cut)
            return fit;
        if (options.ChordHeight == 0 && options.AngleRadians == 0 && length > 0)
            return fit;

        var knots = spline is null ? ReadOnlySpan<double>.Empty : spline.Knots;
        var index = knots.BinarySearch(first.Parameter);
        index = index < 0 ? ~index : index;
        var lower = first.Parameter;
        while (lower < last.Parameter)
        {
            while (index < knots.Length && knots[index] <= lower)
                index++;
            var upper = index < knots.Length ? Math.Min(knots[index], last.Parameter) : last.Parameter;
            for (var i = 1; i <= 4; i++)
            {
                var parameter = i == 4 ? upper : lower + (upper - lower) * (.25 * i);
                if (parameter <= first.Parameter || parameter >= last.Parameter)
                    continue;
                var sample = Sample(curve, parameter, SplineKnotSide.Right);
                var offset = sample.Point.OffsetFrom(first.Point);
                if ((length == 0 && offset != default) ||
                    TestLimit(DistanceFromChord(offset, chord, unit, length), options.ChordHeight) == StepFit.Cut ||
                    (options.AngleRadians > 0 && ((TryTangentAngle(near, sample.Derivative, out var before) && before > options.AngleRadians) ||
                                               (TryTangentAngle(sample.Derivative, far, out var after) && after > options.AngleRadians))))
                    return StepFit.Cut;
            }
            lower = upper;
        }
        return fit;
    }

    private static CurveTessellationSample Sample(ICurve3d curve, double parameter, SplineKnotSide side)
    {
        var (point, derivative) = curve switch
        {
            BSplineCurve spline => spline.EvaluateWithDerivative(parameter, side),
            OffsetCurve3d offset => offset.EvaluateWithDerivative(parameter, side),
            CurveOnSurface embedded => embedded.EvaluateFitBoundary(parameter, side),
            SurfaceParameterLine3d section => section.EvaluateWithDerivative(parameter),
            _ => FirstOrder(curve.EvaluateJet(parameter, side)),
        };
        if (!point.IsFinite || !derivative.IsFinite)
            throw new ArithmeticException("Curve tessellation encountered a nonfinite sample.");
        return new(parameter, point, derivative, false);
    }

    private static (Point3d Point, Vector3d Derivative) FirstOrder(CurveDerivatives3d jet) => (jet.Position, jet.FirstDerivative);

    private static double DistanceFromChord(Vector3d offset, Vector3d chord, Vector3d unit, double length)
    {
        var along = offset.Dot(unit);
        return along <= 0 ? offset.Length : along >= length ? offset.Subtract(chord).Length : offset.Cross(unit).Length;
    }

    private static bool TryTangentAngle(Vector3d first, Vector3d last, out double angle)
    {
        angle = 0;
        if (!first.TryNormalizeDirection(out var a) || !last.TryNormalizeDirection(out var b))
            return false;
        angle = Math.Atan2(a.Cross(b).Length, a.Dot(b));
        return true;
    }

    private static StepFit TestLimit(double value, double limit) => limit == 0 || value < limit * .5 ? StepFit.Grow
        : value <= limit ? StepFit.Accept : StepFit.Cut;

    private static StepFit Combine(StepFit first, StepFit second) => (StepFit)Math.Max((int)first, (int)second);

    private enum StepFit { Grow, Accept, Cut }
}
