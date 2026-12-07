// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the span traversal in SmCurve::FindParameterAtArcLength, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

internal static partial class SplineArcLength
{
    internal static (double Parameter, bool PastEnd) FindParameter(ReadOnlySpan<double> knots, int degree,
        double startParameter, double distance, double relativeTolerance, Func<double, double, double, double> measureSpan)
    {
        ValidateRelativeTolerance(relativeTolerance);
        var last = knots.Length - degree - 1;
        if (!(knots[degree] <= startParameter && startParameter <= knots[last]))
            throw new ArgumentOutOfRangeException(nameof(startParameter));
        if (!double.IsFinite(distance))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (distance == 0)
            return (startParameter, false);

        var forward = distance > 0;
        var step = forward ? 1 : -1;
        var requested = Math.Abs(distance);
        var absoluteTolerance = requested * relativeTolerance;
        var consumed = new CompensatedSum();
        var current = startParameter;
        var first = SplineBasis.FindSpan(knots, degree, current, forward ? SplineKnotSide.Right : SplineKnotSide.Left);
        for (var span = first; degree <= span && span < last; span += step)
        {
            var next = knots[forward ? span + 1 : span];
            if (next == current)
                continue;

            var before = consumed.Value;
            var length = MeasureTravelSpan(current, next, relativeTolerance, measureSpan);
            if (!double.IsFinite(length))
                return (SolveWithinSpan(current, next, requested - before, length, relativeTolerance, absoluteTolerance, measureSpan), false);

            consumed.Add(length);
            if (requested == consumed.Value)
                return (next, false);
            if (requested < consumed.Value)
                return (SolveWithinSpan(current, next, requested - before, length, relativeTolerance, absoluteTolerance, measureSpan), false);

            current = next;
        }
        return (forward ? knots[last] : knots[degree], true);
    }

    private static double SolveWithinSpan(double start, double end, double requested, double spanLength,
        double relativeTolerance, double absoluteTolerance, Func<double, double, double, double> measureSpan)
    {
        var errorBudget = requested * relativeTolerance;
        var near = start;
        var nearLength = 0d;
        var far = end;
        var farLength = spanLength;
        var fraction = double.IsFinite(spanLength) ? requested / spanLength : .5;
        var parameter = Math.FusedMultiplyAdd(end - start, fraction, start);

        for (var iteration = 0; ; iteration++)
        {
            if (!(Math.Min(near, far) < parameter && parameter < Math.Max(near, far)))
            {
                parameter = SplineKnots.ParameterGridMidpoint(near, far);
                if (parameter == near || parameter == far)
                    break;
            }

            var length = MeasureTravelSpan(start, parameter, relativeTolerance, measureSpan);
            if (Math.Abs(length - requested) <= errorBudget)
                return parameter;
            if (length < requested)
            {
                near = parameter;
                nearLength = length;
            }
            else
            {
                far = parameter;
                farLength = length;
            }

            // Ordinary bisection handles well-scaled parameters. Splitting the
            // representable grid bounds the search even across extreme exponents.
            parameter = iteration < 11 ? near + (far - near) / 2 : SplineKnots.ParameterGridMidpoint(near, far);
        }

        // A length measured across earlier spans can leave a residual smaller than
        // the parameter grid at a knot. Use the full request's tolerance only here.
        var nearError = near == start && !double.IsFinite(spanLength) ? double.PositiveInfinity : Math.Abs(nearLength - requested);
        var farError = Math.Abs(farLength - requested);
        if (Math.Min(nearError, farError) <= absoluteTolerance)
            return nearError <= farError ? near : far;
        throw new ArithmeticException("The requested distance cannot be resolved on a representable, measurable interval.");
    }

    private static double MeasureTravelSpan(double first, double second, double relativeTolerance,
        Func<double, double, double, double> measureSpan)
    {
        try
        {
            var length = measureSpan(Math.Min(first, second), Math.Max(first, second), relativeTolerance);
            return double.IsFinite(length) ? length : double.PositiveInfinity;
        }
        catch (ArithmeticException)
        {
            // A short measurable prefix may still contain the requested distance.
            return double.PositiveInfinity;
        }
    }
}
