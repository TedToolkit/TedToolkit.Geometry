namespace TedToolkit.Geometry;

/// <summary>Identifies an endpoint of a parameterized curve.</summary>
public enum CurveEnd
{
    /// <summary>The smaller parameter endpoint.</summary>
    Start,
    /// <summary>The larger parameter endpoint.</summary>
    End,
}

public sealed partial class BSplineCurve
{
    /// <summary>Continues an endpoint span by the requested arc length.</summary>
    /// <param name="distance">A finite, nonnegative distance in model units.</param>
    /// <param name="end">The endpoint to extend.</param>
    /// <param name="relativeTolerance">The finite positive relative error allowed in the added length, at most one.</param>
    /// <returns>The extended curve, or this instance for a zero distance.</returns>
    /// <exception cref="ArgumentOutOfRangeException">An argument is invalid.</exception>
    /// <exception cref="ArithmeticException">The requested length is unreachable or could not be resolved at the requested tolerance.</exception>
    public BSplineCurve ExtendByDistance(double distance, CurveEnd end, double relativeTolerance = 1e-8)
    {
        ValidateDistanceArguments(distance, end, relativeTolerance);
        if (distance == 0)
            return this;

        var atStart = end == CurveEnd.Start;
        var boundary = atStart ? DomainStart : DomainEnd;
        var span = SplineBasis.FindSpan(_knots, Degree, boundary);
        var neighbor = _knots[atStart ? span + 1 : span];
        var firstInSpan = span - Degree;
        var constant = true;
        for (var i = firstInSpan + 1; i <= span; i++)
            constant &= _controlPoints[i] == _controlPoints[firstInSpan];
        if (constant)
            throw new ArithmeticException("A constant endpoint span cannot supply a positive arc length.");

        var endPiece = neighbor == (atStart ? DomainEnd : DomainStart)
            ? this
            : atStart ? Split(neighbor).Left : Split(neighbor).Right;
        var step = Math.Abs(neighbor - boundary);
        try
        {
            var speed = endPiece.EvaluateWithDerivative(boundary).Derivative.Length;
            if (speed > 0 && double.IsFinite(speed))
                step = distance / speed;
        }
        catch (ArithmeticException)
        {
            // A derivative outside the finite range can still have an integrable speed.
        }
        var minimumStep = Math.Abs((atStart ? Math.BitDecrement(boundary) : Math.BitIncrement(boundary)) - boundary);
        step = Math.Clamp(step, Math.Min(minimumStep, double.MaxValue), double.MaxValue);

        var low = 0d;
        var high = double.PositiveInfinity;
        var previous = double.NaN;
        for (var iteration = 0; iteration < 2100; iteration++)
        {
            var parameter = atStart ? boundary - step : boundary + step;
            if (parameter == boundary || parameter == previous)
                break;

            previous = parameter;
            if (!TryMeasureExtension(endPiece, parameter, boundary, relativeTolerance, out var length))
            {
                high = step;
            }
            else if (Math.Abs(length - distance) <= distance * relativeTolerance)
            {
                return ExtendToParameter(parameter);
            }
            else if (length > distance)
            {
                high = step;
            }
            else
            {
                low = step;
            }

            var next = double.IsFinite(high) ? low + (high - low) / 2 : Math.Min(2 * step, double.MaxValue);
            if (next == step)
                break;
            step = next;
        }
        throw new ArithmeticException("The continued span cannot supply the requested arc length at this tolerance.");
    }

    /// <summary>Continues an endpoint span by a fraction of this curve's arc length.</summary>
    /// <param name="fraction">A finite, nonnegative multiplier of the original arc length.</param>
    /// <param name="end">The endpoint to extend.</param>
    /// <param name="relativeTolerance">The finite positive relative error allowed in the added length, at most one.</param>
    /// <returns>The extended curve, or this instance for a zero fraction.</returns>
    /// <exception cref="ArgumentOutOfRangeException">An argument is invalid.</exception>
    /// <exception cref="ArithmeticException">The original or extended length cannot be represented to the requested tolerance.</exception>
    public BSplineCurve ExtendByRelativeDistance(double fraction, CurveEnd end, double relativeTolerance = 1e-8)
    {
        ValidateDistanceArguments(fraction, end, relativeTolerance, nameof(fraction));
        if (fraction == 0)
            return this;
        return ExtendByDistance(GetRelativeExtensionLength(fraction, relativeTolerance), end, relativeTolerance);
    }

    private double GetRelativeExtensionLength(double fraction, double relativeTolerance)
    {
        var distance = fraction * GetArcLength(relativeTolerance: relativeTolerance);
        if (!(distance > 0 && double.IsFinite(distance)))
            throw new ArithmeticException("The scaled extension distance is zero or nonfinite.");
        return distance;
    }

    private static void ValidateDistanceArguments(double amount, CurveEnd end, double relativeTolerance, string argumentName = "distance")
    {
        if (!(amount >= 0 && double.IsFinite(amount)))
            throw new ArgumentOutOfRangeException(argumentName);
        if (end is not (CurveEnd.Start or CurveEnd.End))
            throw new ArgumentOutOfRangeException(nameof(end));
        SplineArcLength.ValidateRelativeTolerance(relativeTolerance);
    }

    private static bool TryMeasureExtension(BSplineCurve endPiece, double parameter, double boundary, double relativeTolerance, out double length)
    {
        length = 0;
        if (!double.IsFinite(parameter))
            return false;

        try
        {
            var candidate = endPiece.ExtendToParameter(parameter);
            length = candidate.GetArcLength(new ParameterInterval(boundary, parameter), Math.Max(double.Epsilon, relativeTolerance / 4));
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }
}
