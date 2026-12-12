// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Arc-length behavior follows N_CrvArcLength and the distance extension in USD BRep v1.0.2.
// The rounded quadrature follows Curve::length in curve/curve/p5.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    private const double ShortChordParameterThreshold = 1e-12;

    /// <summary>Integrates the speed over an interval in the active domain.</summary>
    /// <param name="interval">The interval to measure, or null to use the full active domain.</param>
    /// <param name="relativeTolerance">The finite positive relative integration tolerance, at most one.</param>
    /// <returns>The sum of the arc lengths of the smooth spans in the interval.</returns>
    /// <remarks>Integrates each knot span with its own derivative. Positional jumps at knots are excluded.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The interval or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The length could not be computed to the requested tolerance.</exception>
    public double GetArcLength(ParameterInterval? interval = null, double relativeTolerance = 1e-8)
    {
        var range = interval ?? new(DomainStart, DomainEnd);
        return SplineArcLength.Measure(_knots, Degree, range, relativeTolerance, MeasureInteriorSpan);

        double MeasureInteriorSpan(double start, double end, double accuracy)
        {
            // Curve::length integrates its cache spans in the original parameter clock.
            // Keep the scalar integrator's no-step result for complete interior spans
            // before the speed evaluator rescales them to a unit chart. Explicit end
            // intervals still use the short-chord or scaled single-span calculation.
            if (Degree > 1 && start > range.Min && end < range.Max && OdeIntegrator.ScalarIntervalReturnsZero(start, end))
                return 0;
            return MeasureArcLengthSpan(start, end, accuracy);
        }
    }

    internal double MeasureArcLengthAbsolute(ParameterInterval interval, double accuracy) =>
        SplineArcLength.MeasureAbsolute(_knots, Degree, interval, accuracy,
            (start, end, tolerance) => Degree == 1
                ? MeasureLinearLength(SplineBasis.FindSpan(_knots, Degree, start), start, end)
                : SplineArcLength.IntegrateSpanAbsolute(start, end, tolerance, ScaledSpeed));

    /// <summary>Finds the parameter reached by traveling a signed arc length from a start parameter.</summary>
    /// <param name="startParameter">A finite start parameter in the closed active domain.</param>
    /// <param name="distance">The finite model-space distance. A negative value travels toward lower parameters.</param>
    /// <param name="relativeTolerance">The positive relative length tolerance, at most one.</param>
    /// <returns>The parameter and whether the requested distance exceeds the measured length available in that direction.</returns>
    /// <remarks>
    /// Zero distance returns the start. Travel excludes positional jumps at knots and stops at the first
    /// parameter in the travel direction that reaches the distance. An overrun returns the domain boundary.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">An input is out of range.</exception>
    /// <exception cref="ArithmeticException">The needed length or parameter cannot be resolved to the requested tolerance.</exception>
    public (double Parameter, bool PastEnd) FindParameterAtArcLength(double startParameter, double distance,
        double relativeTolerance = 1e-8) =>
        SplineArcLength.FindParameter(_knots, Degree, startParameter, distance, relativeTolerance, MeasureArcLengthSpan);

    private double MeasureArcLengthSpan(double start, double end, double relativeTolerance)
    {
        var span = SplineBasis.FindSpan(_knots, Degree, start);
        if (Degree == 1)
            return MeasureLinearLength(span, start, end);
        if (end - start < ShortChordParameterThreshold && TryMeasureShortQuadraticChord(span, start, end, relativeTolerance, out var chord))
            return chord;

        BSplineSpanSpeed speed;
        double estimate;
        try
        {
            speed = new(this, span);
            if (speed.IsConstant)
                return 0;
            estimate = EstimateArcLength(speed, start, end);
        }
        catch (ArithmeticException)
        {
            // The span may support a finite, scaled derivative even when its
            // unscaled derivative controls or displacement polygon cannot be stored.
            return SplineArcLength.IntegrateSpan(start, end, relativeTolerance, ScaledSpeed);
        }

        var width = end - start;
        var widthPower = Math.ILogB(width);
        var unitWidth = Math.ScaleB(width, -widthPower);
        var lengthPower = estimate > 0 ? Math.ILogB(estimate) : Math.ILogB(speed.RoundingBound) + widthPower;
        var speedPower = widthPower - lengthPower;
        var rounding = Math.ScaleB(speed.RoundingBound, speedPower) * unitWidth;
        if (!double.IsFinite(rounding))
            return SplineArcLength.IntegrateSpan(start, end, relativeTolerance, ScaledSpeed);

        // The span's five chords bound its share of the curve length from below.
        // At half accuracy, that share and each step's increment give a total
        // error budget proportional to the length. Unit charts keep small
        // knots and small model coordinates away from the integrator's scale floor.
        var accuracy = Math.Max(double.Epsilon, relativeTolerance / 2);
        var rate = Math.ScaleB(estimate, -lengthPower);
        // Leave headroom for the geometry consumers of the shared relative-length API.
        // For tight requests, the native half-budget governs the attainable accuracy.
        var guardedAccuracy = Math.Min(accuracy, Math.Max(accuracy / 16, Math.Max(1e-11, rounding)));
        try
        {
            return Integrate(guardedAccuracy);
        }
        catch (ArithmeticException) when (guardedAccuracy < accuracy)
        {
            return Integrate(accuracy);
        }

        double Integrate(double tolerance) =>
            Math.ScaleB(OdeIntegrator.IntegrateScalar(0, 1, tolerance, Evaluate, rounding, rate), lengthPower);
        double Evaluate(double fraction) => Math.ScaleB(speed.Evaluate(double.Lerp(start, end, fraction)), speedPower) * unitWidth;
    }

    internal bool TryMeasureShortQuadraticChord(int span, double start, double end, double relativeTolerance, out double length)
    {
        length = 0;
        if (Degree != 2 || _weights.Length != 0 || span < Degree || span >= _controlPoints.Length)
            return false;
        var lower = _knots[span];
        var upper = _knots[span + 1];
        var width = ((RoundedInterval)upper).TightSubtract(lower);
        var step = ((RoundedInterval)end).TightSubtract(start);
        if (!(lower <= start && end <= upper && width.Low > 0 && step.Low > 0 && step.High < ShortChordParameterThreshold) ||
            _knots[span - 1] != lower || _knots[span + 2] != upper)
            return false;

        var first = _controlPoints[span - 2];
        var middle = _controlPoints[span - 1];
        var last = _controlPoints[span];
        var direction = Difference(middle, first);
        var change = Difference(last, middle) - direction;
        var from = ((RoundedInterval)start).TightSubtract(lower).TightDivide(width);
        var to = ((RoundedInterval)end).TightSubtract(lower).TightDivide(width);
        var center = from.TightAdd(to).TightMultiply(.5);
        var increment = step.TightDivide(width);

        // The average derivative of a quadratic is its derivative at the midpoint.
        // Use this chord in difference form, independent of the model origin.
        var velocity = (direction + change * center) * 2;
        var chord = velocity.ScaledLength().TightMultiply(increment);
        if (!(chord.IsFinite && chord.Low > 0))
            return false;

        // Integrating the norm of the affine velocity's departure from its average
        // bounds length minus chord by |2 * change| times increment squared over four.
        var excess = change.ScaledLength().TightMultiply(increment).TightMultiply(increment).TightMultiply(.5);
        var error = ((RoundedInterval)chord.High).TightSubtract(chord.Low).TightAdd(excess).High;
        var budget = ((RoundedInterval)chord.Low).TightMultiply(relativeTolerance).Low;
        if (!(error <= budget))
            return false;
        length = chord.Low;
        return true;

        static RoundedVector3d Difference(Point3d a, Point3d b) =>
            new(Subtract(a.X, b.X), Subtract(a.Y, b.Y), Subtract(a.Z, b.Z));

        static RoundedInterval Subtract(double a, double b)
        {
            var (value, remainder) = FloatingPointExpansion.AddWithResidual(a, -b);
            if (!double.IsFinite(value) || !double.IsFinite(remainder))
                return RoundedInterval.Whole;
            return new(remainder < 0 ? Math.BitDecrement(value) : value, remainder > 0 ? Math.BitIncrement(value) : value);
        }
    }

    private static double EstimateArcLength(BSplineSpanSpeed speed, double start, double end)
    {
        var previous = speed.EvaluateOffset(start);
        var sum = new CompensatedSum();
        for (var i = 1; i <= 5; i++)
        {
            var current = speed.EvaluateOffset(double.Lerp(start, end, i / 5d));
            sum.Add(current.Subtract(previous).Length);
            previous = current;
        }
        if (!double.IsFinite(sum.Value))
            throw new ArithmeticException("The span chord estimate exceeds the finite coordinate range.");
        return sum.Value;
    }

    private double MeasureLinearLength(int span, double start, double end)
    {
        var lower = _knots[span];
        var upper = _knots[span + 1];
        var first = _controlPoints[span - 1];
        var last = _controlPoints[span];
        var chord = last.OffsetFrom(first).Length;
        if (start == lower && end == upper)
            return chord;

        var interval = ScaledNumber.From(upper - lower);
        var width = ScaledNumber.From(end - start);
        var length = double.IsFinite(chord) ? ScaledNumber.From(chord) :
            ScaledVector3d.From(last.OffsetFrom(default)).Subtract(ScaledVector3d.From(first.OffsetFrom(default))).Length;
        if (_weights.Length == 0)
            return length.Multiply(width).Divide(interval).ToDouble();

        // Subtract the two rational interpolation fractions algebraically so
        // distinct subinterval endpoints still measure a short, translated chord.
        var a = ScaledNumber.From(_weights[span - 1]);
        var b = ScaledNumber.From(_weights[span]);
        var factor = a.Multiply(b).Multiply(width).Multiply(interval).Divide(Denominator(start).Multiply(Denominator(end)));
        return length.Multiply(factor).ToDouble();

        ScaledNumber Denominator(double parameter) =>
            a.Multiply(ScaledNumber.From(upper - parameter)).Add(b.Multiply(ScaledNumber.From(parameter - lower)));
    }

    private double ScaledSpeed(double parameter, SplineKnotSide side, double width) =>
        EvaluateWithDerivative(parameter, side).Derivative.Scale(width).Length;

    // Native patch-fan sizing uses the Bézier chord/control-polygon estimate in N_BezCalcLength.
    internal double GetSubdivisionArcLength(double relativeTolerance)
    {
        var domain = new ParameterInterval(DomainStart, DomainEnd);
        var bezier = RefinePointQuerySpans(domain);
        var box = new Bounds3d(_controlPoints[0]);
        foreach (var point in _controlPoints.AsSpan(1))
            box = box.Include(point);
        var spanCount = 0;
        for (var i = Degree; i < bezier._controlPoints.Length; i++)
        {
            if (bezier._knots[i] < bezier._knots[i + 1])
                spanCount++;
        }
        var budget = 2 * relativeTolerance * box.Size.Length / spanCount;
        var total = 0d;
        for (var i = Degree; i < bezier._controlPoints.Length; i++)
        {
            if (bezier._knots[i] < bezier._knots[i + 1])
                total += MeasureBezierLengthBounds(bezier._controlPoints.AsSpan(i - Degree, Degree + 1), budget, 0).Sum;
        }
        return .5 * total;
    }

    private static (double Sum, double Gap) MeasureBezierLengthBounds(ReadOnlySpan<Point3d> controls, double budget, int depth)
    {
        var chord = controls[^1].OffsetFrom(controls[0]).Length;
        var polygon = 0d;
        for (var i = 1; i < controls.Length; i++)
            polygon += controls[i].OffsetFrom(controls[i - 1]).Length;
        var gap = Math.Abs(polygon - chord);
        if (gap <= budget)
            return (polygon + chord, gap);
        if (depth == 20)
            throw new ArithmeticException("The subdivision length exceeds the available error budget.");

        var work = controls.ToArray();
        var first = new Point3d[controls.Length];
        var last = new Point3d[controls.Length];
        first[0] = work[0];
        last[^1] = work[^1];
        for (var level = 1; level < controls.Length; level++)
        {
            var end = controls.Length - level - 1;
            for (var i = 0; i <= end; i++)
                work[i] = work[i].Midpoint(work[i + 1]);
            first[level] = work[0];
            last[end] = work[end];
        }
        var (leftSum, leftGap) = MeasureBezierLengthBounds(first, .5 * budget, depth + 1);
        var (rightSum, rightGap) = MeasureBezierLengthBounds(last, budget - leftGap, depth + 1);
        return (leftSum + rightSum, leftGap + rightGap);
    }
}
