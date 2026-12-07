// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the span decomposition in N_CrvArcLength, USD BRep v1.0.2, for homogeneous control nets.

namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineCurve
{
    /// <summary>Measures the Cartesian arc length over an interval in the active domain.</summary>
    /// <param name="interval">The closed interval to measure, or null for the full active domain.</param>
    /// <param name="relativeTolerance">The positive relative quadrature tolerance, at most one.</param>
    /// <returns>The sum of the lengths of the included smooth spans. A zero-width interval has length zero.</returns>
    /// <remarks>
    /// At a full break the length sums the two sides, excluding the jump. Every included nonempty
    /// span must have a nonzero denominator, including the endpoints used on that span. A common
    /// zero of numerator and denominator is an undefined projection under this contract.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The interval or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A span cannot be projected or integrated to the required tolerance.</exception>
    public double GetArcLength(ParameterInterval? interval = null, double relativeTolerance = 1e-8) =>
        SplineArcLength.Measure(_knots, Degree, interval, relativeTolerance, MeasureArcLengthSpan);

    /// <summary>Maps each section's parameter width to its measured Cartesian arc length.</summary>
    /// <param name="relativeTolerance">The finite positive relative length tolerance, at most one.</param>
    /// <returns>The reparameterized curve with a zero active start, or this instance when its knots already match.</returns>
    /// <remarks>
    /// Sections are separated by interior knots whose multiplicity is at least the degree.
    /// The weighted control net is preserved. Exterior knots follow the nearest section's affine map.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A section is stationary or unprojectable, or the length or mapped knots cannot be represented.</exception>
    public HomogeneousBSplineCurve ReparameterizeByArcLength(double relativeTolerance = 1e-8)
    {
        var knots = SplineArcLength.Reparameterize(_knots, Degree, relativeTolerance, GetArcLength);
        return _knots.AsSpan().SequenceEqual(knots) ? this : new(Degree, _controls, knots);
    }

    /// <summary>Finds the parameter reached by traveling a signed Cartesian arc length.</summary>
    /// <param name="startParameter">A finite start parameter in the closed active domain.</param>
    /// <param name="distance">The finite model-space distance. A negative value travels toward lower parameters.</param>
    /// <param name="relativeTolerance">The positive relative length tolerance, at most one.</param>
    /// <returns>The parameter and whether the requested distance exceeds the measured length available in that direction.</returns>
    /// <remarks>
    /// Zero distance returns the start. Travel excludes positional jumps and stops at the first parameter
    /// in the travel direction that reaches the distance. Only the traversed interval must have defined
    /// projection. If that interval cannot be verified before a pole, the operation fails.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">An input is out of range.</exception>
    /// <exception cref="ArithmeticException">The needed length, projection, or parameter cannot be resolved to the requested tolerance.</exception>
    public (double Parameter, bool PastEnd) FindParameterAtArcLength(double startParameter, double distance,
        double relativeTolerance = 1e-8) =>
        SplineArcLength.FindParameter(_knots, Degree, startParameter, distance, relativeTolerance, MeasureArcLengthSpan);

    private double MeasureBezierArcLength(ProjectiveControl[] controls, double relativeTolerance)
    {
        var length = 0d;
        VisitProjectedBezierPieces(controls, (piece, _) => AccumulateLength(piece), balanceWeights: true);
        return length;

        void AccumulateLength(ProjectiveControl[] piece)
        {
            var chord = DifferenceProduct(piece[^1], piece[0]);
            var chordLength = Math.Abs(chord.SquaredSpatialNorm().SquareRoot().Divide(chord.Weight).ToDouble());
            length += piece.Length <= 2 ? chordLength : Math.Max(chordLength, IntegrateBezierSpeed(piece, relativeTolerance));
        }
    }

    private static void VisitProjectedBezierPieces(ProjectiveControl[] controls,
        Action<ProjectiveControl[], ParameterInterval?>? visit = null, bool balanceWeights = false,
        ParameterInterval? bounds = null)
    {
        var remainingSplits = 8192;
        var pending = new Stack<(ProjectiveControl[] Controls, int Depth, ParameterInterval? Bounds)>();
        pending.Push((controls, 0, bounds));
        while (pending.TryPop(out var piece))
        {
            controls = piece.Controls;
            var first = controls[0];
            var last = controls[^1];
            if (first.Weight.IsZero || last.Weight.IsZero ||
                Math.Sign(first.Weight.Significand) != Math.Sign(last.Weight.Significand))
                throw new ArithmeticException("The measured span contains a zero homogeneous denominator.");
            if (!HasFiniteProjection(first) || !HasFiniteProjection(last))
                throw new ArithmeticException("A projected span endpoint exceeds the finite coordinate range.");

            var oneSign = Math.Abs(WeightSign(controls)) == 1;
            if (oneSign && (!balanceWeights || controls.Length <= 2 || HasComparableWeights(controls)))
            {
                visit?.Invoke(controls, piece.Bounds);
                continue;
            }

            if ((!oneSign && piece.Depth >= 48) || remainingSplits-- == 0)
                throw new ArithmeticException("The homogeneous denominator could not be bounded away from zero on the span.");

            // Splitting first also resolves steep parameterizations near a very small endpoint weight.
            ParameterInterval? leftBounds = null;
            ParameterInterval? rightBounds = null;
            var fraction = .5;
            if (piece.Bounds is { } range)
            {
                var middle = range.Evaluate(.5);
                if (!(range.Min < middle && middle < range.Max))
                    throw new ArithmeticException("The homogeneous span has no representable subdivision parameter.");
                leftBounds = new(range.Min, middle);
                rightBounds = new(middle, range.Max);
                fraction = (middle - range.Min) / range.Length;
            }
            var (left, right) = SplitBezier(controls, fraction);
            pending.Push((right, piece.Depth + 1, rightBounds));
            pending.Push((left, piece.Depth + 1, leftBounds));
        }
    }

    private static bool HasComparableWeights(ReadOnlySpan<ProjectiveControl> controls)
    {
        var smallest = controls[0].Weight;
        var largest = smallest;
        foreach (var control in controls[1..])
        {
            if (control.Weight.MagnitudeWithin(smallest))
                smallest = control.Weight;
            if (largest.MagnitudeWithin(control.Weight))
                largest = control.Weight;
        }
        return largest.MagnitudeWithin(smallest.Multiply(ScaledNumber.From(16)));
    }

    private static bool HasFiniteProjection(ProjectiveControl control) =>
        double.IsFinite(control.X.Divide(control.Weight).ToDouble()) &&
        double.IsFinite(control.Y.Divide(control.Weight).ToDouble()) &&
        double.IsFinite(control.Z.Divide(control.Weight).ToDouble());

    private static double IntegrateBezierSpeed(ProjectiveControl[] controls, double relativeTolerance)
    {
        var degree = controls.Length - 1;
        var anchor = controls[0];
        var centered = new ProjectiveControl[controls.Length];
        // Translate using homogeneous cross products so nearly constant pieces do not
        // lose their small velocity to cancellation at each quadrature sample.
        for (var i = 0; i < centered.Length; i++)
            centered[i] = DifferenceProduct(controls[i], anchor) with { Weight = controls[i].Weight };
        var workspace = degree >= 24 ? new ProjectiveControl[controls.Length] : null;
        return SplineArcLength.IntegrateSpan(0, 1, relativeTolerance, ScaledSpeed);

        double ScaledSpeed(double parameter, SplineKnotSide _, double width)
        {
            Span<ProjectiveControl> work = workspace is null ? stackalloc ProjectiveControl[controls.Length] : workspace;
            centered.AsSpan().CopyTo(work);
            for (var remaining = degree; remaining > 1; remaining--)
                for (var i = 0; i < remaining; i++)
                    work[i] = ProjectiveControl.Blend(work[i], work[i + 1], parameter);

            // The last de Casteljau pair gives the homogeneous first derivative.
            // Form the quotient-rule cross product before rounding any derivative to double.
            var value = ProjectiveControl.Blend(work[0], work[1], parameter);
            var cross = DifferenceProduct(work[1], work[0]);
            var speed = cross.SquaredSpatialNorm().SquareRoot().Multiply(ScaledNumber.From(degree * width));
            return Math.Abs(speed.Divide(value.Weight.Multiply(value.Weight).Multiply(anchor.Weight)).ToDouble());
        }
    }

    private double MeasureArcLengthSpan(double start, double end, double relativeTolerance)
    {
        var controls = new ProjectiveControl[Degree + 1];
        ReadBezier(start, end, controls);
        return MeasureBezierArcLength(controls, relativeTolerance);
    }

    internal void ValidateFiniteProjection(ParameterInterval domain) =>
        VisitBezierSpans(domain, reversed: false, (controls, _) => VisitProjectedBezierPieces(controls));

    private void VisitBezierSpans(ParameterInterval domain, bool reversed, Action<ProjectiveControl[], ParameterInterval> visit) =>
        VisitBezierSpans(_knots, Degree, _controls, default, domain, reversed, visit);

    private static void VisitBezierSpans(ReadOnlySpan<double> knots, int degree, ReadOnlySpan<HomogeneousPoint3d> homogeneous,
        ReadOnlySpan<ProjectiveControl> source, ParameterInterval domain, bool reversed, Action<ProjectiveControl[], ParameterInterval> visit)
    {
        var controls = new ProjectiveControl[degree + 1];
        var start = reversed ? domain.Max : domain.Min;
        var stop = reversed ? domain.Min : domain.Max;
        var span = SplineBasis.FindSpan(knots, degree, start, reversed ? SplineKnotSide.Left : SplineKnotSide.Right);
        while (start != stop)
        {
            var end = reversed ? Math.Max(stop, knots[span--]) : Math.Min(stop, knots[++span]);
            if (start != end)
            {
                ReadBezier(knots, degree, homogeneous, source, Math.Min(start, end), Math.Max(start, end), controls);
                if (reversed)
                    Array.Reverse(controls);
                visit(controls, new(start, end));
            }
            start = end;
        }
    }
}
