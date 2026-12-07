namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Moves the control points to reduce the squared distances from the supplied points to the curve.</summary>
    /// <param name="points">A nonempty span of finite target points in any order.</param>
    /// <param name="options">Endpoint and fairing options. Null uses the default options.</param>
    /// <param name="constraints">Fixed positions or interpolated target points on the active domain.</param>
    /// <returns>The fitted curve and its closest distances to the input points in input order, in model units.</returns>
    /// <remarks>The fit preserves the degree, knot vector, and weights of this curve. This instance is immutable.</remarks>
    /// <exception cref="ArgumentException">The points are invalid or the fixed constraints are missing or incompatible.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An option, fixed parameter, or point index is out of range.</exception>
    /// <exception cref="ArithmeticException">Evaluation or fitting exceeds double-precision range.</exception>
    public (BSplineCurve Curve, double[] Errors) RefitToPoints(ReadOnlySpan<Point3d> points,
        CurveRefitOptions? options = null, ReadOnlySpan<CurveRefitConstraint> constraints = default)
    {
        if (points.IsEmpty)
            throw new ArgumentException("Provide at least one target point.", nameof(points));
        options ??= new();
        if (!Enum.IsDefined(options.Endpoints) || !IsPenalty(options.InitialLengthPenalty) ||
            !IsPenalty(options.FinalLengthPenalty) || !IsPenalty(options.InitialBendingPenalty) ||
            !IsPenalty(options.FinalBendingPenalty))
            throw new ArgumentOutOfRangeException(nameof(options));

        var samples = new RefitSample[points.Length];
        for (var i = 0; i < points.Length; i++)
        {
            if (!points[i].IsFinite)
                throw new ArgumentException("Target points must be finite.", nameof(points));
            var foot = ClosestRefitFoot(points[i]);
            samples[i] = new(foot.Parameters.Min, points[i], foot.Side);
        }

        var fixedPoints = new RefitSample[constraints.Length];
        for (var i = 0; i < constraints.Length; i++)
        {
            var (parameter, index) = constraints[i];
            if (index is { } targetIndex && (uint)targetIndex >= (uint)points.Length)
                throw new ArgumentOutOfRangeException(nameof(constraints), "A fixed point index is outside the target span.");
            if (parameter is { } value)
            {
                if (!(value >= DomainStart && value <= DomainEnd))
                    throw new ArgumentOutOfRangeException(nameof(constraints), "A fixed parameter is outside the active domain.");
                fixedPoints[i] = new(value, index is { } j ? points[j] : Evaluate(value));
            }
            else if (index is { } j)
                fixedPoints[i] = samples[j];
            else
                throw new ArgumentException("A fixed point requires a parameter, a point index, or both.", nameof(constraints));
        }

        var fitted = FitPointSamples(samples, options, fixedPoints);
        var controlMagnitude = 0d;
        if (fixedPoints.Length > 0)
            foreach (var control in fitted._controlPoints)
                controlMagnitude = Math.Max(controlMagnitude, control.MaximumMagnitude);
        foreach (var (parameter, point, side) in fixedPoints)
        {
            var actual = fitted.Evaluate(parameter, side);
            var magnitude = Math.Max(controlMagnitude, point.MaximumMagnitude);
            var tolerance = (256 * PointQueryRoundoff) * magnitude;
            if (actual.OffsetFrom(point).MaximumMagnitude > tolerance)
                throw new ArithmeticException("A fixed point cannot be represented at the available precision.");
        }
        var errors = new double[points.Length];
        for (var i = 0; i < errors.Length; i++)
            errors[i] = fitted.ClosestRefitFoot(points[i]).Distance;
        return (fitted, errors);

        static bool IsPenalty(double value) => value >= 0 && double.IsFinite(value);
    }

    private BSplineCurve? MoveWithinRefitTangentBounds(RefitEqualities constraints, RefitVariables[] controls, int size, double scale)
    {
        // The shortest equality correction can reverse a tangent even when another feasible move exists.
        // Try the active sets of the two lower bounds on the oriented endpoint speeds.
        for (var active = 1; active <= 3; active++)
        {
            var bounded = constraints.Copy();
            if (((active & 1) != 0 && !ActivateBound(bounded, DomainStart)) ||
                ((active & 2) != 0 && !ActivateBound(bounded, DomainEnd)))
                continue;
            if (bounded.CreateInitialMove(size) is { } move &&
                MoveRefitControls(controls, move, scale, 1, CurveRefitEndpointConstraint.TangentDirection, attempts: 1) is { } fitted)
                return fitted;
        }
        return null;

        bool ActivateBound(RefitEqualities bounded, double parameter)
        {
            var derivative = EvaluateWithDerivative(parameter).Derivative;
            if (!derivative.TryNormalizeDirection(out var tangent))
                return false;

            var stride = Degree + 1;
            Span<double> basis = stride <= 64 ? stackalloc double[stride] : new double[stride];
            Span<double> slopes = stride <= 64 ? stackalloc double[stride] : new double[stride];
            var first = SplineBasis.Evaluate(_knots, parameter, basis, slopes);
            NormalizeRefitBasis(first, basis, slopes);
            var row = RefitEqualityRow(controls.AsSpan(first, stride), slopes, size, tangent);
            const double retainedSpeed = 1e-6;
            return bounded.TryAdd(row, (retainedSpeed - 1) * derivative.Divide(scale).Dot(tangent));
        }
    }

    private CurvePointSolution ClosestRefitFoot(Point3d point)
    {
        var solutions = this.SolvePoint(point, new(SingleResult: true));
        return solutions.Length > 0 && double.IsFinite(solutions[0].Distance) ? solutions[0] :
            throw new ArithmeticException("A finite point projection could not be computed.");
    }

    private RefitEqualities CreateRefitConstraints(RefitVariables[] controls, int size, double scale,
        CurveRefitEndpointConstraint endpoints, ReadOnlySpan<RefitSample> fixedPoints)
    {
        var constraints = new RefitEqualities();
        var stride = Degree + 1;
        Span<double> basis = stride <= 64 ? stackalloc double[stride] : new double[stride];
        Span<double> derivative = stride <= 64 ? stackalloc double[stride] : new double[stride];
        foreach (var (parameter, point, side) in fixedPoints)
        {
            var first = SplineBasis.Evaluate(_knots, parameter, basis, [], side);
            NormalizeRefitBasis(first, basis);
            var residual = point.OffsetFrom(Evaluate(parameter, side)).Divide(scale);
            AddRefitEqualities(constraints, controls.AsSpan(first, stride), basis, size, residual);
        }
        if (!IsClamped && endpoints != CurveRefitEndpointConstraint.None)
        {
            ConstrainUnclampedEnd(DomainStart, basis, derivative);
            ConstrainUnclampedEnd(DomainEnd, basis, derivative);
        }
        return constraints;

        void ConstrainUnclampedEnd(double parameter, Span<double> coefficients, Span<double> slopes)
        {
            var first = SplineBasis.Evaluate(_knots, parameter, coefficients, slopes);
            NormalizeRefitBasis(first, coefficients, slopes);
            var active = controls.AsSpan(first, coefficients.Length);
            AddRefitEqualities(constraints, active, coefficients, size, default);
            if (endpoints < CurveRefitEndpointConstraint.TangentDirection)
                return;

            if (endpoints == CurveRefitEndpointConstraint.TangentDirection &&
                EvaluateWithDerivative(parameter).Derivative.TryNormalizeDirection(out var tangent))
            {
                var reference = Math.Abs(tangent.X) < .9 ? new Vector3d(1, 0, 0) : new(0, 1, 0);
                _ = tangent.Cross(reference).TryNormalizeDirection(out var normal);
                AddRefitEquality(constraints, active, slopes, size, normal, 0);
                AddRefitEquality(constraints, active, slopes, size, tangent.Cross(normal), 0);
            }
            else
                AddRefitEqualities(constraints, active, slopes, size, default);
        }
    }

    private static void AddRefitEqualities(RefitEqualities constraints, ReadOnlySpan<RefitVariables> controls,
        ReadOnlySpan<double> coefficients, int size, Vector3d residual)
    {
        AddRefitEquality(constraints, controls, coefficients, size, new(1, 0, 0), residual.X);
        AddRefitEquality(constraints, controls, coefficients, size, new(0, 1, 0), residual.Y);
        AddRefitEquality(constraints, controls, coefficients, size, new(0, 0, 1), residual.Z);
    }

    private static void AddRefitEquality(RefitEqualities constraints, ReadOnlySpan<RefitVariables> controls,
        ReadOnlySpan<double> coefficients, int size, Vector3d axis, double residual)
    {
        if (!constraints.TryAdd(RefitEqualityRow(controls, coefficients, size, axis), residual))
            throw new ArgumentException("The fixed points conflict with another curve refit constraint.");
    }

    private static double[] RefitEqualityRow(ReadOnlySpan<RefitVariables> controls,
        ReadOnlySpan<double> coefficients, int size, Vector3d axis)
    {
        var row = new double[size];
        for (var i = 0; i < controls.Length; i++)
        {
            var control = controls[i];
            for (var j = 0; j < control.Count; j++)
                row[control.Offset + j] = coefficients[i] * axis.Dot(control.Axis(j));
        }
        return row;
    }
}
