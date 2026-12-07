// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SmBSplineCurve::Refine and the squared-distance fit in N_FitCrvApproxPts, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Removes knots and refits the remaining control polygon to samples of this curve.</summary>
    /// <param name="knotTolerance">The finite, nonnegative model-space tolerance used to select the reduced knot vector.</param>
    /// <returns>The refitted curve, or this instance when the input falls below the sampling threshold.</returns>
    /// <remarks>
    /// The fit retains the reduced curve's domain, weights, endpoint positions, and endpoint tangent
    /// directions. Sample parameters can move during fitting. The knot tolerance governs reduction,
    /// and the refit minimizes squared distances from the source samples to the curve.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The knot tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">A curve above degree three requires refitting.</exception>
    /// <exception cref="ArithmeticException">The active curve or its fit exceeds the available precision.</exception>
    public BSplineCurve RefitAfterKnotRemoval(double knotTolerance)
    {
        if (!(knotTolerance >= 0 && double.IsFinite(knotTolerance)))
            throw new ArgumentOutOfRangeException(nameof(knotTolerance));

        var spanSlots = _controlPoints.Length - Degree;
        var samplesPerSpan = Degree + 2;
        while ((long)samplesPerSpan * spanSlots + 1 > 800 && samplesPerSpan > 1)
            samplesPerSpan--;
        while ((long)samplesPerSpan * spanSlots + 1 < 50 && samplesPerSpan < 10)
            samplesPerSpan++;
        if ((long)samplesPerSpan * spanSlots + 1 < 30)
            return this;
        if (Degree > 3)
            throw new NotSupportedException("Refitting after knot removal supports curves of degree one through three.");

        var source = IsClamped ? this : Extract(new(DomainStart, DomainEnd));
        var samples = source.SampleForRefitting(samplesPerSpan);
        var (seed, _) = source.RemoveKnots(knotTolerance);
        return seed.FitPointSamples(samples, new(CurveRefitEndpointConstraint.TangentDirection), []);
    }

    private RefitSample[] SampleForRefitting(int samplesPerSpan)
    {
        var samples = new List<RefitSample>();
        for (var i = Degree; i < _controlPoints.Length; i++)
        {
            var start = _knots[i];
            var end = _knots[i + 1];
            var width = end - start;
            if (width == 0)
                continue;
            for (var j = 0; j < samplesPerSpan; j++)
            {
                var parameter = start + width * (j / (double)samplesPerSpan);
                var side = parameter == end ? SplineKnotSide.Left : SplineKnotSide.Right;
                samples.Add(new(parameter, Evaluate(parameter, side), side));
            }
            if (HasPointQueryBreak(end))
                samples.Add(new(end, Evaluate(end, SplineKnotSide.Left), SplineKnotSide.Left));
        }
        samples.Add(new(DomainEnd, Evaluate(DomainEnd), SplineKnotSide.Left));
        return samples.ToArray();
    }

    private BSplineCurve FitPointSamples(RefitSample[] samples, CurveRefitOptions options, ReadOnlySpan<RefitSample> fixedPoints)
    {
        var controlConstraint = IsClamped ? options.Endpoints : CurveRefitEndpointConstraint.None;
        var controls = CreateRefitVariables(controlConstraint, out var size);

        var anchor = _controlPoints[0];
        var scale = 0d;
        foreach (var sample in samples)
            scale = Math.Max(scale, sample.Point.OffsetFrom(anchor).MaximumMagnitude);
        foreach (var control in _controlPoints)
            scale = Math.Max(scale, control.OffsetFrom(anchor).MaximumMagnitude);
        if (scale == 0)
            return this;
        if (!double.IsFinite(scale))
            throw new ArithmeticException("The curve extent exceeds the finite fitting range.");

        var constraints = CreateRefitConstraints(controls, size, scale, options.Endpoints, fixedPoints);
        var current = this;
        if (constraints.CreateInitialMove(size) is { } initialMove)
        {
            var moved = MoveRefitControls(controls, initialMove, scale, 1, options.Endpoints, attempts: 1);
            if (moved is null && options.Endpoints == CurveRefitEndpointConstraint.TangentDirection)
                moved = MoveWithinRefitTangentBounds(constraints, controls, size, scale);
            current = moved ?? throw new ArgumentException("The fixed points cannot be reached with the endpoint constraints.");
        }
        if (size == 0 || constraints.Count == size)
            return current;

        var guesses = samples.Select(sample => (sample.Parameter, sample.Side)).ToArray();
        if (!ReferenceEquals(current, this))
        {
            for (var i = 0; i < samples.Length; i++)
            {
                var foot = current.ClosestRefitFoot(samples[i].Point);
                guesses[i] = (foot.Parameters.Min, foot.Side);
            }
        }
        var system = new RefitNormalEquations(size, Math.Min(size - 1, 3 * Degree + 2));
        var best = current;
        var bestDistance = double.PositiveInfinity;
        for (var iteration = 1; iteration <= 101; iteration++)
        {
            system.Clear();
            var (distance, sum) = current.AccumulateRefitData(samples, guesses, controls, scale, system);
            if (distance < bestDistance)
                (best, bestDistance) = (current, distance);
            if (iteration == 101 || sum / samples.Length <= 1e-7 / scale)
                break;

            if (Degree == 3 && _weights.Length == 0)
            {
                var fraction = Math.Min((iteration - 1) / 40.0, 1);
                var alpha = options.InitialLengthPenalty + fraction * (options.FinalLengthPenalty - options.InitialLengthPenalty);
                var beta = options.InitialBendingPenalty + fraction * (options.FinalBendingPenalty - options.InitialBendingPenalty);
                if (alpha > 0 || beta > 0)
                    current.AccumulateRefitFairing(controls, anchor, scale, alpha, beta, system);
            }
            if (!system.TrySolve())
                break;
            constraints.ConstrainMove(system);
            var damping = Math.Min(iteration / 40.0, 1);
            var moved = current.MoveRefitControls(controls, system.RightHandSide, scale, damping, options.Endpoints);
            if (moved is null)
                break;
            current = moved;
        }
        return best;
    }

    private RefitVariables[] CreateRefitVariables(CurveRefitEndpointConstraint endpoints, out int size)
    {
        var variables = new RefitVariables[_controlPoints.Length];
        size = 0;
        var end = variables.Length - 1;
        var startDirection = _controlPoints[1].OffsetFrom(_controlPoints[0]);
        var endDirection = _controlPoints[end - 1].OffsetFrom(_controlPoints[end]);
        var hasStart = startDirection.TryNormalizeDirection(out var startAxis);
        var hasEnd = endDirection.TryNormalizeDirection(out var endAxis);
        for (var i = 0; i <= end; i++)
        {
            if (endpoints != CurveRefitEndpointConstraint.None && (i == 0 || i == end))
                continue;
            var startNeighbor = i == 1;
            var endNeighbor = i == end - 1;
            if (endpoints >= CurveRefitEndpointConstraint.TangentDirection && (startNeighbor || endNeighbor))
            {
                if (endpoints == CurveRefitEndpointConstraint.FirstDerivative ||
                    startNeighbor && !hasStart || endNeighbor && !hasEnd)
                    continue;
                if (startNeighbor && endNeighbor && startAxis.Cross(endAxis).Length > 16 * PointQueryRoundoff)
                    continue; // The shared quadratic control is fixed by two distinct tangent lines.
                variables[i] = new(size++, 1, startNeighbor ? startAxis : endAxis);
            }
            else
            {
                variables[i] = new(size, 3, default);
                size += 3;
            }
        }
        return variables;
    }

    private (double Squared, double Distance) AccumulateRefitData(RefitSample[] samples, (double Parameter, SplineKnotSide Side)[] guesses,
        RefitVariables[] controls, double scale, RefitNormalEquations system)
    {
        var stride = Degree + 1;
        Span<double> basis = stride <= 64 ? stackalloc double[stride] : new double[stride];
        Span<Vector3d> jet = stackalloc Vector3d[2];
        var squared = 0.0;
        var distance = 0.0;
        for (var i = 0; i < samples.Length; i++)
        {
            var (parameter, side) = FindRefitFoot(samples[i], guesses[i]);
            guesses[i] = (parameter, side);
            var foot = EvaluateDerivatives(parameter, jet, side);
            var gap = samples[i].Point.OffsetFrom(foot);
            var normalized = gap.Divide(scale);
            squared += normalized.LengthSquared;
            distance += normalized.Length;
            var first = SplineBasis.Evaluate(_knots, parameter, basis, [], side);
            NormalizeRefitBasis(first, basis);
            _ = jet[0].TryNormalizeDirection(out var tangent);
            var bend = new CurveDerivatives3d(foot, jet[0], jet[1]);
            var curvatureProjection = bend.TryGetFrenetFrame(out var frame) ? Math.Abs(gap.Dot(frame.CurvatureVector)) : 0;
            var heldAtBoundary = parameter == DomainStart && normalized.Dot(tangent) < 0 ||
                parameter == DomainEnd && normalized.Dot(tangent) > 0;
            var tangentPenalty = !heldAtBoundary && double.IsFinite(curvatureProjection) ? 1 / (1 + curvatureProjection) : 0;
            var metricGap = normalized.Subtract(tangent.Scale(tangentPenalty * tangent.Dot(normalized)));
            for (var a = 0; a < basis.Length; a++)
            {
                var row = controls[first + a];
                for (var coordinate = 0; coordinate < row.Count; coordinate++)
                {
                    var variable = row.Offset + coordinate;
                    var axis = row.Axis(coordinate);
                    system.RightHandSide[variable] += basis[a] * axis.Dot(metricGap);
                    for (var b = 0; b <= a; b++)
                    {
                        var column = controls[first + b];
                        for (var q = 0; q < column.Count && column.Offset + q <= variable; q++)
                        {
                            var other = column.Axis(q);
                            var metric = axis.Dot(other) - tangentPenalty * axis.Dot(tangent) * other.Dot(tangent);
                            system.Add(variable, column.Offset + q, basis[a] * basis[b] * metric);
                        }
                    }
                }
            }
        }
        return (squared, distance);
    }

    private (double Parameter, SplineKnotSide Side) FindRefitFoot(RefitSample sample, (double Parameter, SplineKnotSide Side) guess)
    {
        var start = Evaluate(guess.Parameter, guess.Side);
        var distance = start.OffsetFrom(sample.Point).Length;
        if (distance <= 1e-12)
            return guess;
        var local = SolveLocalPoint(sample.Point, guess.Parameter);
        if (local is { } point && point.Distance <= distance)
            return (point.Parameters.Min, point.Side);
        return guess;
    }

    private void NormalizeRefitBasis(int first, Span<double> basis, Span<double> derivative = default)
    {
        if (_weights.Length == 0)
            return;
        var scale = 0d;
        for (var i = 0; i < basis.Length; i++)
            if (basis[i] != 0 || !derivative.IsEmpty && derivative[i] != 0)
                scale = Math.Max(scale, _weights[first + i]);
        var sum = 0d;
        var derivativeSum = 0d;
        for (var i = 0; i < basis.Length; i++)
        {
            if (basis[i] != 0)
                basis[i] *= _weights[first + i] / scale;
            sum += basis[i];
            if (!derivative.IsEmpty && derivative[i] != 0)
            {
                derivative[i] *= _weights[first + i] / scale;
                derivativeSum += derivative[i];
            }
        }
        for (var i = 0; i < basis.Length; i++)
        {
            basis[i] /= sum;
            if (!derivative.IsEmpty)
                derivative[i] = (derivative[i] - basis[i] * derivativeSum) / sum;
        }
    }

    private void AccumulateRefitFairing(RefitVariables[] controls, Point3d anchor, double scale, double alpha, double beta,
        RefitNormalEquations system)
    {
        ReadOnlySpan<double> stencil =
        [
            2, -3, 0, 1,
            -3, 6, -3, 0,
            0, -3, 6, -3,
            1, 0, -3, 2,
        ];
        Span<double> coefficients = stackalloc double[16];
        for (var first = 0; first < controls.Length - 3; first++)
        {
            for (var i = 0; i < coefficients.Length; i++)
                coefficients[i] = beta * stencil[i];
            if (alpha > 0)
                AddRefitLengthPenalty(first, alpha, coefficients);
            for (var a = 0; a < 4; a++)
            {
                var row = controls[first + a];
                if (row.Count == 0)
                    continue;
                var target = default(Vector3d);
                for (var b = 0; b < 4; b++)
                    target = target.Add(_controlPoints[first + b].OffsetFrom(anchor).Divide(scale).Scale(coefficients[4 * a + b]));
                for (var coordinate = 0; coordinate < row.Count; coordinate++)
                {
                    var variable = row.Offset + coordinate;
                    var axis = row.Axis(coordinate);
                    system.RightHandSide[variable] -= axis.Dot(target);
                    for (var b = 0; b <= a; b++)
                    {
                        var column = controls[first + b];
                        for (var q = 0; q < column.Count && column.Offset + q <= variable; q++)
                            system.Add(variable, column.Offset + q, coefficients[4 * a + b] * axis.Dot(column.Axis(q)));
                    }
                }
            }
        }
    }

    private void AddRefitLengthPenalty(int first, double alpha, Span<double> coefficients)
    {
        // Integrals of pairwise quadratic basis products over the cubic knot span.
        var start = _knots[first + 3];
        var end = _knots[first + 4];
        var width = end - start;
        if (width == 0)
            return;
        var left = width / (end - _knots[first + 2]);
        var right = width / (_knots[first + 5] - start);
        var weight = alpha * width;
        var i00 = weight * left * left / 5;
        var i01 = weight * left * (10 - 6 * left - right) / 30;
        var i02 = weight * left * right / 30;
        var i11 = weight * (15 - 10 * left - 10 * right + 3 * left * left + left * right + 3 * right * right) / 15;
        var i12 = weight * right * (10 - left - 6 * right) / 30;
        var i22 = weight * right * right / 5;

        coefficients[0] += i00;
        coefficients[1] += i01 - i00;
        coefficients[2] += i02 - i01;
        coefficients[3] -= i02;
        coefficients[5] += i00 - 2 * i01 + i11;
        coefficients[6] += i01 - i02 - i11 + i12;
        coefficients[7] += i02 - i12;
        coefficients[10] += i11 - 2 * i12 + i22;
        coefficients[11] += i12 - i22;
        coefficients[15] += i22;
        for (var row = 1; row < 4; row++)
            for (var column = 0; column < row; column++)
                coefficients[4 * row + column] = coefficients[4 * column + row];
    }

    private BSplineCurve? MoveRefitControls(RefitVariables[] controls, ReadOnlySpan<double> solution, double scale, double damping,
        CurveRefitEndpointConstraint endpoints, int attempts = 16)
    {
        var points = (Point3d[])_controlPoints.Clone();
        for (var attempt = 0; attempt < attempts; attempt++, damping *= .5)
        {
            var changed = false;
            var finite = true;
            for (var i = 0; i < points.Length; i++)
            {
                var variable = controls[i];
                var move = default(Vector3d);
                for (var k = 0; k < variable.Count; k++)
                    move = move.Add(variable.Axis(k).Scale(solution[variable.Offset + k] * damping));
                points[i] = _controlPoints[i].Along(move, scale);
                changed |= points[i] != _controlPoints[i];
                finite &= points[i].IsFinite;
            }
            if (!changed)
                return null;
            if (!finite)
                continue;
            if (endpoints == CurveRefitEndpointConstraint.TangentDirection && IsClamped &&
                (!ControlDirectionRetained(1, 0) || !ControlDirectionRetained(points.Length - 2, points.Length - 1)))
                continue;
            var moved = FromControlNet(Degree, points, _knots, _weights);
            if (endpoints != CurveRefitEndpointConstraint.TangentDirection || IsClamped ||
                TangentRetained(moved, DomainStart) && TangentRetained(moved, DomainEnd))
                return moved;
        }
        return null;

        bool ControlDirectionRetained(int neighbor, int endpoint)
        {
            var original = _controlPoints[neighbor].OffsetFrom(_controlPoints[endpoint]);
            var moved = points[neighbor].OffsetFrom(points[endpoint]);
            return !original.TryNormalizeDirection(out var direction) || moved.Dot(direction) > 0;
        }

        bool TangentRetained(BSplineCurve moved, double parameter) =>
            !EvaluateWithDerivative(parameter).Derivative.TryNormalizeDirection(out var direction) ||
            moved.EvaluateWithDerivative(parameter).Derivative.Dot(direction) > 0;
    }

    private readonly record struct RefitSample(double Parameter, Point3d Point, SplineKnotSide Side = SplineKnotSide.Right);

    private readonly record struct RefitVariables(int Offset, int Count, Vector3d Direction)
    {
        public Vector3d Axis(int coordinate) => Count == 1 ? Direction : coordinate switch
        {
            0 => new(1, 0, 0),
            1 => new(0, 1, 0),
            _ => new(0, 0, 1),
        };
    }
}
