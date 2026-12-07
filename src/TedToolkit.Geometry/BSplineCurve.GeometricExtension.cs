// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts NL_G1 and NL_G2 extension in NL_CrvAdv.cpp, USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>Specifies how an extension joins the original curve.</summary>
public enum CurveExtensionMode
{
    /// <summary>Continues the polynomial or rational endpoint span.</summary>
    MaximumContinuity,
    /// <summary>Appends a straight segment along the endpoint tangent (G1).</summary>
    Tangent,
    /// <summary>Reflects part of the curve across its endpoint normal plane (G2 for a regular join).</summary>
    Reflection,
}

public sealed partial class BSplineCurve
{
    /// <summary>Extends the curve to an exterior parameter with the chosen join construction.</summary>
    /// <param name="parameter">A finite exterior parameter, or an endpoint for a zero extension.</param>
    /// <param name="mode">The continuation, tangent, or reflection rule.</param>
    /// <returns>The extended curve in the original parameterization.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or mode is invalid.</exception>
    /// <exception cref="ArithmeticException">The selected construction cannot produce a finite extension with a defined join.</exception>
    public BSplineCurve ExtendToParameter(double parameter, CurveExtensionMode mode)
    {
        ValidateExtensionMode(mode);
        if (mode == CurveExtensionMode.MaximumContinuity)
            return ExtendToParameter(parameter);
        if (!double.IsFinite(parameter) || (DomainStart < parameter && parameter < DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (parameter == DomainStart || parameter == DomainEnd)
            return this;

        var atStart = parameter < DomainStart;
        var clamped = ClampEndpoint(atStart);
        if (mode == CurveExtensionMode.Reflection)
            return clamped.ExtendReflectionTo(parameter, atStart);

        var boundary = atStart ? DomainStart : DomainEnd;
        var direction = clamped.GetExtensionDirection(atStart, allowStationary: true, out var chord, out var spanWidth);
        var distance = ScaledRatio(chord, Math.Abs(parameter - boundary), spanWidth);
        return clamped.AppendTangent(parameter, atStart, direction, distance, relativeTolerance: null);
    }

    /// <summary>Extends the chosen end by an arc length using the supplied join construction.</summary>
    /// <param name="distance">A finite, nonnegative distance in model units.</param>
    /// <param name="end">The endpoint to extend.</param>
    /// <param name="mode">The continuation, tangent, or reflection rule.</param>
    /// <param name="relativeTolerance">The finite positive relative tolerance on the added length, at most one.</param>
    /// <returns>The extended curve, or this instance for a zero length.</returns>
    /// <exception cref="ArgumentOutOfRangeException">An argument is invalid.</exception>
    /// <exception cref="ArithmeticException">The selected construction cannot supply the requested length at this tolerance.</exception>
    public BSplineCurve ExtendByDistance(double distance, CurveEnd end, CurveExtensionMode mode, double relativeTolerance = 1e-8)
    {
        ValidateExtensionMode(mode);
        if (mode == CurveExtensionMode.MaximumContinuity)
            return ExtendByDistance(distance, end, relativeTolerance);
        ValidateDistanceArguments(distance, end, relativeTolerance);
        if (distance == 0)
            return this;

        var atStart = end == CurveEnd.Start;
        var clamped = ClampEndpoint(atStart);
        if (mode == CurveExtensionMode.Reflection)
            return clamped.ExtendReflectionByLength(distance, atStart, relativeTolerance);

        var boundary = atStart ? DomainStart : DomainEnd;
        var direction = clamped.GetExtensionDirection(atStart, allowStationary: true, out var chord, out var spanWidth);
        var increment = ScaledRatio(distance, spanWidth, chord, Degree);
        // The distance entry point retains the pinned minimum parameter separation.
        increment = Math.Max(increment, (DomainEnd - DomainStart) * 1e-6);
        var parameter = atStart ? boundary - increment : boundary + increment;
        return clamped.AppendTangent(parameter, atStart, direction, distance, relativeTolerance);
    }

    /// <summary>Extends the chosen end by a fraction of the original arc length.</summary>
    /// <param name="fraction">A finite, nonnegative multiplier of the source arc length.</param>
    /// <param name="end">The endpoint to extend.</param>
    /// <param name="mode">The continuation, tangent, or reflection rule.</param>
    /// <param name="relativeTolerance">The finite positive relative tolerance on the added length, at most one.</param>
    /// <returns>The extended curve, or this instance for a zero fraction.</returns>
    /// <exception cref="ArgumentOutOfRangeException">An argument is invalid.</exception>
    /// <exception cref="ArithmeticException">The requested length cannot be supplied to the specified tolerance.</exception>
    public BSplineCurve ExtendByRelativeDistance(double fraction, CurveEnd end, CurveExtensionMode mode,
        double relativeTolerance = 1e-8)
    {
        ValidateExtensionMode(mode);
        ValidateDistanceArguments(fraction, end, relativeTolerance, nameof(fraction));
        if (fraction == 0)
            return this;

        return ExtendByDistance(GetRelativeExtensionLength(fraction, relativeTolerance), end, mode, relativeTolerance);
    }

    private static void ValidateExtensionMode(CurveExtensionMode mode)
    {
        if (mode is not (CurveExtensionMode.MaximumContinuity or CurveExtensionMode.Tangent or CurveExtensionMode.Reflection))
            throw new ArgumentOutOfRangeException(nameof(mode));
    }

    private BSplineCurve AppendTangent(double parameter, bool atStart, Vector3d direction, double distance, double? relativeTolerance)
    {
        var boundary = atStart ? DomainStart : DomainEnd;
        if (!double.IsFinite(parameter) || parameter == boundary || !double.IsFinite(distance) || !(distance > 0))
            throw new ArithmeticException("The tangent extension is outside the finite geometry or parameter range.");

        var endpoint = atStart ? _controlPoints[0] : _controlPoints[^1];
        var extension = new Point3d(
            Math.FusedMultiplyAdd(direction.X, distance, endpoint.X),
            Math.FusedMultiplyAdd(direction.Y, distance, endpoint.Y),
            Math.FusedMultiplyAdd(direction.Z, distance, endpoint.Z));
        if (!extension.IsFinite || extension == endpoint)
            throw new ArithmeticException("The extended endpoint cannot be represented.");

        if (relativeTolerance is { } tolerance && Math.Abs(extension.OffsetFrom(endpoint).Length - distance) > tolerance * distance)
            throw new ArithmeticException("Rounding the tangent endpoint exceeds the requested length tolerance.");

        var points = new Point3d[Degree + 1];
        var weights = _weights.Length == 0 ? [] : new double[points.Length];
        var first = atStart ? extension : endpoint;
        var last = atStart ? endpoint : extension;
        var firstWeight = _weights.Length == 0 ? 1 : _weights[atStart ? 1 : _weights.Length - 1];
        var lastWeight = _weights.Length == 0 ? 1 : _weights[atStart ? 0 : _weights.Length - 2];
        for (var i = 0; i <= Degree; i++)
        {
            var (point, weight) = SplineControlNet.BlendCartesian(first, last, firstWeight, lastWeight, Degree - i, i, Degree);
            points[i] = point;
            if (weights.Length != 0)
                weights[i] = weight;
        }

        var knots = new double[points.Length + Degree + 1];
        knots.AsSpan(0, Degree + 1).Fill(Math.Min(parameter, boundary));
        knots.AsSpan(Degree + 1).Fill(Math.Max(parameter, boundary));
        if (!double.IsFinite(knots[^1] - knots[0]))
            throw new ArithmeticException("The tangent span exceeds the finite parameter range.");
        var piece = FromControlNet(Degree, points, knots, weights);
        return atStart ? JoinExtension(piece, this) : JoinExtension(this, piece);
    }

    private BSplineCurve ExtendReflectionTo(double parameter, bool atStart)
    {
        var curve = this;
        while (true)
        {
            var boundary = atStart ? curve.DomainStart : curve.DomainEnd;
            var far = atStart ? curve.DomainEnd : curve.DomainStart;
            if (!double.IsFinite(parameter - far))
                throw new ArithmeticException("The reflection exceeds the finite parameter range.");

            if (Math.Abs(parameter - boundary) <= Math.Abs(boundary - far))
            {
                var cut = Math.Clamp(boundary + (boundary - parameter), curve.DomainStart, curve.DomainEnd);
                return curve.AppendReflection(parameter, cut, atStart, allowStationary: false);
            }

            curve = curve.AppendReflection(boundary + (boundary - far), far, atStart, allowStationary: false);
        }
    }

    private BSplineCurve ExtendReflectionByLength(double distance, bool atStart, double relativeTolerance)
    {
        var curve = this;
        var originalBoundary = atStart ? DomainStart : DomainEnd;
        var integrationTolerance = Math.Max(double.Epsilon, relativeTolerance / 4);
        var remaining = distance;
        var length = curve.GetArcLength(relativeTolerance: integrationTolerance);
        if (length == 0)
            throw new ArithmeticException("A zero-length curve cannot supply a reflected extension.");

        while (remaining > length)
        {
            var boundary = atStart ? curve.DomainStart : curve.DomainEnd;
            var far = atStart ? curve.DomainEnd : curve.DomainStart;
            curve = curve.AppendReflection(boundary + (boundary - far), far, atStart, allowStationary: true);
            remaining -= length;
            length = curve.GetArcLength(relativeTolerance: integrationTolerance);
        }

        var start = atStart ? curve.DomainStart : curve.DomainEnd;
        var other = atStart ? curve.DomainEnd : curve.DomainStart;
        var cut = other;
        if (Math.Abs(length - remaining) > distance * relativeTolerance / 2)
        {
            var solver = new LocalSolver1d(EvaluateLength);
            var solution = solver.SolveByBisection(start, -remaining, other, length - remaining, maximumSubdivisions: 1200);
            if (!solution.HasSolution || Math.Abs(solution.Value) > distance * relativeTolerance / 2)
                throw new ArithmeticException("The reflected length cannot be resolved at this tolerance.");
            cut = solution.Parameter;
        }

        var result = curve.AppendReflection(start + (start - cut), cut, atStart, allowStationary: true);
        var extendedBoundary = atStart ? result.DomainStart : result.DomainEnd;
        var addedLength = result.GetArcLength(new ParameterInterval(originalBoundary, extendedBoundary), integrationTolerance);
        if (Math.Abs(addedLength - distance) > distance * relativeTolerance)
            throw new ArithmeticException("The reflected control net cannot represent the requested length to this tolerance.");
        return result;

        bool EvaluateLength(double parameter, bool signalErrors, out LocalFunctionSample sample)
        {
            var partial = curve.GetArcLength(new ParameterInterval(start, parameter), integrationTolerance);
            var residual = partial - remaining;
            sample = new(residual, double.NaN, Math.Abs(residual) <= distance * relativeTolerance / 2);
            return true;
        }
    }

    private BSplineCurve AppendReflection(double parameter, double cut, bool atStart, bool allowStationary)
    {
        var boundary = atStart ? DomainStart : DomainEnd;
        if (!double.IsFinite(parameter) || parameter == boundary || cut == boundary)
            throw new ArithmeticException("The reflected span needs distinct finite endpoints.");

        var part = Extract(new ParameterInterval(boundary, cut));
        var normal = GetExtensionDirection(atStart, allowStationary, out _, out _);
        var endpoint = atStart ? _controlPoints[0] : _controlPoints[^1];
        var points = new Point3d[part._controlPoints.Length];
        var weights = (double[])part._weights.Clone();
        Array.Reverse(weights);
        for (var i = 0; i < points.Length; i++)
        {
            var source = part._controlPoints[^(i + 1)];
            var distance = source.OffsetFrom(endpoint).Dot(normal);
            var reflected = new Point3d(
                Math.FusedMultiplyAdd(-2 * normal.X, distance, source.X),
                Math.FusedMultiplyAdd(-2 * normal.Y, distance, source.Y),
                Math.FusedMultiplyAdd(-2 * normal.Z, distance, source.Z));
            if (!reflected.IsFinite)
                throw new ArithmeticException("A reflected control point exceeds the finite coordinate range.");
            points[i] = reflected;
        }

        var knots = new double[part._knots.Length];
        for (var i = 0; i < knots.Length; i++)
        {
            var original = part._knots[^(i + 1)];
            knots[i] = original == cut ? parameter : boundary + (boundary - original);
            if (i > 0 && original != part._knots[^i] && knots[i] <= knots[i - 1])
                throw new ArithmeticException("The reflection would collapse a knot span.");
        }
        if (!double.IsFinite(knots[^1] - knots[0]))
            throw new ArithmeticException("The reflected span exceeds the finite parameter range.");
        var piece = FromControlNet(Degree, points, knots, weights);
        return atStart ? JoinExtension(piece, this) : JoinExtension(this, piece);
    }

    private Vector3d GetExtensionDirection(bool atStart, bool allowStationary, out double chord, out double spanWidth)
    {
        var boundary = atStart ? DomainStart : DomainEnd;
        var span = SplineBasis.FindSpan(_knots, Degree, boundary);
        spanWidth = _knots[span + 1] - _knots[span];
        var endpoint = atStart ? _controlPoints[0] : _controlPoints[^1];
        var limit = allowStationary ? Degree : 1;
        for (var offset = 1; offset <= limit; offset++)
        {
            var neighbor = _controlPoints[atStart ? offset : _controlPoints.Length - 1 - offset];
            var delta = endpoint.OffsetFrom(neighbor);
            if (delta.TryNormalizeDirection(out var normal))
            {
                chord = delta.Length;
                return normal;
            }
        }
        throw new ArithmeticException("The extension needs a defined endpoint tangent.");
    }

    internal static BSplineCurve JoinExtension(BSplineCurve left, BSplineCurve right)
    {
        var knotCount = (long)left._knots.Length + right._knots.Length - left.Degree - 2;
        if (knotCount > Array.MaxLength || !double.IsFinite(right._knots[^1] - left._knots[0]))
            throw new ArithmeticException("The joined control net exceeds the supported size or parameter range.");

        // The clamped ends share one control. Keep degree copies of the join knot.
        var points = new Point3d[left._controlPoints.Length + right._controlPoints.Length - 1];
        left.ControlPoints.CopyTo(points);
        right.ControlPoints[1..].CopyTo(points.AsSpan(left._controlPoints.Length));
        var weights = left._weights.Length == 0 ? [] : new double[points.Length];
        if (weights.Length != 0)
        {
            left.Weights.CopyTo(weights);
            right.Weights[1..].CopyTo(weights.AsSpan(left._weights.Length));
        }
        var knots = new double[(int)knotCount];
        left.Knots[..^1].CopyTo(knots);
        right.Knots[(left.Degree + 1)..].CopyTo(knots.AsSpan(left._knots.Length - 1));
        return FromControlNet(left.Degree, points, knots, weights);
    }

    private static double ScaledRatio(double first, double second, double divisor, int factor = 1)
    {
        if (!(first > 0 && second > 0 && divisor > 0 &&
            double.IsFinite(first) && double.IsFinite(second) && double.IsFinite(divisor)))
            throw new ArithmeticException("An extension scale is outside the finite positive range.");

        var product = SplineControlNet.ScaledProduct(first, second, out var productPower);
        var divisorPower = Math.ILogB(divisor);
        return Math.ScaleB(product / (Math.ScaleB(divisor, -divisorPower) * factor), productPower - divisorPower);
    }
}
