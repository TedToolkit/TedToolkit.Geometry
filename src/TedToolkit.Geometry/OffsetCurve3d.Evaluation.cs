// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmOffsetCurve::Evaluate and EvaluatePoint in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class OffsetCurve3d
{
    /// <summary>Evaluates the offset position on the selected side.</summary>
    /// <inheritdoc cref="EvaluateJet" path="/param|/exception"/>
    public Point3d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right) =>
        EvaluateAvailable(parameter, [], side, out _);

    /// <summary>Evaluates the offset position and first derivative on the selected side.</summary>
    /// <inheritdoc cref="EvaluateJet" path="/param|/exception"/>
    public (Point3d Point, Vector3d Derivative) EvaluateWithDerivative(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        Span<Vector3d> derivative = stackalloc Vector3d[1];
        var point = EvaluateDerivatives(parameter, derivative, side);
        return (point, derivative[0]);
    }

    /// <summary>Evaluates the offset position, first two derivatives, and third derivative when available.</summary>
    /// <param name="parameter">A finite parameter inside the closed offset domain.</param>
    /// <param name="side">The side at a join. An endpoint uses its in-domain side.</param>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid.</exception>
    /// <exception cref="ArithmeticException">The projected tangent has no available nonzero one-sided limit, or the result is nonfinite.</exception>
    /// <exception cref="NotSupportedException">The source does not supply the needed analytic derivatives.</exception>
    public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        Span<Vector3d> derivatives = stackalloc Vector3d[3];
        var point = EvaluateAvailable(parameter, derivatives, side, out var count);
        if (count < 2)
            throw new NotSupportedException("At least two offset derivatives are required for a curve jet.");
        return new(point, derivatives[0], derivatives[1], count == 3 ? derivatives[2] : null);
    }

    /// <summary>Evaluates the offset position and writes up to three requested derivatives in order.</summary>
    /// <param name="parameter">A finite parameter inside the closed offset domain.</param>
    /// <param name="derivatives">The destination, from the first derivative through the requested order.</param>
    /// <param name="side">The side at a join. An endpoint uses its in-domain side.</param>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid, or more than three derivatives are requested.</exception>
    /// <exception cref="ArithmeticException">The projected tangent has no available nonzero one-sided limit, or the result is nonfinite.</exception>
    /// <exception cref="NotSupportedException">The source does not supply the needed analytic derivatives.</exception>
    public Point3d EvaluateDerivatives(double parameter, Span<Vector3d> derivatives, SplineKnotSide side = SplineKnotSide.Right)
    {
        if (derivatives.Length > 3)
            throw new ArgumentOutOfRangeException(nameof(derivatives));
        Span<Vector3d> values = stackalloc Vector3d[derivatives.Length];
        var point = EvaluateAvailable(parameter, values, side, out var count);
        if (count != derivatives.Length)
            throw new NotSupportedException("The source cannot supply the requested analytic offset derivatives.");
        values.CopyTo(derivatives);
        return point;
    }

    private Point3d EvaluateAvailable(double parameter, Span<Vector3d> derivatives, SplineKnotSide side, out int count)
    {
        var local = Locate(parameter, ref side);
        if (Distance == 0)
        {
            var coincident = ReadDerivatives(SourceCurve, local, side, derivatives, out count);
            return ApplyParameterScale(coincident, derivatives[..count], _map.SourceScale);
        }

        var requested = derivatives.Length + 1;
        Span<Vector3d> initial = requested <= 32 ? stackalloc Vector3d[requested] : new Vector3d[requested];
        var point = ReadDerivatives(SourceCurve, local, side, initial, out var sourceCount);
        var leading = FindProjectedDirection(initial[..sourceCount], 0, out var normal, out var shift);
        if (leading == 0)
            return CalculateOffset(point, initial[..sourceCount], leading, normal, shift, side, derivatives, out count);

        // A stationary projected tangent can still have a one-sided direction.
        var search = GetTangentSearchOrder(SourceCurve, local, side);
        if (leading < 0 && sourceCount < search)
        {
            Span<Vector3d> extended = search <= 32 ? stackalloc Vector3d[search] : new Vector3d[search];
            ReadDerivatives(SourceCurve, local, side, extended, out var extendedCount);
            leading = FindProjectedDirection(extended[..extendedCount], sourceCount, out normal, out shift);
        }
        if (leading < 0)
            throw new ArithmeticException("The projected tangent has no nonzero one-sided direction.");
        var required = leading + requested;
        Span<Vector3d> factored = required <= 32 ? stackalloc Vector3d[required] : new Vector3d[required];
        ReadDerivatives(SourceCurve, local, side, factored, out sourceCount);
        return CalculateOffset(point, factored[..sourceCount], leading, normal, shift, side, derivatives, out count);
    }

    internal Vector3d GetProjectedTraversalDirection(double parameter, SplineKnotSide side)
    {
        var local = Locate(parameter, ref side);
        Span<Vector3d> velocity = stackalloc Vector3d[1];
        ReadDerivatives(SourceCurve, local, side, velocity, out _);
        var leading = FindProjectedDirection(velocity, 0, out var binormal, out _);
        if (leading < 0)
        {
            var search = GetTangentSearchOrder(SourceCurve, local, side);
            Span<Vector3d> extended = search <= 32 ? stackalloc Vector3d[search] : new Vector3d[search];
            ReadDerivatives(SourceCurve, local, side, extended, out var count);
            leading = FindProjectedDirection(extended[..count], 1, out binormal, out _);
        }
        if (leading < 0 || !binormal.TryNormalizeDirection(out var unit))
            return default;
        var reverse = IsReversed != (side == SplineKnotSide.Left && (leading & 1) != 0);
        return Normal.Cross(reverse ? unit.Scale(-1) : unit);
    }

    internal bool IsRetrograde(double parameter, Vector3d offsetTangent)
    {
        var side = SplineKnotSide.Right;
        var local = Locate(parameter, ref side);
        Span<Vector3d> tangent = stackalloc Vector3d[1];
        ReadDerivatives(SourceCurve, local, side, tangent, out _);
        return tangent[0].TryNormalizeDirection(out var source) && offsetTangent.TryNormalizeDirection(out var offset) &&
            (IsReversed ? -1 : 1) * source.Dot(offset) < 0;
    }

    private double Locate(double parameter, ref SplineKnotSide side)
    {
        if (!(DomainStart <= parameter && parameter <= DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (side is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(side));
        if (parameter == DomainStart)
            side = SplineKnotSide.Right;
        else if (parameter == DomainEnd)
            side = SplineKnotSide.Left;
        if (IsReversed)
            side = side == SplineKnotSide.Left ? SplineKnotSide.Right : SplineKnotSide.Left;
        return _map.ToSource(parameter);
    }

    private int FindProjectedDirection(ReadOnlySpan<Vector3d> values, int start, out Vector3d direction, out int shift)
    {
        for (var i = start; i < values.Length; i++)
        {
            direction = CrossNormal(values[i], out shift);
            if (direction != default)
                return i;
        }
        direction = default;
        shift = 0;
        return -1;
    }

    private Point3d CalculateOffset(Point3d point, ReadOnlySpan<Vector3d> source, int leading, Vector3d normal, int shift,
        SplineKnotSide side, Span<Vector3d> derivatives, out int count)
    {
        count = source.Length - leading - 1;
        var scale = normal.MaximumMagnitude;
        var first = normal.Divide(scale);
        var length = first.Length;
        var unit = first.Divide(length);
        var signedDistance = side == SplineKnotSide.Left && (leading & 1) != 0 ? -Distance : Distance;
        var position = new Point3d(Math.FusedMultiplyAdd(signedDistance, unit.X, point.X),
            Math.FusedMultiplyAdd(signedDistance, unit.Y, point.Y), Math.FusedMultiplyAdd(signedDistance, unit.Z, point.Z));
        if (count == 0)
            return ApplyParameterScale(position, [], _map.SourceScale);

        Span<Vector3d> transverse = count < 32 ? stackalloc Vector3d[count + 1] : new Vector3d[count + 1];
        Span<Vector3d> directions = count < 32 ? stackalloc Vector3d[count + 1] : new Vector3d[count + 1];
        Span<(double Along, double Length)> scalars = count < 32
            ? stackalloc (double, double)[count + 1] : new (double, double)[count + 1];
        var scalePower = Math.ILogB(scale);
        var mantissa = Math.ScaleB(scale, -scalePower);
        var factor = 1d;
        var factorial = 1d;
        for (var k = 1; k <= count; k++)
        {
            // Drop the common leading power of the projected tangent at a stationary point.
            factor /= leading + k;
            var cross = CrossNormal(source[leading + k], out var crossShift);
            var coefficient = ScaleTaylorCoefficient(cross, factor / mantissa, crossShift - shift - scalePower);
            var along = coefficient.Dot(unit);
            var perpendicular = new Vector3d(Math.FusedMultiplyAdd(-along, unit.X, coefficient.X),
                Math.FusedMultiplyAdd(-along, unit.Y, coefficient.Y), Math.FusedMultiplyAdd(-along, unit.Z, coefficient.Z));
            // Remove the longitudinal factor, so changes in tangent speed do not dominate the normalization.
            for (var j = 1; j < k; j++)
                perpendicular = perpendicular.Subtract(transverse[k - j].Scale(scalars[j].Along));
            transverse[k] = perpendicular.Divide(length);

            // The remaining vector is the unit anchor plus a transverse Taylor series.
            var squared = 0d;
            var numerator = transverse[k];
            for (var j = 1; j < k; j++)
            {
                squared += transverse[j].Dot(transverse[k - j]) - scalars[j].Length * scalars[k - j].Length;
                numerator = numerator.Subtract(directions[k - j].Scale(scalars[j].Length));
            }
            var normalization = squared * .5;
            scalars[k] = (along, normalization);
            directions[k] = numerator.Subtract(unit.Scale(normalization));
            factorial *= k;
            var correction = directions[k].Scale(factorial);
            var original = source[k - 1];
            derivatives[k - 1] = new Vector3d(Math.FusedMultiplyAdd(signedDistance, correction.X, original.X),
                Math.FusedMultiplyAdd(signedDistance, correction.Y, original.Y),
                Math.FusedMultiplyAdd(signedDistance, correction.Z, original.Z));
        }
        return ApplyParameterScale(position, derivatives[..count], _map.SourceScale);
    }

    private Vector3d CrossNormal(Vector3d vector, out int shift)
    {
        shift = 0;
        var cross = vector.Cross(_crossNormal);
        if (cross.IsFinite)
            return cross;
        shift = 2;
        return vector.Scale(.25).Cross(_crossNormal);
    }

    private static Vector3d ScaleTaylorCoefficient(Vector3d value, double factor, int shift)
    {
        return new(Component(value.X, factor, shift), Component(value.Y, factor, shift), Component(value.Z, factor, shift));

        static double Component(double component, double factor, int shift)
        {
            if (component == 0)
                return 0;
            var exponent = Math.ILogB(component);
            return Math.ScaleB(Math.ScaleB(component, -exponent) * factor, exponent + shift);
        }
    }

    private static Point3d ApplyParameterScale(Point3d point, Span<Vector3d> derivatives, double scale)
    {
        var power = scale;
        for (var i = 0; i < derivatives.Length; i++)
        {
            derivatives[i] = derivatives[i].Scale(power);
            if (!derivatives[i].IsFinite)
                throw new ArithmeticException("An offset derivative exceeds the finite coordinate range.");
            power *= scale;
        }
        if (!point.IsFinite)
            throw new ArithmeticException("The offset position exceeds the finite coordinate range.");
        return point;
    }

    private static int GetTangentSearchOrder(ICurve3d curve, double parameter, SplineKnotSide side)
    {
        switch (curve)
        {
            case BSplineCurve spline:
                return spline.Degree;
            case HomogeneousBSplineCurve homogeneous:
                return homogeneous.Degree;
            case CompositeCurve3d composite:
                var location = composite.Locate(parameter, side);
                return GetTangentSearchOrder(composite.Segments[location.SegmentIndex].Curve, location.SegmentParameter, location.Side);
            default:
                return 3;
        }
    }

    private static Point3d ReadDerivatives(ICurve3d curve, double parameter, SplineKnotSide side, Span<Vector3d> derivatives, out int count)
    {
        count = derivatives.Length;
        switch (curve)
        {
            case BSplineCurve spline:
                return spline.EvaluateDerivatives(parameter, derivatives, side);
            case HomogeneousBSplineCurve homogeneous:
                return homogeneous.EvaluateDerivatives(parameter, derivatives, side);
            case HermiteCurve3d hermite:
                return hermite.EvaluateDerivatives(parameter, derivatives, side);
            case OffsetCurve3d offset:
                return offset.EvaluateAvailable(parameter, derivatives, side, out count);
            case CompositeCurve3d composite:
                var location = composite.Locate(parameter, side);
                var point = ReadDerivatives(composite.Segments[location.SegmentIndex].Curve,
                    location.SegmentParameter, location.Side, derivatives, out count);
                return ApplyParameterScale(point, derivatives[..count], location.ParameterScale);
        }
        if (derivatives.IsEmpty)
            return curve.Evaluate(parameter, side);
        var jet = curve.EvaluateJet(parameter, side);
        derivatives[0] = jet.FirstDerivative;
        if (count >= 2)
            derivatives[1] = jet.SecondDerivative;
        if (count >= 3)
        {
            if (jet.ThirdDerivative is not { } third)
                count = 2;
            else
                derivatives[2] = third;
        }
        if (count > 3)
        {
            // For analytic conics the higher derivatives repeat with one multiplier every two orders.
            double? recurrence = curve switch
            {
                Circle3d or CircularArc3d or Ellipse3d => -1,
                EllipticalArc3d arc => -arc.SweepRadians * arc.SweepRadians,
                Hyperbola3d => 1,
                Parabola3d or Line3d or LineSegment3d => 0,
                _ => null,
            };
            if (recurrence is { } multiplier)
                for (var i = 3; i < count; i++)
                    derivatives[i] = derivatives[i - 2].Scale(multiplier);
            else
                count = 3;
        }
        return ApplyParameterScale(jet.Position, derivatives[..count], 1);
    }
}
