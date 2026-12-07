// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts bounded comparisons and geometric roundoff estimates in geom/certified.rs.

namespace TedToolkit.Geometry;

/// <summary>A tolerance comparison over a quantity with a known absolute error bound.</summary>
public enum ToleranceVerdict
{
    /// <summary>The available bound cannot decide the comparison.</summary>
    Undecided,
    /// <summary>The comparison holds throughout the bounded range.</summary>
    Yes,
    /// <summary>The comparison fails throughout the bounded range.</summary>
    No,
}

/// <summary>A computed scalar and an upper bound on its absolute error.</summary>
/// <param name="Value">The computed value.</param>
/// <param name="ErrorBound">The finite nonnegative error bound. An invalid bound leaves comparisons undecided.</param>
public readonly record struct BoundedScalar(double Value, double ErrorBound)
{
    /// <summary>Determines whether the exact value is at most the tolerance.</summary>
    public ToleranceVerdict AtMost(double tolerance)
    {
        if (!double.IsFinite(Value) || !(ErrorBound >= 0 && double.IsFinite(ErrorBound)))
            return ToleranceVerdict.Undecided;

        // With nonzero uncertainty, a rounded bound equal to the tolerance may conceal a crossing.
        if (Value + ErrorBound < tolerance || ErrorBound == 0 && Value <= tolerance)
            return ToleranceVerdict.Yes;
        return Value - ErrorBound > tolerance ? ToleranceVerdict.No : ToleranceVerdict.Undecided;
    }

    /// <summary>Determines whether the exact value is strictly above the tolerance.</summary>
    public ToleranceVerdict Above(double tolerance) => AtMost(tolerance) switch
    {
        ToleranceVerdict.Yes => ToleranceVerdict.No,
        ToleranceVerdict.No => ToleranceVerdict.Yes,
        _ => ToleranceVerdict.Undecided,
    };
}

/// <summary>Computes geometry values with bounds suitable for tolerance comparisons.</summary>
public static class CertifiedGeometry
{
    private const double DistanceUnderflowBound = 1e-161;
    private const double UnitRoundoff = 1.1102230246251565e-16;

    /// <summary>Gets the component error bound for a unit direction computed by <see cref="TryGetUnitDirection"/>.</summary>
    public static double UnitComponentError => Gamma(6);

    /// <summary>Combines two comparisons. Both must be proved for their conjunction to be proved.</summary>
    public static ToleranceVerdict And(ToleranceVerdict first, ToleranceVerdict second) => (first, second) switch
    {
        (ToleranceVerdict.No, _) or (_, ToleranceVerdict.No) => ToleranceVerdict.No,
        (ToleranceVerdict.Yes, ToleranceVerdict.Yes) => ToleranceVerdict.Yes,
        _ => ToleranceVerdict.Undecided,
    };

    /// <summary>Returns the distance of two points with a bound that includes underflow from the squared terms.</summary>
    public static BoundedScalar Distance(Point3d first, Point3d second)
    {
        var value = Math.Sqrt(first.OffsetFrom(second).LengthSquared);
        return new(value, Gamma(5) * value + DistanceUnderflowBound);
    }

    /// <summary>Returns the absolute difference between two scalars with its rounding bound.</summary>
    public static BoundedScalar AbsoluteDifference(double first, double second)
    {
        var value = Math.Abs(first - second);
        return new(value, Gamma(1) * value);
    }

    /// <summary>Finds a unit direction using the roundoff model of the certified vector queries.</summary>
    /// <returns>False for nonfinite, negligible, or unrepresentable squared lengths.</returns>
    public static bool TryGetUnitDirection(Vector3d vector, out Vector3d unit)
    {
        if (vector.TryUnitize(out unit))
            return true;
        unit = default;
        return false;
    }

    /// <summary>Bounds the component error after unitizing a vector with uncertain components.</summary>
    /// <param name="componentError">The finite nonnegative absolute error per component of the source vector.</param>
    /// <param name="vectorLength">The finite positive length of the computed source vector.</param>
    /// <returns>The normalized component error bound, or NaN for invalid inputs.</returns>
    public static double GetUnitComponentError(double componentError, double vectorLength) =>
        IsError(componentError) && vectorLength > 0 && double.IsFinite(vectorLength)
            ? 4 * componentError / (vectorLength * (1 - Gamma(5))) + UnitComponentError : double.NaN;

    /// <summary>Computes the dot product of two unit vectors with their component errors.</summary>
    /// <remarks>Each exact input has length at most one. Each error bounds the corresponding input's component deviations.</remarks>
    public static BoundedScalar DotUnitVectors(Vector3d first, Vector3d second, double firstError = 0, double secondError = 0) =>
        new(first.Dot(second), DotError(firstError, secondError));

    /// <summary>Computes one minus the dot product of two unit vectors with their component errors.</summary>
    /// <remarks>Each exact input has length at most one. Each error bounds the corresponding input's component deviations.</remarks>
    public static BoundedScalar OneMinusDotUnitVectors(Vector3d first, Vector3d second, double firstError = 0, double secondError = 0)
    {
        var value = 1 - first.Dot(second);
        return new(value, DotError(firstError, secondError) * (1 + Gamma(1)) + Gamma(1) * Math.Abs(value));
    }

    /// <summary>Computes the cross product length of two unit vectors with their component errors.</summary>
    /// <remarks>Each exact input has length at most one. Each error bounds the corresponding input's component deviations.</remarks>
    public static BoundedScalar CrossLengthOfUnitVectors(Vector3d first, Vector3d second, double firstError = 0, double secondError = 0)
    {
        var value = Math.Sqrt(first.Cross(second).LengthSquared);
        if (!IsError(firstError) || !IsError(secondError))
            return new(value, double.NaN);
        var input = 2 * (firstError + secondError) + 4 * firstError * secondError;
        var rounding = 4 * Gamma(2) * (1 + 2 * firstError) * (1 + 2 * secondError);
        return new(value, (input + rounding) * (1 + Gamma(4)) + Gamma(4) * value);
    }

    /// <summary>Scales a bounded scalar by a finite nonnegative factor and accounts for product rounding.</summary>
    public static BoundedScalar Scale(BoundedScalar scalar, double factor)
    {
        var value = scalar.Value * factor;
        var error = IsError(scalar.ErrorBound) && IsError(factor)
            ? scalar.ErrorBound * factor * (1 + Gamma(1)) + Gamma(1) * Math.Abs(value) + double.Epsilon : double.NaN;
        return new(value, error);
    }

    internal static double Gamma(int operations) => operations * UnitRoundoff / (1 - operations * UnitRoundoff);

    internal static void ValidateTolerance(double tolerance,
        [System.Runtime.CompilerServices.CallerArgumentExpression(nameof(tolerance))] string? parameterName = null)
    {
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(parameterName, "The distance tolerance must be finite and nonnegative.");
    }

    private static bool IsError(double value) => value >= 0 && double.IsFinite(value);

    private static double DotError(double firstError, double secondError) => IsError(firstError) && IsError(secondError)
        ? 2 * (firstError + secondError) + 4 * firstError * secondError + Gamma(3) * (1 + 2 * firstError) * (1 + 2 * secondError)
        : double.NaN;
}
