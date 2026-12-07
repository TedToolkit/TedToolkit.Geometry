// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmSolutionEnd in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Stores the objective value and parameter coordinates for one end of a solution.</summary>
public readonly struct SolutionEndpoint
{
    private readonly double[]? _parameters;

    /// <summary>Creates an endpoint by copying up to ten finite parameters.</summary>
    /// <exception cref="ArgumentException">The parameters are non-finite or exceed ten coordinates.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The objective value is non-finite.</exception>
    public SolutionEndpoint(double value, ReadOnlySpan<double> parameters)
    {
        if (!double.IsFinite(value))
            throw new ArgumentOutOfRangeException(nameof(value));
        if (parameters.Length > 10)
            throw new ArgumentException("An endpoint accepts up to ten finite parameters.", nameof(parameters));
        foreach (var parameter in parameters)
        {
            if (!double.IsFinite(parameter))
                throw new ArgumentException("An endpoint requires finite parameters.", nameof(parameters));
        }

        Value = value;
        _parameters = parameters.ToArray();
    }

    /// <summary>Gets the stored objective value.</summary>
    public double Value { get; }

    /// <summary>Gets the parameters in the order used by the solve.</summary>
    public ReadOnlySpan<double> Parameters => _parameters;

    /// <summary>Compares objective value and coordinates at the native storage tolerance.</summary>
    public bool IsApproximatelyEqualTo(SolutionEndpoint other)
    {
        if (!Close(Value, other.Value))
            return false;

        var count = Math.Max(Parameters.Length, other.Parameters.Length);
        for (var i = 0; i < count; i++)
        {
            if (!Close(AtOrZero(i), other.AtOrZero(i)))
                return false;
        }

        return true;
    }

    internal double AtOrZero(int index) => index < Parameters.Length ? Parameters[index] : 0;

    private static bool Close(double first, double second) =>
        Math.Abs(first - second) <= 1e-12 * (1 + Math.Max(Math.Abs(first), Math.Abs(second)));
}
