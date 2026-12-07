// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from the object and domain access in SmSolutionArray.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Associates a geometry object's identity, parameter domains, point evaluator, and tolerance with a solution.</summary>
public readonly struct SolutionObject
{
    private readonly ParameterInterval[]? _domains;
    private readonly Func<ReadOnlySpan<double>, Point3d>? _evaluatePoint;

    /// <summary>Creates an object binding. Use an empty domain list for a point or an unparameterized object.</summary>
    /// <param name="identity">The reference identifying the geometry object, or null for a missing object.</param>
    /// <param name="domains">The domains in the order used by the local solver, with empty intervals for unavailable bounds.</param>
    /// <param name="evaluatePoint">An optional evaluator accepting one parameter per domain.</param>
    /// <param name="tolerance">The nonnegative spatial tolerance associated with the geometry object.</param>
    /// <exception cref="ArgumentException">More than three domains are supplied or a domain endpoint is non-finite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or non-finite.</exception>
    public SolutionObject(object? identity, ReadOnlySpan<ParameterInterval> domains,
        Func<ReadOnlySpan<double>, Point3d>? evaluatePoint = null, double tolerance = 0)
    {
        if (domains.Length > 3)
            throw new ArgumentException("A solution object supports up to three parameter dimensions.", nameof(domains));
        foreach (var domain in domains)
        {
            if (!double.IsFinite(domain.Min) || !double.IsFinite(domain.Max))
                throw new ArgumentException("Each domain requires finite endpoint encodings.", nameof(domains));
        }
        if (tolerance < 0 || !double.IsFinite(tolerance))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        Identity = identity;
        _domains = domains.ToArray();
        _evaluatePoint = evaluatePoint;
        Tolerance = identity is null ? 0 : tolerance;
    }

    /// <summary>Gets the reference used when comparing solution ownership.</summary>
    public object? Identity { get; }

    /// <summary>Gets the parameter domains in solver order.</summary>
    public ReadOnlySpan<ParameterInterval> Domains => _domains;

    /// <summary>Gets the spatial tolerance, or zero for a missing object.</summary>
    public double Tolerance { get; }

    internal bool TryEvaluate(ReadOnlySpan<double> parameters, out Point3d point)
    {
        point = default;
        if (Identity is null || _evaluatePoint is null)
            return false;

        var evaluated = _evaluatePoint(parameters);
        if (!evaluated.IsFinite)
            return false;
        point = evaluated;
        return true;
    }
}
