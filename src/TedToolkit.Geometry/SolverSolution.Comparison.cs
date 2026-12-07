// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from classification and duplicate checks in SmSolutionArray.cpp and SmGlobalSolver.cpp.

namespace TedToolkit.Geometry;

/// <summary>Describes the first criterion that distinguishes two solver results.</summary>
public enum SolutionRelationship
{
    /// <summary>The results match for the comparison.</summary>
    Identical,
    /// <summary>The kinds, counts, or objective values differ.</summary>
    DifferentStructure,
    /// <summary>The geometry object identities differ.</summary>
    DifferentObjects,
    /// <summary>The parameter coordinates differ beyond tolerance.</summary>
    DifferentParameters,
}

public sealed partial class SolverSolution
{
    private const double ParameterTolerance = 1e-12;
    private const double ValueTolerance = 1e-6;

    /// <summary>Classifies the requested endpoint of another solution in this solution's directed parameter space.</summary>
    public SolutionEndLocation ClassifyEnd(SolverSolution other, bool useEnd = false)
    {
        ArgumentNullException.ThrowIfNull(other);
        if (Start.Parameters.Length != other.Start.Parameters.Length || !HasSameOwners(other))
            return SolutionEndLocation.Inconsistent;

        var endpoint = useEnd && other.Kind != SolverSolutionKind.Point ? other.End : other.Start;
        if (Kind == SolverSolutionKind.Point)
            return ClassifyAgainstPoint(endpoint);
        if (Kind != SolverSolutionKind.Range)
            return SolutionEndLocation.Inconsistent;

        var location = SolutionEndLocation.Inconsistent;
        for (var i = 0; i < Start.Parameters.Length; i++)
        {
            var parameter = endpoint.AtOrZero(i);
            var start = Start.Parameters[i];
            var end = End.Parameters[i];
            var tolerance = ParameterTolerance * (1 + Math.Abs(parameter));
            var atStart = Math.Abs(start - parameter) < tolerance;
            var atEnd = Math.Abs(end - parameter) < tolerance;
            if (atStart && atEnd)
                continue;

            if (atStart || atEnd)
            {
                var target = atStart ? SolutionEndLocation.AtStart : SolutionEndLocation.AtEnd;
                if (location == SolutionEndLocation.Within)
                    continue;
                if (location != SolutionEndLocation.Inconsistent && location != target)
                    return SolutionEndLocation.Inconsistent;

                var value = atStart ? Start.Value : End.Value;
                if (Math.Abs(value - endpoint.Value) > ValueTolerance)
                    return SolutionEndLocation.Inconsistent;
                location = target;
                continue;
            }

            var next = IsSequential(start, parameter, end) ? SolutionEndLocation.Within
                : IsSequential(parameter, start, end) ? SolutionEndLocation.BeforeStart
                : IsSequential(start, end, parameter) ? SolutionEndLocation.AfterEnd
                : SolutionEndLocation.Inconsistent;
            if (next == SolutionEndLocation.Inconsistent ||
                (location != SolutionEndLocation.Inconsistent && location != next))
                return SolutionEndLocation.Inconsistent;
            location = next;
        }

        return location;
    }

    /// <summary>Compares solution type, endpoint data, and ordered object identities at storage tolerance.</summary>
    public bool IsApproximatelyEqualTo(SolverSolution other)
    {
        ArgumentNullException.ThrowIfNull(other);
        return Kind == other.Kind && Start.Parameters.Length == other.Start.Parameters.Length &&
            HasSameOwners(other) && Start.IsApproximatelyEqualTo(other.Start) && End.IsApproximatelyEqualTo(other.End);
    }

    /// <summary>Checks whether another solution matches for sorted insertion into a solution list.</summary>
    public bool IsSameSolution(SolverSolution other) =>
        CompareForInsertion(other, ParameterTolerance) == SolutionRelationship.Identical;

    internal SolutionRelationship CompareForInsertion(SolverSolution other, double parameterTolerance)
    {
        ArgumentNullException.ThrowIfNull(other);
        if (Kind != other.Kind || Start.Parameters.Length != other.Start.Parameters.Length ||
            Objects.Length != other.Objects.Length || Math.Abs(Start.Value - other.Start.Value) > ValueTolerance)
            return SolutionRelationship.DifferentStructure;
        if (!HasSameOwners(other))
            return SolutionRelationship.DifferentObjects;

        for (var i = 0; i < Start.Parameters.Length; i++)
        {
            var tolerance = parameterTolerance * (1 + Math.Abs(Start.Parameters[i]));
            if (TryGetParameterInterval(i, out var first))
                tolerance = Math.Max(tolerance, 0.0001 * first.Length);
            if (other.TryGetParameterInterval(i, out var second))
                tolerance = Math.Max(tolerance, 0.0001 * second.Length);

            if (Math.Abs(Start.Parameters[i] - other.Start.Parameters[i]) > tolerance ||
                (Kind == SolverSolutionKind.Range && Math.Abs(End.Parameters[i] - other.End.Parameters[i]) > tolerance))
                return SolutionRelationship.DifferentParameters;
        }

        return SolutionRelationship.Identical;
    }

    private SolutionEndLocation ClassifyAgainstPoint(SolutionEndpoint endpoint)
    {
        if (Math.Abs(Start.Value - endpoint.Value) > ValueTolerance || Start.Parameters.IsEmpty)
            return SolutionEndLocation.Inconsistent;

        for (var i = 0; i < Start.Parameters.Length; i++)
        {
            var parameter = Start.Parameters[i];
            if (Math.Abs(parameter - endpoint.AtOrZero(i)) < ParameterTolerance * (1 + Math.Abs(parameter)))
                continue;
            if (i > 0)
                return SolutionEndLocation.Inconsistent;
            return endpoint.AtOrZero(0) < parameter ? SolutionEndLocation.BeforeStart : SolutionEndLocation.AfterEnd;
        }

        return SolutionEndLocation.Within;
    }

    private static bool IsSequential(double first, double middle, double last) =>
        (first < middle && middle < last) || (first > middle && middle > last);
}
