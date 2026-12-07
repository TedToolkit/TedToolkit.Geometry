// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmSolution in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Describes the shape of a solver result.</summary>
public enum SolverSolutionKind
{
    /// <summary>Only subdivision nodes have been identified.</summary>
    NodesOnly,

    /// <summary>The start endpoint describes a single solution.</summary>
    Point,

    /// <summary>The start and end endpoints bound a range of solutions.</summary>
    Range,

    /// <summary>The start coordinates contain a polygonal solver result.</summary>
    PolygonPoint,

    /// <summary>The result has no assigned kind.</summary>
    Unknown,
}

/// <summary>Locates an endpoint relative to a point or directed solution range.</summary>
public enum SolutionEndLocation
{
    /// <summary>The endpoint precedes the start.</summary>
    BeforeStart = -2,

    /// <summary>The endpoint matches the start of a range.</summary>
    AtStart = -1,

    /// <summary>The endpoint is inside a range or matches a point solution.</summary>
    Within = 0,

    /// <summary>The endpoint matches the end of a range.</summary>
    AtEnd = 1,

    /// <summary>The endpoint follows the end.</summary>
    AfterEnd = 2,

    /// <summary>The solutions have incompatible objects, values, or parameter directions.</summary>
    Inconsistent = 3,
}

/// <summary>Stores immutable endpoints, geometry object bindings, and optional subdivision nodes for a solver result.</summary>
public sealed partial class SolverSolution
{
    private readonly SolutionObject[] _objects;
    private readonly object?[] _nodes;

    /// <summary>Creates a result and copies its object and node bindings.</summary>
    /// <param name="kind">The result kind.</param>
    /// <param name="start">The point result or first endpoint.</param>
    /// <param name="end">The last endpoint for a range.</param>
    /// <param name="objects">Up to five geometry object bindings in parameter order.</param>
    /// <param name="nodes">Up to five associated subdivision nodes.</param>
    /// <exception cref="ArgumentException">A binding limit is exceeded or the endpoints of a range have different dimensions.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The result kind is undefined.</exception>
    public SolverSolution(SolverSolutionKind kind = SolverSolutionKind.Unknown, SolutionEndpoint start = default,
        SolutionEndpoint end = default, ReadOnlySpan<SolutionObject> objects = default, ReadOnlySpan<object?> nodes = default)
    {
        if (!Enum.IsDefined(kind))
            throw new ArgumentOutOfRangeException(nameof(kind));
        if (objects.Length > 5 || nodes.Length > 5)
            throw new ArgumentException("A solution accepts up to five object and node bindings.");
        if (kind == SolverSolutionKind.Range && start.Parameters.Length != end.Parameters.Length)
            throw new ArgumentException("A range requires matching endpoint dimensions.", nameof(end));

        Kind = kind;
        Start = start;
        End = end;
        _objects = objects.ToArray();
        _nodes = nodes.ToArray();
    }

    private SolverSolution(SolverSolution source, SolutionEndpoint start, SolutionEndpoint end)
    {
        Kind = SolverSolutionKind.Range;
        Start = start;
        End = end;
        _objects = source._objects;
        _nodes = source._nodes;
    }

    /// <summary>Gets the result kind.</summary>
    public SolverSolutionKind Kind { get; }

    /// <summary>Gets the first or only endpoint of the solution.</summary>
    public SolutionEndpoint Start { get; }

    /// <summary>Gets the stored last endpoint of the solution.</summary>
    public SolutionEndpoint End { get; }

    /// <summary>Gets the geometry object bindings in parameter order.</summary>
    public ReadOnlySpan<SolutionObject> Objects => _objects;

    /// <summary>Gets the associated subdivision nodes.</summary>
    public ReadOnlySpan<object?> Nodes => _nodes;

    /// <summary>Finds the first object with the requested identity or the first with a different identity.</summary>
    public bool TryGetObjectIndex(object? identity, out int objectIndex, out int firstParameterIndex, bool sameObject = true)
    {
        firstParameterIndex = 0;
        for (objectIndex = 0; objectIndex < _objects.Length; objectIndex++)
        {
            var binding = _objects[objectIndex];
            if (ReferenceEquals(identity, binding.Identity) == sameObject)
                return true;
            firstParameterIndex += binding.Domains.Length;
        }

        return false;
    }

    /// <summary>Finds the object and its local parameter direction for a solution coordinate.</summary>
    public bool TryGetParameterOwner(int parameterIndex, out int objectIndex, out int direction)
    {
        objectIndex = direction = 0;
        if ((uint)parameterIndex >= (uint)Start.Parameters.Length)
            return false;

        var remaining = parameterIndex;
        for (var i = 0; i < _objects.Length; i++)
        {
            var binding = _objects[i];
            if (remaining < binding.Domains.Length)
            {
                if (binding.Identity is null)
                    return false;
                objectIndex = i;
                direction = remaining;
                return true;
            }

            remaining -= binding.Domains.Length;
        }

        return false;
    }

    /// <summary>Gets the natural or trim domain associated with a parameter coordinate when available.</summary>
    public bool TryGetParameterInterval(int parameterIndex, out ParameterInterval interval)
    {
        interval = default;
        if (!TryGetParameterOwner(parameterIndex, out var objectIndex, out var direction))
            return false;
        interval = _objects[objectIndex].Domains[direction];
        return !interval.IsInitial;
    }

    /// <summary>Gets one object's spatial tolerance, returning zero when the object is unavailable.</summary>
    public double GetObjectTolerance(int objectIndex) =>
        (uint)objectIndex < (uint)_objects.Length ? _objects[objectIndex].Tolerance : 0;

    /// <summary>Evaluates the requested endpoint on the object and returns its parameters, padded with zero coordinates.</summary>
    public bool TryEvaluatePoint(int objectIndex, out Point3d point, out Point3d parameters, bool useEnd = false)
    {
        point = parameters = default;
        if ((uint)objectIndex >= (uint)_objects.Length)
            return false;

        var start = 0;
        for (var i = 0; i < objectIndex; i++)
            start += _objects[i].Domains.Length;

        var endpoint = useEnd && Kind == SolverSolutionKind.Range ? End : Start;
        var binding = _objects[objectIndex];
        var dimensions = binding.Domains.Length;
        if (dimensions == 0)
            return binding.TryEvaluate([], out point);
        if (start + dimensions > endpoint.Parameters.Length ||
            !binding.TryEvaluate(endpoint.Parameters.Slice(start, dimensions), out point))
            return false;

        parameters = new(endpoint.Parameters[start], dimensions > 1 ? endpoint.Parameters[start + 1] : 0,
            dimensions > 2 ? endpoint.Parameters[start + 2] : 0);
        return true;
    }

    /// <summary>Evaluates the endpoint on the first matching or first different geometry object.</summary>
    public bool TryEvaluatePoint(object? identity, out Point3d point, out Point3d parameters, bool sameObject = true, bool useEnd = false)
    {
        point = parameters = default;
        return TryGetObjectIndex(identity, out var index, out _, sameObject)
            && TryEvaluatePoint(index, out point, out parameters, useEnd);
    }

    internal SolverSolution WithRange(SolutionEndpoint start, SolutionEndpoint end) => new(this, start, end);

    private bool HasSameOwners(SolverSolution other)
    {
        if (_objects.Length != other._objects.Length)
            return false;
        for (var i = 0; i < _objects.Length; i++)
        {
            if (!ReferenceEquals(_objects[i].Identity, other._objects[i].Identity))
                return false;
        }

        return true;
    }
}
