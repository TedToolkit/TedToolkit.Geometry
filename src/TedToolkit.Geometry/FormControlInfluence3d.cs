// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts proportional selection in SolidCore's eval/form_transform.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The shape of a control weight as a function of distance from a selected control.</summary>
public enum FormControlFalloff
{
    /// <summary>One minus smoothstep.</summary>
    Smooth,
    /// <summary>A linear decrease from one to zero.</summary>
    Linear,
    /// <summary>The square of the linear weight.</summary>
    Quadratic,
}

/// <summary>The result of weighting a set of controls by logical edge distances.</summary>
public enum FormControlWeightStatus
{
    /// <summary>The weight calculation succeeded.</summary>
    Success,
    /// <summary>The radius or the falloff is invalid.</summary>
    InvalidRadius,
    /// <summary>A coordinate, distance or index is invalid.</summary>
    InvalidSource,
    /// <summary>The topology exceeds the point or face-use limit.</summary>
    LimitExceeded,
}

/// <summary>The weight contributed to a control with the given source index.</summary>
public readonly record struct FormControlWeight(int Index, double Weight);

/// <summary>Computes proportional control weights along logical edges.</summary>
public static class FormControlInfluence3d
{
    /// <summary>The largest number of control positions accepted by one query.</summary>
    public const int MaximumPoints = 65_536;
    private const int MaximumFaceUses = 262_144;

    /// <summary>Gets the editable, unlocked controls within radius of at least one selected control.</summary>
    /// <param name="points">The world-space control positions.</param>
    /// <param name="faces">Cyclic control indices for each logical face.</param>
    /// <param name="selected">The possible starting indices.</param>
    /// <param name="editable">The controls that can receive a weight or start a search.</param>
    /// <param name="locked">The indices excluded from the starting set and the result.</param>
    /// <param name="radius">The finite cutoff in model units, from 1e-6 through 100,000.</param>
    /// <param name="falloff">The weight function inside the radius.</param>
    /// <param name="weights">The affected indices and weights in ascending index order.</param>
    /// <remarks>A path can pass through an uneditable or locked control. Distances equal to the radius are excluded.</remarks>
    public static FormControlWeightStatus GetWeights(ReadOnlySpan<Point3d> points, ReadOnlySpan<ImmutableArray<int>> faces,
        ReadOnlySpan<int> selected, ReadOnlySpan<int> editable, ReadOnlySpan<int> locked, double radius,
        FormControlFalloff falloff, out ImmutableArray<FormControlWeight> weights)
    {
        weights = [];
        if (radius is not (>= 1e-6 and <= 100_000) || falloff is < FormControlFalloff.Smooth or > FormControlFalloff.Quadratic)
            return FormControlWeightStatus.InvalidRadius;
        if (!WithinLimits(points.Length, faces))
            return FormControlWeightStatus.LimitExceeded;
        foreach (var point in points)
            if (!point.IsFinite)
                return FormControlWeightStatus.InvalidSource;
        if (!TryMark(points.Length, selected, out var seeds) || !TryMark(points.Length, editable, out var eligible) ||
            !TryMark(points.Length, locked, out var fixedControls) || !TryBuildGraph(points, faces, out var graph))
            return FormControlWeightStatus.InvalidSource;

        var queue = new PriorityQueue<int, (double Distance, int Index)>();
        var distances = new double[points.Length];
        Array.Fill(distances, double.PositiveInfinity);
        for (var i = 0; i < points.Length; i++)
            if (seeds[i] && eligible[i] && !fixedControls[i])
            {
                distances[i] = 0;
                queue.Enqueue(i, (0, i));
            }
        while (queue.TryDequeue(out var index, out var priority))
        {
            if (priority.Distance > distances[index] || graph[index] is not { } edges)
                continue;
            foreach (var (next, length) in edges)
            {
                var distance = priority.Distance + length;
                if (distance < radius && distance < distances[next])
                {
                    distances[next] = distance;
                    queue.Enqueue(next, (distance, next));
                }
            }
        }
        var result = ImmutableArray.CreateBuilder<FormControlWeight>();
        for (var i = 0; i < points.Length; i++)
            if (eligible[i] && !fixedControls[i] && distances[i] < radius)
                result.Add(new(i, ReadWeight(distances[i] / radius, falloff)));
        weights = result.ToImmutable();
        return FormControlWeightStatus.Success;
    }

    internal static bool WithinLimits(int points, ReadOnlySpan<ImmutableArray<int>> faces)
    {
        if (points > MaximumPoints || faces.Length > MaximumFaceUses)
            return false;
        var remaining = MaximumFaceUses;
        foreach (var face in faces)
        {
            if (face.IsDefault)
                continue;
            if (face.Length > remaining)
                return false;
            remaining -= face.Length;
        }
        return true;
    }

    private static bool TryMark(int count, ReadOnlySpan<int> indices, out bool[] flags)
    {
        flags = new bool[count];
        foreach (var index in indices)
        {
            if ((uint)index >= (uint)count)
                return false;
            flags[index] = true;
        }
        return true;
    }

    private static bool TryBuildGraph(ReadOnlySpan<Point3d> points, ReadOnlySpan<ImmutableArray<int>> faces,
        out List<(int Index, double Length)>?[] graph)
    {
        graph = new List<(int, double)>?[points.Length];
        foreach (var face in faces)
        {
            if (face.IsDefaultOrEmpty)
                continue;
            var previous = face[^1];
            foreach (var next in face)
            {
                if ((uint)previous >= (uint)points.Length || (uint)next >= (uint)points.Length)
                    return false;
                var length = FormControlTransform3d.EvaluatorLength(points[next].OffsetFrom(points[previous]));
                if (!double.IsFinite(length))
                    return false;
                (graph[previous] ??= []).Add((next, length));
                (graph[next] ??= []).Add((previous, length));
                previous = next;
            }
        }
        return true;
    }

    private static double ReadWeight(double t, FormControlFalloff falloff) => falloff switch
    {
        FormControlFalloff.Linear => 1 - t,
        FormControlFalloff.Quadratic => (1 - t) * (1 - t),
        _ => 1 - t * t * (3 - 2 * t),
    };
}
