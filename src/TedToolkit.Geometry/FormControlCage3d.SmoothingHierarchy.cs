// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts feature-forms/src/smooth.rs::{branches,smooth_points} and
// hierarchy.rs::level_faces to caller-owned refinement charts.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The active faces and authored features of a subdivision level in evaluator indices.</summary>
/// <param name="Faces">Face cycles including hidden neighbours. On the visible skin omit the caps of filled openings.</param>
/// <param name="Creases">Edge sharpness before subdivision to the visible depth.</param>
/// <param name="Pinned">Indices with positive vertex sharpness at this level.</param>
/// <param name="FirstSteps">First visible vertex along each directed edge that spans multiple evaluator edges.
/// An absent entry means a direct connection. Both directions can name different vertices.</param>
public sealed record FormCageSmoothNet(ImmutableArray<ImmutableArray<int>> Faces,
    ImmutableArray<SubdivisionCrease> Creases = default, ImmutableArray<int> Pinned = default,
    ImmutableDictionary<CageEdge, int>? FirstSteps = null);

/// <summary>The selected controls attached to one logical net within a refined cage.</summary>
/// <param name="Net">The topology and sharp features at the editing depth.</param>
/// <param name="Moving">Unique control indices assigned to this level, with weights in [0, 1].</param>
public readonly record struct FormCageSmoothSelection(FormCageSmoothNet Net, ImmutableArray<FormControlWeight> Moving);

public sealed partial class FormControlCage3d
{
    /// <summary>Relaxes controls against their own level while respecting the visible rim and crease layout.</summary>
    /// <param name="points">Current evaluator positions shared by every level, including hidden neighbours.</param>
    /// <param name="skin">The visible net and its crease and vertex constraints.</param>
    /// <param name="levels">One entry per depth from the base to the evaluator, including empty selections.</param>
    /// <param name="mode">How to relax interior points.</param>
    /// <param name="strength">Fraction of a full step, above zero and at most one.</param>
    /// <param name="iterations">Number of simultaneous steps from one through 100.</param>
    /// <param name="moved">New positions in control order, empty when all selected points are held or on refusal.</param>
    /// <param name="collapsedBoundary">Controls bounding collapsed regions that cannot move.</param>
    /// <returns>Whether the layout, selection and steps fit the smoothing limits.</returns>
    /// <remarks>A control stays fixed if its level disagrees with the visible rim or crease branches.
    /// A crease that has faded at the visible depth still guides the step on its own net.</remarks>
    public static bool TrySmoothRefinedControls(ReadOnlySpan<Point3d> points, FormCageSmoothNet skin,
        ReadOnlySpan<FormCageSmoothSelection> levels, FormCageSmoothing mode, double strength, int iterations,
        out FormControlMove[] moved, ReadOnlySpan<int> collapsedBoundary = default)
    {
        moved = [];
        if (points.Length is 0 or > MaximumControls || levels.Length is 0 or > 5 ||
            collapsedBoundary.Length > MaximumSmoothingCorners || !TryReadFeatures(skin, points.Length, 0, out var visible))
            return false;
        foreach (var index in collapsedBoundary)
        {
            if ((uint)index >= (uint)points.Length)
                return false;
            visible.Pinned.Add(index);
        }

        var selected = new bool[points.Length];
        var prepared = new List<FormCageSmoothLevel>();
        for (var depth = 0; depth < levels.Length; depth++)
        {
            var (net, moving) = levels[depth];
            if (moving.IsDefaultOrEmpty)
                continue;
            if (moving.Length > points.Length || !TryReadFeatures(net, points.Length, levels.Length - 1 - depth, out var own))
                return false;

            var free = ImmutableArray.CreateBuilder<FormControlWeight>();
            foreach (var pick in moving)
            {
                var vertex = pick.Index;
                if ((uint)vertex >= (uint)points.Length || selected[vertex] || pick.Weight is not (>= 0 and <= 1))
                    return false;
                selected[vertex] = true;
                if (!visible.Pinned.Contains(vertex) && !own.Pinned.Contains(vertex) && visible.Matches(own, vertex))
                    free.Add(pick);
            }
            prepared.Add(new(net.Faces, [.. own.SharpEdges], free.ToImmutable()));
        }
        return TrySmoothControls(points, prepared.ToArray(), mode, strength, iterations, out moved);
    }

    private sealed class SmoothFeatures
    {
        internal HashSet<int> Pinned { get; } = [];
        internal List<CageEdge> SharpEdges { get; } = [];
        private readonly Dictionary<int, HashSet<(bool Sharp, int First)>> _branches = [];

        internal bool Matches(SmoothFeatures other, int vertex)
        {
            var a = _branches.GetValueOrDefault(vertex);
            var b = other._branches.GetValueOrDefault(vertex);
            return a is null ? b is null : b is not null && a.SetEquals(b);
        }

        internal void Connect(CageEdge edge, bool sharp, ImmutableDictionary<CageEdge, int>? firstSteps)
        {
            if (!_branches.TryGetValue(edge.Start, out var set))
                _branches.Add(edge.Start, set = []);
            var next = firstSteps is not null && firstSteps.TryGetValue(edge, out var first) ? first : edge.End;
            set.Add((sharp, next));
        }
    }

    private static bool TryReadFeatures(FormCageSmoothNet net, int count, int finer, out SmoothFeatures features)
    {
        features = new();
        if (net is null || net.Faces.IsDefault || net.Faces.Length > MaximumFaces ||
            net.Creases.AsSpan().Length > MaximumSmoothingCorners || net.Pinned.AsSpan().Length > count ||
            net.FirstSteps?.Count > 2 * MaximumSmoothingCorners)
            return false;
        foreach (var id in net.Pinned.AsSpan())
        {
            if ((uint)id >= (uint)count)
                return false;
            features.Pinned.Add(id);
        }
        if (net.FirstSteps is { } steps)
            foreach (var (edge, first) in steps)
                if ((uint)edge.Start >= (uint)count || (uint)edge.End >= (uint)count || edge.Start == edge.End ||
                    (uint)first >= (uint)count || first == edge.Start)
                    return false;

        var uses = new Dictionary<(int Start, int End), int>();
        var remaining = MaximumSmoothingCorners;
        foreach (var face in net.Faces)
        {
            if (face.IsDefault || face.Length < 3 || face.Length > remaining)
                return false;
            remaining -= face.Length;
            var previous = face[^1];
            foreach (var index in face)
            {
                if (index == previous || (uint)index >= (uint)count)
                    return false;
                var edge = new CageEdge(previous, index).Key;
                uses[edge] = uses.GetValueOrDefault(edge) + 1;
                previous = index;
            }
        }

        foreach (var (edge, incidence) in uses)
            if (incidence == 1)
            {
                features.Connect(new(edge.Start, edge.End), false, net.FirstSteps);
                features.Connect(new(edge.End, edge.Start), false, net.FirstSteps);
            }

        foreach (var (edge, authored) in net.Creases.AsSpan())
        {
            if ((uint)edge.Start >= (uint)count || (uint)edge.End >= (uint)count || edge.Start == edge.End ||
                authored is not (>= 0 and <= 10))
                return false;
            if (authored == 0)
                continue;
            features.SharpEdges.Add(edge);
            var sharpness = authored;
            for (var level = 0; level < finer; level++)
                sharpness = CatmullClarkSubdivision3d.DecaySharpness(sharpness);
            if (sharpness > 0)
            {
                features.Connect(edge, true, net.FirstSteps);
                features.Connect(new(edge.End, edge.Start), true, net.FirstSteps);
            }
        }
        return true;
    }
}
