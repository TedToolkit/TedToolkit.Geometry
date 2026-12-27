// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts feature-forms/src/hierarchy.rs::{evaluate_at_depth,apply_details,apply_sharpness}
// and feature-forms/src/lib.rs::Cage::step.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

/// <summary>An absolute corner constraint at a control's index in one subdivision level.</summary>
/// <param name="Index">The evaluator control index.</param>
/// <param name="Sharpness">A value from zero through ten. Zero clears the inherited constraint.</param>
public readonly record struct FormCornerCrease(int Index, double Sharpness);

/// <summary>Replaces only the constraints named at one level, retaining all other inherited values.</summary>
/// <param name="Creases">Distinct undirected edges with absolute sharpnesses. Zero removes a crease.</param>
/// <param name="Corners">Distinct evaluator controls with absolute corner sharpnesses.</param>
public sealed record FormLevelSharpness(ImmutableArray<SubdivisionCrease> Creases = default,
    ImmutableArray<FormCornerCrease> Corners = default);

/// <summary>Edits applied after entering a level and before subdividing to the next.</summary>
/// <param name="Details">One additive model-space displacement per edited control, indexed at this level.</param>
/// <param name="Sharpness">Sparse overrides, or null to keep the inherited crease list in its current order.</param>
public readonly record struct FormCageLevel(ImmutableArray<FormControlDisplacement> Details = default,
    FormLevelSharpness? Sharpness = null);

public sealed partial class FormControlCage3d
{
    /// <summary>Replays an ordinary quad hierarchy to a specified control level.</summary>
    /// <param name="depth">Requested depth from zero (the edited base) through four.</param>
    /// <param name="levels">One entry per authored level, starting at zero. Later edits are not visited.</param>
    /// <param name="evaluator">The full control mesh at that level, or null on refusal.</param>
    /// <param name="creases">Optional distinct base edge creases before level-zero edits.</param>
    /// <param name="cornerSharpness">Optional base sharpness per control before level-zero edits.</param>
    /// <param name="cancellationToken">Cancels evaluation between subdivision steps.</param>
    /// <returns>True when the mesh, sharpness, edits and requested subdivisions fit the editable cage limits.</returns>
    /// <remarks>The initial layout has one root per quad, at most 10,000. Every step retains the old control
    /// indices, then appends edge points in first encounter order followed by face points in parent order.
    /// Each level uses these indices even for controls hidden by the logical layout. Replay assumes no
    /// topology operations between levels. Each reached cage permits 40,000 controls and 30,000 faces.</remarks>
    /// <exception cref="OperationCanceledException">The operation was cancelled.</exception>
    public bool TryReplayLevels(int depth, ReadOnlySpan<FormCageLevel> levels,
        [NotNullWhen(true)] out CatmullClarkRefinement? evaluator, ReadOnlySpan<SubdivisionCrease> creases = default,
        ReadOnlySpan<double> cornerSharpness = default, CancellationToken cancellationToken = default)
    {
        evaluator = null;
        if (!TryReplayLevelSequence(depth, levels, out var sequence, creases, cornerSharpness, cancellationToken))
            return false;
        evaluator = sequence[depth];
        return true;
    }

    // Layout also needs all coarser charts with their own crease state.
    internal bool TryReplayLevelSequence(int depth, ReadOnlySpan<FormCageLevel> levels,
        out CatmullClarkRefinement[] sequence, ReadOnlySpan<SubdivisionCrease> creases = default,
        ReadOnlySpan<double> cornerSharpness = default, CancellationToken cancellationToken = default)
    {
        sequence = [];
        if (levels.Length is < 1 or > 5 || (uint)depth >= (uint)levels.Length || _faces.Length > 10_000 ||
            _faces.Length * (1 << (2 * depth)) > MaximumFaces || creases.Length > 4 * _faces.Length ||
            !cornerSharpness.IsEmpty && cornerSharpness.Length != _controls.Length)
            return false;
        cancellationToken.ThrowIfCancellationRequested();
        foreach (var point in _controls)
            if (!IsEditablePoint(point))
                return false;
        foreach (var sharpness in cornerSharpness)
            if (sharpness is not (>= 0 and <= 10))
                return false;

        var faces = ImmutableArray.CreateBuilder<ImmutableArray<int>>(_faces.Length);
        foreach (var face in _faces)
            faces.Add([face.A, face.B, face.C, face.D]);
        var corners = ImmutableCollectionsMarshal.AsImmutableArray(cornerSharpness.IsEmpty
            ? new double[_controls.Length] : cornerSharpness.ToArray());
        var cage = new CatmullClarkRefinement([.. _controls], faces.MoveToImmutable(), [.. creases], corners);
        var history = new CatmullClarkRefinement[depth + 1];
        for (var level = 0; ; level++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (details, overrides) = levels[level];
            var controls = cage.Controls;
            if (!details.IsDefaultOrEmpty)
            {
                if (details.Length > controls.Length)
                    return false;
                var edited = controls.ToBuilder();
                var seen = new HashSet<int>();
                foreach (var (id, delta) in details)
                {
                    if ((uint)id >= (uint)controls.Length || !seen.Add(id) || !delta.IsFinite)
                        return false;
                    edited[id] = edited[id].Along(delta, 1);
                }
                controls = edited.MoveToImmutable();
            }
            foreach (var point in controls)
                if (!IsEditablePoint(point))
                    return false;

            // Validate the base even for a depth-zero read, before an override
            // can hide a bad source edge. A refined cage already has valid fans.
            Dictionary<(int Start, int End), int>? edges = null;
            var inherited = cage.Creases;
            corners = cage.CornerSharpness;
            if (level == 0 || overrides is not null || level < depth && !inherited.IsEmpty)
            {
                edges = CatmullClarkSubdivision3d.IndexLevelEdges(controls.Length, cage.Faces.AsSpan());
                if (edges is null)
                    return false;
                if (level == 0 && !ValidLevelCreases(inherited.AsSpan(), edges))
                    return false;
                if (overrides is not null)
                {
                    if (!ValidLevelCreases(overrides.Creases.AsSpan(), edges) ||
                        !TryOverrideCorners(overrides.Corners.AsSpan(), corners, out corners))
                        return false;
                    inherited = OverrideLevelEdges(overrides.Creases.AsSpan(), inherited);
                }
            }

            history[level] = new(controls, cage.Faces, inherited, corners);
            if (level == depth)
            {
                sequence = history;
                return true;
            }

            if (!CatmullClarkSubdivision3d.TryRefine(controls.AsSpan(), cage.Faces.AsSpan(), out var next,
                inherited.AsSpan(), corners.AsSpan()) || next.Controls.Length > MaximumControls)
                return false;

            // Cage::step emits the two children in the source crease's endpoint
            // order. TryRefine already computed their values in mesh edge order.
            if (!next.Creases.IsEmpty)
            {
                var children = ImmutableArray.CreateBuilder<SubdivisionCrease>(next.Creases.Length);
                foreach (var (edge, value) in inherited)
                {
                    var sharpness = CatmullClarkSubdivision3d.DecaySharpness(value);
                    if (sharpness <= 0)
                        continue;
                    var middle = controls.Length + edges![edge.Key];
                    children.Add(new(new(edge.Start, middle), sharpness));
                    children.Add(new(new(edge.End, middle), sharpness));
                }
                next = next with { Creases = children.MoveToImmutable() };
            }
            cage = next;
        }
    }

    private static bool ValidLevelCreases(ReadOnlySpan<SubdivisionCrease> creases,
        Dictionary<(int Start, int End), int> edges)
    {
        if (creases.Length > edges.Count)
            return false;
        var seen = new HashSet<int>();
        foreach (var (edge, value) in creases)
            if (value is not (>= 0 and <= 10) || !edges.TryGetValue(edge.Key, out var index) || !seen.Add(index))
                return false;
        return true;
    }

    private static bool TryOverrideCorners(ReadOnlySpan<FormCornerCrease> overrides, ImmutableArray<double> current,
        out ImmutableArray<double> corners)
    {
        corners = current;
        if (overrides.IsEmpty)
            return true;
        if (overrides.Length > current.Length)
            return false;
        var updated = current.ToBuilder();
        var seen = new HashSet<int>();
        foreach (var (index, value) in overrides)
        {
            if ((uint)index >= (uint)current.Length || value is not (>= 0 and <= 10) || !seen.Add(index))
                return false;
            updated[index] = value;
        }
        corners = updated.MoveToImmutable();
        return true;
    }

    private static ImmutableArray<SubdivisionCrease> OverrideLevelEdges(ReadOnlySpan<SubdivisionCrease> overrides,
        ImmutableArray<SubdivisionCrease> current)
    {
        var assigned = new SortedDictionary<(int Start, int End), double>();
        foreach (var (edge, value) in overrides)
            assigned.Add(edge.Key, value);
        foreach (var (edge, value) in current)
            assigned.TryAdd(edge.Key, value);
        var kept = ImmutableArray.CreateBuilder<SubdivisionCrease>();
        foreach (var ((start, end), value) in assigned)
            if (value > 0)
                kept.Add(new(new(start, end), value));
        return kept.ToImmutable();
    }
}

public static partial class CatmullClarkSubdivision3d
{
    // Replay needs the validated edge numbering even for the terminal cage,
    // where taking another subdivision step could exceed the face budget.
    internal static Dictionary<(int Start, int End), int>? IndexLevelEdges(int count, ReadOnlySpan<ImmutableArray<int>> faces) =>
        TryBuildTopology(count, faces, out var topology) ? topology.Lookup : null;
}
