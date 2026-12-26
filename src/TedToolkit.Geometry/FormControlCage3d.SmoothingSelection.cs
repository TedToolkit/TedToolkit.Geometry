// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts engine/src/cmd/forms_prototype.rs::smooth and schema/forms_prototype.rs::Smooth.
// The caller supplies the visible logical net and the editor's selection constraints.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class FormControlCage3d
{
    /// <summary>Resolves a control selection and reports the positions changed by smoothing a quad cage.</summary>
    /// <param name="vertices">Distinct picked controls. Empty selects every selectable control used by a face.</param>
    /// <param name="moved">Changed positions in increasing index order, or an empty array on refusal.</param>
    /// <param name="weights">One weight from zero through one per pick. Omit for unit weights.</param>
    /// <param name="mode">How an interior point approaches its neighbours.</param>
    /// <param name="strength">The fraction of each weighted step, above zero and at most one.</param>
    /// <param name="iterations">One through 100 simultaneous steps.</param>
    /// <param name="selectable">One pick permission per control. Empty makes all controls selectable.</param>
    /// <param name="mirrorPartners">A reciprocal map of mirror partners, indexed by control. Controls past
    /// the end of the map and controls paired with themselves move independently.</param>
    /// <param name="fixedBoundary">Control indices held by a profile boundary, including any fixed corners.</param>
    /// <param name="creasedEdges">Sharp edges in addition to the open rim.</param>
    /// <returns>True when the request is valid and at least one position changes by more than 1e-9.</returns>
    /// <remarks>Pick permissions apply before adding mirror copies. Both members of a mirror pair receive
    /// the larger picked weight. Held controls are removed last and still contribute to their neighbours.
    /// The returned moves are proposals on this single control net. The cage stays immutable.</remarks>
    public bool TrySmoothSelection(ReadOnlySpan<int> vertices, out FormControlMove[] moved,
        ImmutableArray<double> weights = default, FormCageSmoothing mode = FormCageSmoothing.Smooth,
        double strength = .5, int iterations = 1, ReadOnlySpan<bool> selectable = default,
        ReadOnlySpan<int> mirrorPartners = default, ReadOnlySpan<int> fixedBoundary = default,
        ReadOnlySpan<CageEdge> creasedEdges = default)
    {
        moved = [];
        var count = _controls.Length;
        if (vertices.Length > count || !weights.IsDefault && weights.Length != vertices.Length ||
            !selectable.IsEmpty && selectable.Length != count || mirrorPartners.Length > count || fixedBoundary.Length > count)
            return false;
        foreach (var weight in weights.AsSpan())
            if (weight is not (>= 0 and <= 1))
                return false;

        // Keep zero-weight picks distinct from absent points. They still
        // participate in duplicate detection and in the solver's sharp runs.
        var selected = new double[count];
        Array.Fill(selected, -1d);
        if (vertices.IsEmpty)
        {
            foreach (var face in _faces)
                for (var corner = 0; corner < 4; corner++)
                {
                    var id = face[corner];
                    if (selectable.IsEmpty || selectable[id])
                        selected[id] = 1;
                }
        }
        else
        {
            for (var i = 0; i < vertices.Length; i++)
            {
                var id = vertices[i];
                if ((uint)id >= (uint)count || !selectable.IsEmpty && !selectable[id] || selected[id] >= 0)
                    return false;
                selected[id] = weights.IsDefault ? 1 : weights[i];
            }
        }

        // Process each pair once. A malformed map could otherwise propagate
        // a weight through a longer chain in an order-dependent way.
        for (var id = 0; id < mirrorPartners.Length; id++)
        {
            var partner = mirrorPartners[id];
            if ((uint)partner >= (uint)mirrorPartners.Length || mirrorPartners[partner] != id)
                return false;
            if (id < partner)
                selected[id] = selected[partner] = Math.Max(selected[id], selected[partner]);
        }
        foreach (var id in fixedBoundary)
        {
            if ((uint)id >= (uint)count)
                return false;
            selected[id] = -1;
        }

        var moving = new List<FormControlWeight>();
        for (var id = 0; id < selected.Length; id++)
            if (selected[id] >= 0)
                moving.Add(new(id, selected[id]));
        return TrySmoothControls(moving.ToArray(), mode, strength, iterations, out moved, creasedEdges) && moved.Length != 0;
    }
}
