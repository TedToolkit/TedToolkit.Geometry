// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/p9.rs::make_edge_in_face_with_vu_with_curve_identity and
// primitive/primitive_creation/model/merge.rs::Driver::manifold_boolean.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    // The native wire union creates both primary pcurves in the merge's owner namespace.
    // This union restores the 3D carriers and supports to body ownership, leaving the trim bindings.
    private Brep WithSweepImprintTrimOwners(int[]? edgeSources, CancellationToken cancellationToken)
    {
        if (edgeSources is null)
            return this;

        BrepLoop[]? loops = null;
        for (var i = 0; i < _loops.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var loop = _loops[i];
            BrepTrim[]? updated = null;
            for (var j = 0; j < loop.TrimCount; j++)
            {
                var trim = loop.GetTrim(j);
                if (trim.Edge is not { } edge || edgeSources[edge.Index] != -1)
                    continue;
                updated ??= Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
                updated[j] = trim with { UvOwnerNamespace = BrepUvTrimOwnerNamespace.SweepMergePrimary };
            }
            if (updated is not null)
                (loops ??= (BrepLoop[])_loops.Clone())[i] = new(updated, loop.Vertex);
        }
        return loops is null ? this : new(_vertices, _edges, loops, _faces, _shells, _regions, _authoredRadialUses,
            tolerance: Tolerance);
    }
}
