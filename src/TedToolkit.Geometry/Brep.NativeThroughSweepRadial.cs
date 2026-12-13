// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/p9.rs::make_edge_in_face_with_vu_with_curve_identity
// and topology/edge.rs::add_oriented_eu_pair for the planar swept-wire union.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool TryReadNativeThroughSweepRadial(Brep primary, PlanarBooleanImprint first, PlanarBooleanImprint second,
        CancellationToken cancellationToken, out BrepEdgeUseReference[]?[] radial, out NativeSweepRadialStart?[] starts)
    {
        radial = new BrepEdgeUseReference[]?[_edges.Length];
        starts = new NativeSweepRadialStart?[_edges.Length];
        var offset = first.Body._faces.Length;
        if (primary.NativeSweepRadialStarts is not { } sourceStarts || first.EdgeSources is not { } firstOrigins ||
            second.EdgeSources is null || offset + second.Body._faces.Length != _faces.Length)
            return false;

        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            BrepEdgeId id = new(i);
            var occurrences = GetRadialEdgeUses(id);
            BrepEdgeId? left = null;
            var leftCount = 0;
            var rightFace = -1;
            foreach (var use in occurrences)
            {
                if (use.Face.Index >= offset)
                {
                    rightFace = use.Face.Index - offset;
                    continue;
                }
                var face = first.Body.GetFace(use.Face);
                var loop = first.Body.GetLoop(face.Loops[use.LoopIndex]);
                if (loop.TrimCount != GetLoop(GetFace(use.Face).Loops[use.LoopIndex]).TrimCount ||
                    loop.GetTrim(use.TrimIndex).Edge is not { } edge || left.HasValue && left != edge)
                    return false;
                left = edge;
                leftCount++;
            }

            if (left is not { } section)
            {
                if (occurrences.Length != 1)
                    return false;
                radial[i] = occurrences.ToArray();
                continue;
            }
            if (!TryReadCarrierDirection(id, out var direction))
                return false;

            var old = firstOrigins[section.Index];
            if (old >= 0)
            {
                BrepEdgeId source = new(old);
                var previous = primary.GetRadialEdgeUses(source);
                if (leftCount != occurrences.Length || previous.Length != leftCount || sourceStarts[old] is not { } seed ||
                    !primary.TryReadCarrierDirection(source, out var originalDirection))
                    return false;
                var sameDirection = originalDirection.Dot(direction) > 0;
                var cycle = new BrepEdgeUseReference[previous.Length];
                BrepEdgeUseReference? head = null;
                for (var slot = 0; slot < previous.Length; slot++)
                {
                    BrepEdgeUseReference? found = null;
                    foreach (var use in occurrences)
                    {
                        if (first.Fragments[use.Face.Index].Source != previous[slot].Face)
                            continue;
                        if (found.HasValue)
                            return false;
                        found = use;
                    }
                    if (found is not { } mapped)
                        return false;
                    cycle[sameDirection ? slot : previous.Length - 1 - slot] = mapped;
                    if (previous[slot] == seed.Occurrence)
                        head = mapped;
                }
                if (head is not { } anchor)
                    return false;
                radial[i] = cycle;
                starts[i] = new(anchor, sameDirection == seed.CarrierIncreasing, sameDirection == seed.CoedgeIncreasing);
                continue;
            }

            // MakeEdgeInFace starts with two Same/Opposite pairs on the primary support.
            // The old face owns the natural trim directed along the section. The other
            // pair belongs to the new face, or to the returning trim of the retained slit.
            if (leftCount != 2 || occurrences.Length is not (3 or 4) || rightFace < 0 ||
                !TryGetPrismPlane(second.Body.GetFace(new(rightFace)), out var sheet, out _))
                return false;
            var primarySlot = FirstPrimarySlot(occurrences, offset);
            var sourceFace = first.Fragments[occurrences[primarySlot].Face.Index].Source;
            if (!TryGetPrismPlane(primary.GetFace(sourceFace), out var support, out _) ||
                !support.ZAxis.Cross(sheet.ZAxis).TryNormalizeDirection(out var sectionDirection))
                return false;
            var alignment = sectionDirection.Dot(direction);
            if (alignment == 0)
                return false;
            var increasing = alignment > 0;
            var anchorSlot = -1;
            for (var slot = 0; slot < occurrences.Length; slot++)
            {
                var use = occurrences[slot];
                if (use.Face.Index >= offset)
                    continue;
                if (first.Fragments[use.Face.Index].Source != sourceFace)
                    return false;
                if (use.IsUpper == increasing)
                    continue;
                if (anchorSlot >= 0)
                    return false;
                anchorSlot = slot;
            }
            if (anchorSlot < 0)
                return false;

            // The glued incoming pairs occupy the predecessor sectors of the primary
            // imprint pairs, opposite the geometric fallback walk in SewSweepOutline.
            var sewn = new BrepEdgeUseReference[occurrences.Length];
            for (var slot = 0; slot < sewn.Length; slot++)
                sewn[slot] = occurrences[(anchorSlot + sewn.Length - slot) % sewn.Length];
            radial[i] = sewn;
            starts[i] = new(sewn[0], increasing, increasing);
        }
        return true;
    }

    private bool TryReadCarrierDirection(BrepEdgeId id, out Vector3d direction)
    {
        var edge = GetEdge(id);
        direction = default;
        return edge.StartVertex is { } start && edge.EndVertex is { } end &&
            GetVertex(end).Point.OffsetFrom(GetVertex(start).Point).TryNormalizeDirection(out direction);
    }

    private static int FirstPrimarySlot(ReadOnlySpan<BrepEdgeUseReference> uses, int offset)
    {
        for (var slot = 0; slot < uses.Length; slot++)
            if (uses[slot].Face.Index < offset)
                return slot;
        return -1;
    }
}
