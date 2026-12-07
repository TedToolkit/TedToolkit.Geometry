// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts portable planar weld attachment from SolidCore. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class WeldBeadOperations
{
    /// <summary>Creates separate square-ended weld solids at a straight edge of a portable body.</summary>
    /// <param name="source">The body carrying the two planar trimmed supports.</param>
    /// <param name="edge">The edge index in the source record.</param>
    /// <param name="firstSupport">The index of the face that receives the first leg, or null for the first radial face.</param>
    /// <param name="firstLeg">The positive setback measured within the first support.</param>
    /// <param name="secondLeg">The positive setback measured within the other support.</param>
    /// <param name="sagitta">The signed height over the chord.</param>
    /// <param name="spans">The fractions along the edge that receive weld, or an empty list for the entire edge.</param>
    /// <param name="beads">The separate portable solids on success, or an empty array on refusal.</param>
    /// <param name="failure">The geometric refusal and available fit in the source record's indices.</param>
    /// <returns>True when every requested section can be laid on the source edge.</returns>
    public static bool TryCreatePlanarWeldBeads(BrepRecord source, int edge, int? firstSupport, double firstLeg, double secondLeg,
        double sagitta, ReadOnlySpan<WeldBeadSpan> spans, out ImmutableArray<BrepRecord> beads, out BrepPlanarWeldFailure failure)
    {
        beads = [];
        ChamferSize size;
        try
        {
            size = ChamferSize.FromSetbacks(firstLeg, secondLeg);
        }
        catch (ArgumentOutOfRangeException)
        {
            failure = new(BrepPlanarWeldRefusal.Construction, Construction: new(StraightWeldBeadRefusal.Rails));
            return false;
        }
        var part = BrepConverter.ToKernel(source, validateTopology: true);
        var face = firstSupport is { } index ? new BrepFaceId(index) : (BrepFaceId?)null;
        if (!part.TryCreatePlanarWeldBeads(new(edge), size, sagitta, spans, out var result, out failure, face))
            return false;
        beads = [.. result.Select(BrepConverter.ToRecord)];
        return true;
    }
}
