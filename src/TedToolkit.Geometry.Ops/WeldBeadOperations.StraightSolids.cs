// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exposes SolidCore's straight bead sweeps as portable bodies. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class WeldBeadOperations
{
    /// <summary>Sweeps a weld section along a straight joint between two planar support directions.</summary>
    /// <param name="start">The start of the underlying straight joint.</param>
    /// <param name="end">The end of the underlying joint.</param>
    /// <param name="firstSupport">The direction from the joint toward the first toe.</param>
    /// <param name="secondSupport">The direction from the joint toward the second toe.</param>
    /// <param name="rails">The portable rail dimensions. The support directions supply the wedge.</param>
    /// <param name="sagitta">The signed arc height over the chord.</param>
    /// <param name="spans">The fractions along the joint where the weld is present. An empty span list covers the whole joint.</param>
    /// <param name="beads">Separate portable solids, one per contiguous span, on success.</param>
    /// <param name="failure">The refusal and any retry fit.</param>
    /// <returns>True when all requested spans can be swept with square caps.</returns>
    public static bool TryCreateStraightSolids(Coordinate3 start, Coordinate3 end, Coordinate3 firstSupport, Coordinate3 secondSupport,
        ExactChamferRecord rails, double sagitta, ReadOnlySpan<WeldBeadSpan> spans, out ImmutableArray<BrepRecord> beads,
        out StraightWeldBeadFailure failure) =>
        TryCreateStraightSolids(start, end, firstSupport, secondSupport, rails, sagitta, spans, WeldBeadEnd.Square,
            WeldBeadEnd.Square, out beads, out failure);

    /// <summary>Constructs detached weld solids with square, tapered or rounded ends along a straight joint.</summary>
    /// <param name="start">The start of the underlying joint.</param>
    /// <param name="end">The end of the underlying joint.</param>
    /// <param name="firstSupport">The direction from the joint toward the first toe.</param>
    /// <param name="secondSupport">The direction from the joint toward the second toe.</param>
    /// <param name="rails">The portable rail dimensions. The support directions supply the wedge.</param>
    /// <param name="sagitta">The signed arc height over the chord.</param>
    /// <param name="spans">The fractions along the joint where the weld is present. An empty list covers the whole joint.</param>
    /// <param name="startShape">The shape at the start of each contiguous span.</param>
    /// <param name="endShape">The shape at the end of each contiguous span.</param>
    /// <param name="beads">Separate portable solids, one per contiguous span, on success.</param>
    /// <param name="failure">The refusal and any retry fit.</param>
    /// <param name="fitTolerance">Positive finite model-space tolerance for the rounded end surface.</param>
    /// <returns>True when every requested span forms a closed solid.</returns>
    public static bool TryCreateStraightSolids(Coordinate3 start, Coordinate3 end, Coordinate3 firstSupport, Coordinate3 secondSupport,
        ExactChamferRecord rails, double sagitta, ReadOnlySpan<WeldBeadSpan> spans, WeldBeadEnd startShape, WeldBeadEnd endShape,
        out ImmutableArray<BrepRecord> beads, out StraightWeldBeadFailure failure, double fitTolerance = .01)
    {
        beads = [];
        ChamferSize dimensions;
        try
        {
            dimensions = rails switch
            {
                SetbackChamferRecord size => ChamferSize.FromSetbacks(size.FirstDistance, size.SecondDistance),
                AngledChamferRecord size => ChamferSize.FromDistanceAndAngle(size.Distance, size.AngleRadians),
                ChordChamferRecord size => ChamferSize.FromChord(size.Length),
                _ => throw new ArgumentException("Unknown chamfer rail dimensions.", nameof(rails)),
            };
        }
        catch (ArgumentException)
        {
            failure = new(StraightWeldBeadRefusal.Rails);
            return false;
        }
        var line = new LineSegment3d(new(start.X, start.Y, start.Z), new(end.X, end.Y, end.Z));
        if (!WeldBeadGeometry.TryCreateStraightSolids(line, new(firstSupport.X, firstSupport.Y, firstSupport.Z),
                new(secondSupport.X, secondSupport.Y, secondSupport.Z), dimensions, sagitta, spans, startShape, endShape,
                out var solids, out failure, fitTolerance: fitTolerance))
            return false;
        beads = [.. solids.Select(BrepConverter.ToRecord)];
        return true;
    }
}
