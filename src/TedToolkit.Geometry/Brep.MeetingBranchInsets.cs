// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts offset/offset_executive/p2.rs::{meeting_planar_insets,MeetingInsets::refuse}.

namespace TedToolkit.Geometry;

/// <summary>The two displaced walls of a surviving protrusion leave a positive gap within the body's tolerance.</summary>
public sealed class BrepOffsetWallsMeetAcrossException : InvalidOperationException
{
    internal BrepOffsetWallsMeetAcrossException(BrepFaceId face, double distance, double largestDistance)
        : base(FormattableString.Invariant($"The offset of face {face.Index} by {distance} vanishes: the wall reaches half the width between two opposite faces (the largest wall that fits is {largestDistance})."))
    {
        Face = face;
        Distance = distance;
        LargestDistance = largestDistance;
    }

    /// <summary>Gets the first source face of the narrowest pair of meeting walls.</summary>
    public BrepFaceId Face { get; }

    /// <summary>Gets the requested inward wall thickness in model units.</summary>
    public double Distance { get; }

    /// <summary>Gets half the width between the original walls in model units.</summary>
    public double LargestDistance { get; }
}

public sealed partial class Brep
{
    private void RefuseMeetingBranchInsets(List<DetachedBranch> branches, Point3d origin, double wall, double resolution,
        CancellationToken cancellationToken)
    {
        BrepFaceId? first = null;
        var narrowest = double.PositiveInfinity;
        foreach (var branch in branches)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var solid = branch.Body;
            if (branch.SourceFaces.Length != 5 || solid.Faces.Length != 6 ||
                !ExactRoundBuilder.HasRectangularChamferTopology(solid, new(0), resolution))
                continue;
            var planes = solid.ReadPlanarFaceSupports(new bool[6], origin, resolution, cancellationToken);
            if (solid.IsPlanarBranchConsumed(planes, wall, Tolerance, cancellationToken, out var unseparated) || !unseparated)
                continue;
            // The five original faces remain in source-ID order. The sixth is the temporary attachment cap.
            for (var i = 0; i < branch.SourceFaces.Length; ++i)
                for (var j = i + 1; j < branch.SourceFaces.Length; ++j)
                {
                    var a = planes[i];
                    var b = planes[j];
                    if (a.Normal != b.Normal.Scale(-1)) continue;
                    var gap = a.Level + b.Level;
                    if (!(gap > Tolerance && gap - 2 * wall <= Tolerance && gap >= 2 * wall)) continue;
                    var face = branch.SourceFaces[i];
                    if (gap < narrowest || (gap == narrowest && face.Index < first!.Value.Index))
                        (first, narrowest) = (face, gap);
                }
        }
        if (first is { } witness && CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
            throw new BrepOffsetWallsMeetAcrossException(witness, wall, narrowest / 2);
    }
}
