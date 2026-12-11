// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/fillet_classification.rs and fillet_executive/session/classification.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A rail classified on a support face. The boundary IDs in the classification belong to the support body.</summary>
public sealed record BrepAttachedRailClassification(Brep RailBody, BrepEdgeId Rail, Brep SupportBody,
    BrepFaceId Support, BrepFaceCurveClassification Classification);

/// <summary>A rail crossing with its actual support bodies. The side use and first contact belong to
/// <see cref="FirstBody"/> and the second contact belongs to <see cref="SecondBody"/>.</summary>
public sealed record BrepAttachedRailCrossing(Brep FirstBody, Brep SecondBody, BrepBlendRailCrossing Crossing);

public sealed partial class Brep
{
    /// <summary>Classifies the spatial edge of a rail body on a face of this body, retaining both source identities.</summary>
    public bool TryClassifyBlendRail(BrepFaceId support, Brep railBody, BrepEdgeId rail,
        [NotNullWhen(true)] out BrepAttachedRailClassification? result, double tolerance = DefaultTolerance,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(railBody);
        var edge = railBody.RequireEdgeForQuery(rail);
        result = null;
        if (!TryClassifyFaceCurve(support, edge.Curve, edge.Interval, out var classification, tolerance, cancellationToken))
            return false;
        result = new(railBody, rail, this, support, classification);
        return true;
    }

    /// <summary>Solves a crossing using the given body's opposite support face and retains the two support owners.</summary>
    public bool TrySolveBlendRailCrossing(BrepEdgeUseReference side, Brep otherBody, BrepFaceId otherFace,
        double crossingOffset, double otherOffset, [NotNullWhen(true)] out BrepAttachedRailCrossing? result,
        double? edgeSeed = null, Point2d? otherSeed = null, double tolerance = 1e-6,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(otherBody);
        result = null;
        if (!TrySolveBlendRailCrossingCore(side, otherBody, otherFace, crossingOffset, otherOffset, out var crossing,
            edgeSeed, otherSeed, tolerance, cancellationToken))
            return false;
        result = new(this, otherBody, crossing);
        return true;
    }
}
