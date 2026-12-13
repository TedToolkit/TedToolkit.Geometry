// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the caller-owned linear surface fillet in session/surface.rs and its two rail insertions.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>The independent linear fillet sheet and both updated base snapshots.</summary>
public sealed record PlanarSurfaceFilletResult(Brep Sheet, BrepProvenance FirstBase, BrepProvenance SecondBase);

public sealed partial class BrepProvenance
{
    /// <summary>Builds the maximal linear-section fillet between two affine faces and splits each face at its rail.</summary>
    /// <remarks>The inputs must cover their full natural rectangles. Pass the same snapshot for two faces on one
    /// body. Both output bases then refer to the same final snapshot. The returned sheet has independent topology.</remarks>
    public bool TryCreateLinearPlanarSurfaceFillet(BrepFaceId firstFace, BrepProvenance secondBase, BrepFaceId secondFace,
        double firstOffset, double secondOffset, double tolerance, [NotNullWhen(true)] out PlanarSurfaceFilletResult? result,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(secondBase);
        cancellationToken.ThrowIfCancellationRequested();
        result = null;
        var shared = ReferenceEquals(this, secondBase);
        ValidateIndex(firstFace.Index, Body.Faces.Length);
        ValidateIndex(secondFace.Index, secondBase.Body.Faces.Length);
        var a = Body.GetFace(firstFace);
        var b = secondBase.Body.GetFace(secondFace);
        if ((shared && firstFace == secondFace) ||
            CertifiedFaceTrims.TryCreate(Body, a)?.CoversRectangle(a.Surface.ActiveSurfaceBounds) != true ||
            CertifiedFaceTrims.TryCreate(secondBase.Body, b)?.CoversRectangle(b.Surface.ActiveSurfaceBounds) != true ||
            !ExactRoundBuilder.TryCreateLinearPlanarSurfaceFillet(a.Surface, b.Surface, firstOffset, secondOffset, tolerance,
                out var sheet, cancellationToken))
            return false;

        var patch = sheet.Faces[0].Surface;
        var domain = patch.ActiveSurfaceBounds;
        var firstRail = patch.CreateIsoCurveAtV(domain.V.Min);
        var secondRail = patch.CreateIsoCurveAtV(domain.V.Max);
        var firstChanges = new BrepPlanarFaceSplitTracking();
        var secondChanges = new BrepPlanarFaceSplitTracking();
        if (!BrepStitcher.TrySplitFaceByPlanarLines(Body, firstFace, [firstRail], Math.Max(tolerance, Body.Tolerance),
                cancellationToken, out var firstCut, firstChanges) || firstCut is not { Regions.Length: 2 } first)
            return false;
        var secondInput = shared ? first.Body : secondBase.Body;
        var secondId = shared ? Array.IndexOf(firstChanges.Faces, secondFace.Index) : secondFace.Index;
        if (secondId < 0 || !BrepStitcher.TrySplitFaceByPlanarLines(secondInput, new(secondId), [secondRail],
                Math.Max(tolerance, secondInput.Tolerance), cancellationToken, out var secondCut, secondChanges) ||
            secondCut is not { Regions.Length: 2 } second)
            return false;

        // Run application split rules only after both rail insertions succeeded.
        cancellationToken.ThrowIfCancellationRequested();
        var firstResult = ApplyRailCut(first.Body, firstChanges);
        var secondResult = (shared ? firstResult : secondBase).ApplyRailCut(second.Body, secondChanges);
        result = new(sheet, shared ? secondResult : firstResult, secondResult);
        return true;
    }

    private BrepProvenance ApplyRailCut(Brep body, BrepPlanarFaceSplitTracking changes) => new(body,
        ApplyEdits(_faces, changes.Edits.Faces, changes.Faces), ApplyEdits(_edges, changes.Edits.Edges, changes.Edges),
        Select(_vertices, changes.Vertices));
}