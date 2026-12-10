// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's blend/feature_executive/annular.rs feature patch assembly. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Restores a wall across a selected annular groove and closes the extracted groove as a separate solid.</summary>
    /// <param name="faces">All distinct faces of the groove in this snapshot.</param>
    /// <param name="restored">The solid with the cylindrical or tapered wall restored, or <see langword="null"/> on refusal.</param>
    /// <param name="extracted">The selected groove closed by the short continuation between its rims, or <see langword="null"/> on refusal.</param>
    /// <param name="cancellationToken">Cancels recognition, assembly, and validation of the two solids.</param>
    /// <returns>True when the selected groove can be removed and both results are closed outward solids.</returns>
    /// <remarks>Supports square grooves on a common shaft or bore support, square shaft grooves between intersecting supports,
    /// and V and round grooves in cylindrical shafts. Both results are new snapshots. The extracted body retains the selected
    /// charts and their rim curves.</remarks>
    /// <exception cref="ArgumentException">The selection is empty, too large, or contains a duplicate.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A selected face ID is outside this snapshot.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryRemoveRingGroove(ReadOnlySpan<BrepFaceId> faces, [NotNullWhen(true)] out Brep? restored,
        [NotNullWhen(true)] out Brep? extracted, CancellationToken cancellationToken = default)
    {
        restored = null;
        extracted = null;
        if (RemoveRingGrooveWithSources(faces, cancellationToken, includeExtractedFeature: true) is not
            { Extracted: { } feature } removal)
            return false;
        restored = removal.Body;
        extracted = feature;
        return true;
    }

    private Brep? CreateExtractedRingGroove(HashSet<BrepFaceId> selected, GrooveSupport lower, GrooveSupport upper,
        Vector3d axis, double proof, ConeSurface3d? taper, CancellationToken cancellationToken)
    {
        var low = lower.Band;
        var high = upper.Band;
        var bottom = low.Surface.CreateIsoCurveAtV(low.Surface.ActiveSurfaceBounds.V.Max);
        var top = high.Surface.CreateIsoCurveAtV(high.Surface.ActiveSurfaceBounds.V.Min)
            .Reparameterize(low.Surface.ActiveSurfaceBounds.U);
        if (bottom.Degree != top.Degree || !bottom.Knots.SequenceEqual(top.Knots) ||
            !bottom.Weights.SequenceEqual(top.Weights))
            return null;

        var rim = lower.Contact.Circle;
        if (taper is null)
        {
            var displacement = axis.Scale(Height(upper.Contact, lower.Contact, axis));
            for (var i = 0; i < bottom.ControlPoints.Length; i++)
                if (top.ControlPoints[i].OffsetFrom(bottom.ControlPoints[i]).Subtract(displacement).Length > proof)
                    return null;
        }
        else if (!MatchTaperedGrooveRulings(taper, bottom, top, proof))
            return null;

        var surface = BSplineSurface.CreateRuledBand(bottom, top).SwapUV();
        if (!surface.LiesOnAnalyticSupport((ISurface3d?)taper ?? new CylinderSurface3d(rim.Frame, rim.Radius)))
            return null;

        var lowerRim = low.Top;
        var upperRim = high.Bottom;
        var start = GetEdge(lowerRim.Edge).StartVertex!.Value;
        var end = GetEdge(upperRim.Edge).StartVertex!.Value;
        var seam = new BrepEdgeId(_edges.Length);
        var seamEdge = new BrepEdge(new LineSegment3d(GetVertex(start).Point, GetVertex(end).Point), new(0, 1), start, end);
        var closure = new BrepFaceId(_faces.Length);
        var trims = CreatePeriodicBandTrims(surface, false, lowerRim, upperRim, seam, seamEdge.Interval);

        // The selected material sides reverse for the extracted solid. The short wall keeps the
        // stock support's side because its angular and axial chart directions continue that wall.
        var outside = selected.OrderBy(face => face.Index).Select(face =>
        {
            var stock = ReadOutwardFaceUse(face);
            return stock with { IsReversed = !stock.IsReversed };
        }).ToList();
        var reverse = ReadOutwardFaceUse(lower.Face).IsReversed;
        outside.Add(new(closure, reverse));
        var patch = new BrepFace(surface, [new(_loops.Length)], reverse);
        var staged = new Brep(_vertices, [.. _edges, seamEdge], [.. _loops, new BrepLoop(trims)], [.. _faces, patch],
            [new(new(0), [.. outside])], [new(true, [new(0)])], Tolerance);
        var keep = Enumerable.Range(0, _faces.Length + 1).Select(index =>
            index == closure.Index || selected.Contains(new(index))).ToArray();
        var boundary = BrepStitcher.KeepFaces(staged, keep, out var edgeMap, out _, keepWires: false);
        var feature = BrepStitcher.AssembleSelectedBoundary(boundary, cancellationToken);
        if (!feature.IsManifoldSolid ||
            !feature.TryBoundEdgeTrimGap(edgeMap[lowerRim.Edge], HeldRimBudget(lowerRim.Edge), out _, cancellationToken) ||
            !feature.TryBoundEdgeTrimGap(edgeMap[upperRim.Edge], HeldRimBudget(upperRim.Edge), out _, cancellationToken) ||
            !feature.TryBoundEdgeTrimGap(edgeMap[seam], proof, out _, cancellationToken) ||
            !feature.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
            !feature.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
            return null;

        return feature;

        double HeldRimBudget(BrepEdgeId edge)
        {
            var zone = GetEdge(edge).Tolerance;
            return zone > 0 ? Math.Min(proof, zone) : proof;
        }
    }
}
