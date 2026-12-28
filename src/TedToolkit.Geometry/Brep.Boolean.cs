// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the manifold operation entry points in boolean/api_brep.rs and boolean/merge/p4.rs.

namespace TedToolkit.Geometry;

/// <summary>Selects how the material regions of two bodies are combined.</summary>
public enum BrepBooleanOperation
{
    /// <summary>Retains material from either operand.</summary>
    Union,
    /// <summary>Retains material shared by both operands.</summary>
    Intersection,
    /// <summary>Retains material of the first operand outside the second.</summary>
    Difference,
}

public sealed partial class Brep
{
    /// <summary>Applies a material Boolean operation using two closed manifold snapshots.</summary>
    /// <param name="first">The first body, or an empty body.</param>
    /// <param name="second">The second body, or an empty body.</param>
    /// <param name="operation">The material operation.</param>
    /// <param name="tolerance">An optional finite positive intersection tolerance in model units.
    /// By default the operation uses the larger prepared body tolerance.</param>
    /// <param name="cancellationToken">Cancels the intersection, classification, and assembly stages.</param>
    /// <returns>The result with closed material boundaries, or a single exterior region when no material remains.</returns>
    /// <remarks>Supports separate and transverse boundaries, mixed contacts on affine polygonal faces,
    /// coincident spline bodies with matching charts, complete opposed caps with matching spline rims, and
    /// complete coaxial bands with matching walls or aligned cylinder and frustum seams. A symmetric axial flute can share a cylinder wall
    /// throughout a controlled twist. Partially overlapping
    /// cylindrical sectors can share a wall when the imprints and retained edge guides have certified
    /// chart correspondences. A cylindrical seam aligned with or extending past a box panel can retain touching material regions.</remarks>
    /// <exception cref="ArgumentNullException">An operand is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The operation or tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">An operand, surface intersection, or boundary correspondence is unsupported.</exception>
    /// <exception cref="InvalidOperationException">The result's classification or topology could not be established.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static Brep Boolean(Brep first, Brep second, BrepBooleanOperation operation, double? tolerance = null,
        CancellationToken cancellationToken = default) => BooleanCore(first, second, operation, tolerance, cancellationToken);

    private static Brep BooleanCore(Brep first, Brep second, BrepBooleanOperation operation, double? tolerance,
        CancellationToken cancellationToken, ShellLineage? lineage = null, BrepBooleanTrace? provenance = null)
    {
        Brep result;
        try
        {
            result = MergeBooleanOperands(first, second, operation, tolerance, cancellationToken, lineage, provenance);
        }
        catch (BoxFirstTangentBoundaryException) when (operation == BrepBooleanOperation.Union && lineage is null && provenance is null)
        {
            // This proved contact is independent of operand order. The retry keeps
            // the cylinder guides first and requires a fully checked outward result.
            Brep? retry = null;
            try
            {
                retry = MergeBooleanOperands(second, first, operation, tolerance, cancellationToken, lineage, provenance);
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
            {
                // Preserve the original refusal when the alternate assembly fails.
            }
            if (retry is null || retry.GetMaterialCensus() != (1, 0) || !CertifiesPositiveTangentBoundary(retry, cancellationToken))
                throw;
            result = retry;
        }
        result.EnsureBooleanSolidResult(cancellationToken);
        return result;
    }

    private sealed class BoxFirstTangentBoundaryException() :
        InvalidOperationException("The proved tangent perimeter did not produce a valid outward solid.");

    private static Brep MergeBooleanOperands(Brep first, Brep second, BrepBooleanOperation operation, double? tolerance,
        CancellationToken cancellationToken, ShellLineage? lineage, BrepBooleanTrace? provenance)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        if (operation is not (BrepBooleanOperation.Union or BrepBooleanOperation.Intersection or BrepBooleanOperation.Difference))
            throw new ArgumentOutOfRangeException(nameof(operation));
        if (tolerance is double value && (!(value > 0) || !double.IsFinite(value)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();

        var firstEmpty = first.HasNoTopology();
        var secondEmpty = second.HasNoTopology();
        if ((!firstEmpty && !first.IsManifoldSolid) || (!secondEmpty && !second.IsManifoldSolid))
            throw new NotSupportedException("A Boolean operation requires a closed manifold or empty body for each operand.");
        var zone = tolerance ?? Math.Max(first.Tolerance, second.Tolerance);
        if (firstEmpty || secondEmpty)
            return operation switch
            {
                BrepBooleanOperation.Union => firstEmpty ? second : first,
                BrepBooleanOperation.Difference => first,
                _ => CreateEmptyBody(zone),
            };
        if (ReferenceEquals(first, second))
            return operation == BrepBooleanOperation.Difference ? CreateEmptyBody(zone) : first;

        (first, second) = MatchBooleanOperandTolerances(first, second, cancellationToken);
        zone = tolerance ?? Math.Max(first.Tolerance, second.Tolerance);
        if (zone == 0)
            zone = DefaultTolerance;
        if (operation == BrepBooleanOperation.Difference && lineage is null && provenance is null &&
            first.TrySubtractCylindricalFlute(second, zone, cancellationToken) is { } fluted)
            return fluted;
        var stripBand = tolerance ?? first.Tolerance + second.Tolerance;
        if (operation is BrepBooleanOperation.Intersection or BrepBooleanOperation.Difference && lineage is null &&
            IsShallowPlanarStripContact(first, second, stripBand, cancellationToken,
                requireConvexOperands: operation == BrepBooleanOperation.Difference))
        {
            // Pinned point classification refuses an unresolved contact station before a Boolean can publish material.
            var prepareZones = !tolerance.HasValue && HasUnzonedPlanarStripEntities(first) && HasUnzonedPlanarStripEntities(second);
            ValidatePlanarStripEndpoints(prepareZones ? first.WithPlanarStripEntityZones() : first,
                prepareZones ? second.WithPlanarStripEntityZones() : second, cancellationToken);
            return operation == BrepBooleanOperation.Intersection ? CreateEmptyBody(zone) : ReadRetainedOperand(first);
        }
        if (operation == BrepBooleanOperation.Union && lineage is null && provenance is null &&
            TryUnionSeparatedShells(first, second, zone, cancellationToken) is { } separated)
            return separated;
        if (operation == BrepBooleanOperation.Union && lineage is null && provenance is null &&
            TryUnionNestedCircularCapContact(first, second, zone, cancellationToken) is { } nestedContact)
            return nestedContact;
        if (operation is BrepBooleanOperation.Intersection or BrepBooleanOperation.Union && lineage is null && provenance is null &&
            TryCombineOpposedCircularCaps(first, second, operation, zone, cancellationToken) is { } capContact)
            return capContact;
        if (operation == BrepBooleanOperation.Union && lineage is null &&
            (TryUnionTangentCylinderPlane(first, second, zone, cancellationToken, provenance) ??
                TryUnionLongTangentCylinderPlane(first, second, zone, cancellationToken, provenance)) is { } tangentContact)
            return tangentContact;
        if (TryCombineCompletePlanarContacts(first, second, operation, zone, cancellationToken, lineage,
                provenance: provenance) is { } contactResult)
            return ReadRetainedOperand(contactResult);
        if (TryCombineSplineBoundaryContacts(first, second, operation, zone, cancellationToken, provenance) is { } splineContact)
            return ReadRetainedOperand(splineContact);
        if (TryCombineCoincidentAxialBands(first, second, operation, zone, cancellationToken, lineage) is { } axial)
            return ReadRetainedOperand(axial);
        if (operation == BrepBooleanOperation.Union && lineage is null && provenance is null &&
            TryUnionShortRibFrustum(first, second, zone, cancellationToken) is { } ribbedFrustum)
            return ribbedFrustum;
        if (operation == BrepBooleanOperation.Union && lineage is null && provenance is null &&
            TryStageRevolvedWedgeStock(first, second, zone, cancellationToken) is { } revolvedWedge)
            return revolvedWedge;
        if (operation == BrepBooleanOperation.Union && lineage is null && provenance is null)
        {
            if (!tolerance.HasValue && HasUnzonedPlanarStripEntities(first) && HasUnzonedPlanarStripEntities(second) &&
                IsShallowPlanarStripContact(first, second, stripBand, cancellationToken, requireConvexOperands: true,
                    maximumDepth: zone))
            {
                first = first.WithPlanarStripEntityZones();
                second = second.WithPlanarStripEntityZones();
            }
            if (TryUnionCollapsedPlanarStrip(first, second, stripBand, cancellationToken) is { } collapsed)
                return collapsed;
        }
        ProtoBodyFaceIntersections? intersections = null;
        if (operation == BrepBooleanOperation.Union && lineage is null &&
            ProtoTopologyManager.CanTryRoundedSlabContact(first, second))
        {
            try
            {
                intersections = ProtoTopologyManager.IntersectBodyFaces(first, second, zone, cancellationToken,
                    applyBooleanStripRules: true, tryRoundedSlabContact: true,
                    tryPositiveTangentCylinderBox: operation == BrepBooleanOperation.Union);
                if (intersections.Topology.HasRoundedSlabContact)
                {
                    var paired = intersections;
                    intersections = null;
                    var trialTrace = provenance is null ? null : new BrepBooleanTrace();
                    if (TryCombineMixedPlanarContacts(paired, operation, zone, cancellationToken, provenance: trialTrace) is { } joined &&
                        joined.IsManifoldSolid && joined.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                    {
                        if (trialTrace is null)
                            return joined;
                        if (provenance is { } target &&
                            trialTrace is { Imprints: { } imprints, Boundary: { } boundary, PlanarCleanup: { Joins.Count: 0 } cleanup,
                                CopyMatedBoundaryValues: true } && imprints.First.Edits is not null && imprints.Second.Edits is not null)
                        {
                            // Only the verified result publishes the edits used to propagate application values.
                            target.Imprints = imprints;
                            target.Boundary = boundary;
                            target.PlanarCleanup = cleanup;
                            target.CopyMatedBoundaryValues = true;
                            return joined;
                        }
                    }
                }
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
            {
                // A failed local pairing leaves the operands available for the ordinary intersection.
            }
        }
        intersections ??= ProtoTopologyManager.IntersectBodyFaces(first, second, zone, cancellationToken, applyBooleanStripRules: true,
            tryPositiveTangentCylinderBox: operation == BrepBooleanOperation.Union);
        if (operation == BrepBooleanOperation.Difference && lineage is null &&
            intersections.Edges.Length is > 0 and <= 12 && intersections.CoincidentFaces.IsEmpty &&
            intersections.IsolatedVertices.IsEmpty && first._faces.Length == 3 && second._faces.Length == 3 &&
            first.ReadCappedConic(zone, cancellationToken) is { } stock && second.ReadCappedConic(zone, cancellationToken) is { } drill)
            intersections.Topology.PrepareCrossBoreSections(intersections, stock.Wall, drill.Wall, zone, cancellationToken);
        try
        {
            if (!intersections.CoincidentFaces.IsEmpty &&
                TryCombineMixedPlanarContacts(intersections, operation, zone, cancellationToken, lineage, provenance) is { } planar)
                return planar;
        }
        catch (Exception error) when (operation == BrepBooleanOperation.Union && lineage is null && provenance is null &&
            ProtoTopologyManager.CanTryOutsideTangentCylinderBox(first, second) &&
            (error is InvalidOperationException { Message: "The UV section endpoints do not identify the requested face vertices." } ||
             error is NotSupportedException { Message: "The section endpoint has no matching boundary sector." }))
        {
            // Preserve the established Union result when it succeeds. A failed insertion
            // can be retried on the original operands with the bounded signed transaction.
            try
            {
                var trial = ProtoTopologyManager.IntersectBodyFaces(first, second, zone, cancellationToken,
                    applyBooleanStripRules: true, tryOutsideTangentCylinderBox: true);
                if (trial.HasOutsideTangentCylinderBox && !trial.CoincidentFaces.IsEmpty &&
                    TryCombineMixedPlanarContacts(trial, operation, zone, cancellationToken) is { } joined &&
                    (joined.Faces.Length, joined.Edges.Length, joined.Vertices.Length) == (7, 15, 10) &&
                    joined.IsManifoldSolid && joined.GetMaterialCensus() == (1, 0) &&
                    joined.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid &&
                    joined.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                    return joined;
            }
            catch (Exception retryError) when (retryError is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
            {
                // The bounded trial is unpublished. Keep the original refusal.
            }
            throw;
        }
        try
        {
            var classified = ClassifyBooleanFaces(intersections, zone, cancellationToken,
                trackProvenance: provenance is not null || lineage?.TrackTransverseImprints == true,
                planarStripBand: operation == BrepBooleanOperation.Union ? stripBand : null);
            if (operation == BrepBooleanOperation.Difference && !intersections.Edges.IsEmpty)
            {
                var selected = classified.SelectBoundary(operation);
                // A contact imprint can divide the retained boundary without cutting any material.
                if (selected.Second.IsEmpty && selected.First.Length == classified.First.MaterialSides.Count(side => side.HasValue))
                    return ReadRetainedOperand(first);
            }
            if (provenance is not null)
                provenance.Imprints = (classified.First.Imprint, classified.Second.Imprint);
            return AssembleBooleanBoundary(classified, operation, zone, cancellationToken, lineage, provenance);
        }
        catch (Exception error) when (operation == BrepBooleanOperation.Difference && lineage is null && provenance is null &&
            error is InvalidOperationException or NotSupportedException &&
            first._faces is [{ SurfaceLabel: ConeFaceLabel }, ..] && second._faces is [{ SurfaceLabel: CylinderFaceLabel }, ..])
        {
            // A transverse circle near an end can lose its UV sector or material side.
            // Retry only if the original, complete supports certify the whole cut.
            cancellationToken.ThrowIfCancellationRequested();
            if (first.TrySubtractAxialBore(second, zone, cancellationToken) is not { } bored)
                throw;
            return bored;
        }

        Brep ReadRetainedOperand(Brep result)
        {
            if (provenance is not null)
                provenance.RetainedOperand = ReferenceEquals(result, first) ? 0 : ReferenceEquals(result, second) ? 1 : -1;
            return result;
        }
    }

    private bool HasNoTopology() => _faces.Length == 0 && _vertices.Length == 0 && _edges.Length == 0 &&
        _loops.Length == 0 && _shells.Length == 0;

    private static Brep CreateEmptyBody(double tolerance) => new([], [], [], [], [], [new(true, [])], tolerance);
}
