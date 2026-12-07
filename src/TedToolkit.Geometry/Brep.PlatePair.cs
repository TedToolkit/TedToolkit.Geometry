// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts pair, pair_at and with_swap in SolidCore's plate_contact.rs.

namespace TedToolkit.Geometry;

/// <summary>The outcome of looking for a tab plate against a receiving plane.</summary>
public enum PlatePairStatus
{
    /// <summary>The tab plate ends on the receiving plane within the contact tolerance.</summary>
    Touch,
    /// <summary>The tab plate crosses the receiving plane without going through its far side.</summary>
    Overlap,
    /// <summary>The body boundaries are farther apart than the tolerance.</summary>
    NoContact,
    /// <summary>The bodies meet without a positive-area planar contact on the indicated face.</summary>
    EndNotFlat,
    /// <summary>The tab plate has no unique pair of thickness-defining faces at the contact.</summary>
    NotAPlate,
    /// <summary>The tab plate leans or lies too flat to make the joint.</summary>
    NotSquare,
    /// <summary>The bodies form the joint with their tab and receiving roles reversed.</summary>
    Swapped,
    /// <summary>The tab plate runs through the far side of the receiving plate.</summary>
    PassesThrough,
    /// <summary>Several contacts are available without one unambiguous choice.</summary>
    SeveralContacts,
}

/// <summary>The diagnostic result for one requested plate contact.</summary>
/// <param name="Status">The result of the contact and thickness checks.</param>
/// <param name="Contact">The footprint and cross-section when a contact was found.</param>
/// <param name="BoundaryDistance">The closest boundary distance evidence when there was no planar contact.</param>
/// <param name="TiltRadians">The measured oblique bearing for a leaning tab plate, when applicable.</param>
public sealed record PlatePairResult(PlatePairStatus Status, PlateTouchContact? Contact = null,
    BrepBoundaryDistance? BoundaryDistance = null, double? TiltRadians = null)
{
    /// <summary>Whether a joint can be laid out in the selected plane.</summary>
    public bool CanJoin => Status is PlatePairStatus.Touch or PlatePairStatus.Overlap;
}

public sealed partial class Brep
{
    /// <summary>Diagnoses a tab plate's joint against one outward receiving plane.</summary>
    /// <param name="receiving">The receiving plate snapshot.</param>
    /// <param name="plane">An outward oriented plane of the receiving plate.</param>
    /// <param name="tolerance">The positive finite contact tolerance in model units.</param>
    /// <param name="cancellationToken">Cancels the geometry reads.</param>
    /// <returns>The joint contact or the reason the bodies cannot make a joint there.</returns>
    /// <exception cref="NotSupportedException">The distance or contact could not be decided.</exception>
    public PlatePairResult GetPlatePair(Brep receiving, Plane3d plane, double tolerance,
        CancellationToken cancellationToken = default) =>
        ReadPlatePair(receiving, plane, tolerance, measureMiss: true, out _, cancellationToken);

    /// <summary>Diagnoses a joint and identifies a geometric joint with the two plate roles reversed.</summary>
    /// <param name="receiving">The proposed receiving plate.</param>
    /// <param name="plane">The outward face plane of the proposed receiving plate.</param>
    /// <param name="reversePlane">The outward plane of this body to try for a reversed joint.</param>
    /// <param name="tolerance">The positive finite contact tolerance.</param>
    /// <param name="cancellationToken">Cancels the contact and thickness tests.</param>
    /// <returns>The forward result, or a swapped indication when the reversed joint is viable.</returns>
    public PlatePairResult GetPlatePairWithSwap(Brep receiving, Plane3d plane, Plane3d reversePlane, double tolerance,
        CancellationToken cancellationToken = default)
    {
        var forward = GetPlatePair(receiving, plane, tolerance, cancellationToken);
        if ((forward.Status == PlatePairStatus.NotAPlate ||
             forward.Status == PlatePairStatus.NotSquare && !forward.TiltRadians.HasValue) &&
            receiving.GetPlatePair(this, reversePlane, tolerance, cancellationToken).CanJoin)
            return new(PlatePairStatus.Swapped);
        return forward;
    }

    private PlatePairResult ReadPlatePair(Brep receiving, Plane3d plane, double tolerance, bool measureMiss,
        out Brep retained, CancellationToken cancellationToken)
    {
        retained = this;
        if (!TryGetPlateTouch(receiving, plane, tolerance, out var contact, cancellationToken))
        {
            if (_faces.Length == 0 || receiving._faces.Length == 0)
                return new(PlatePairStatus.NoContact);
            var gap = GetBounds(modelTolerance: tolerance).MinimumDistanceTo(receiving.GetBounds(modelTolerance: tolerance));
            if (gap > tolerance)
                return measureMiss ? ReadMiss(gap) : new(PlatePairStatus.NoContact);

            var overlap = GetPlateOverlap(receiving, plane, tolerance, cancellationToken);
            if (overlap.Kind == PlateOverlapKind.PassesThrough)
                return new(PlatePairStatus.PassesThrough);
            if (overlap is not { Kind: PlateOverlapKind.Trimmed, TabPlate: { } trimmed, Contact: { } touchInterface })
                return measureMiss ? ReadMiss(gap) : new(PlatePairStatus.NoContact);
            retained = trimmed;
            contact = touchInterface;
        }

        if (contact.Thickness.Faces is { } faces)
        {
            var rise = double.NegativeInfinity;
            foreach (var vertex in _vertices)
            {
                cancellationToken.ThrowIfCancellationRequested();
                rise = Math.Max(rise, vertex.Point.GetSignedProjection(contact.Frame.Origin, contact.Frame.ZAxis));
            }
            if (faces.Thickness >= rise - tolerance)
                return new(PlatePairStatus.NotSquare, contact);
            return new(ReferenceEquals(retained, this) ? PlatePairStatus.Touch : PlatePairStatus.Overlap, contact);
        }

        if (contact.Thickness.Status == PlateThicknessStatus.NoPair)
            for (var i = 0; i < _faces.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (TryReadPlatePlane(i, out var side) &&
                    PlateContactQueries.GetBearing(plane.Normal, side.Normal) is { Bearing: PlateFaceBearing.Oblique } bearing)
                    return new(PlatePairStatus.NotSquare, contact, TiltRadians: bearing.AngleRadians);
            }
        return new(PlatePairStatus.NotAPlate, contact);

        PlatePairResult ReadMiss(double gap)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var distance = GetBoundaryDistance(receiving, tolerance);
            if (distance.LowerBound > tolerance || gap > tolerance)
                return new(PlatePairStatus.NoContact, BoundaryDistance: distance);
            if (distance.UpperBound <= tolerance)
                return new(PlatePairStatus.EndNotFlat, BoundaryDistance: distance);
            throw new NotSupportedException("The plates' distance relative to the contact tolerance could not be decided.");
        }
    }
}
