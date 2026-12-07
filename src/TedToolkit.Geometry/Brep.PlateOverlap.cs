// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the section and pass-through rules in SolidCore's plate_contact.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Describes whether a tab plate overlaps and can be trimmed to a receiving plate.</summary>
public enum PlateOverlapKind
{
    /// <summary>No section of the tab plate shares positive area with the receiving face.</summary>
    NoOverlap,
    /// <summary>The tab plate extends through a far face of the receiving plate.</summary>
    PassesThrough,
    /// <summary>The positive side of the split can be used as the trimmed tab plate.</summary>
    Trimmed,
}

/// <summary>The result of reading an overlapping plate joint at the receiving plane.</summary>
/// <param name="Kind">The overlap classification.</param>
/// <param name="TabPlate">The closed retained positive side when the overlap is admissible.</param>
/// <param name="Contact">The planar interface of the retained tab plate on the receiving face.</param>
public sealed record PlateOverlapResult(PlateOverlapKind Kind, Brep? TabPlate = null, PlateTouchContact? Contact = null);

public sealed partial class Brep
{
    /// <summary>Reads a transverse plate overlap and trims the tab plate to the receiving plane.</summary>
    /// <param name="receiving">The receiving plate solid.</param>
    /// <param name="plane">The outward receiving plane at which the tab plate would be trimmed.</param>
    /// <param name="tolerance">The finite positive contact tolerance.</param>
    /// <param name="cancellationToken">Cancels the sections and overlap comparisons.</param>
    /// <returns>The retained tab plate when admissible, a pass-through refusal, or no overlap.</returns>
    /// <remarks>An admissible overlap has a closed section with positive area shared by the receiving face.
    /// A positive-area section just past a receiving far face disqualifies the overlap. The input solids are immutable.</remarks>
    /// <exception cref="ArgumentNullException">The receiving solid is null.</exception>
    /// <exception cref="ArgumentException">The plane, tolerance or projected section is invalid.</exception>
    /// <exception cref="NotSupportedException">The geometry or section could not be resolved.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public PlateOverlapResult GetPlateOverlap(Brep receiving, Plane3d plane, double tolerance,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(receiving);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        var frame = PlateContactQueries.CreateContactFrame(plane);
        if (!IsManifoldSolid || !receiving.IsManifoldSolid ||
            !TrySplitPlateAt(frame, tolerance, cancellationToken, out var retained) ||
            !retained.TryGetPlateTouch(receiving, plane, tolerance, out var contact, cancellationToken))
            return new(PlateOverlapKind.NoOverlap);

        foreach (var (index, _, bottom) in receiving.ReadPlateFarFaces(plane, frame, tolerance, cancellationToken))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var offset = bottom - tolerance;
            var beyond = frame.Translate(frame.ZAxis.Scale(offset));
            if (!beyond.Origin.IsFinite)
                throw new ArithmeticException("The far-side section plane exceeds double precision.");
            if (!TrySplitPlateAt(beyond, tolerance, cancellationToken, out var past))
                continue;

            var facesOnCut = new HashSet<int>();
            for (var i = 0; i < past._faces.Length; i++)
                if (past.TryReadPlatePlane(i, out var face) &&
                    PlateContactQueries.GetBearing(face.Normal, frame.ZAxis).Bearing == PlateFaceBearing.Opposite &&
                    past.PlateFaceWithinLevel(i, beyond, tolerance))
                    facesOnCut.Add(i);
            var pastRegions = past.ReadPlanarSheetProfiles(beyond, tolerance, facesOnCut, cancellationToken).Regions;
            if (pastRegions.IsEmpty)
                continue;
            var farRegions = receiving.ReadPlanarSheetProfiles(frame, tolerance, new HashSet<int> { index }, cancellationToken).Regions;
            var overlap = PlanarProfileBoolean.Combine(pastRegions.AsSpan(), farRegions.AsSpan(), PlanarBooleanOperation.Intersection,
                Math.Clamp(tolerance, 1e-9, 1d), cancellationToken);
            var area = MidJointGeometry3d.GetRegionsArea(overlap.AsSpan());
            if (area.Value > area.ErrorBound)
                return new(PlateOverlapKind.PassesThrough);
        }
        return new(PlateOverlapKind.Trimmed, retained, contact);
    }

    private bool TrySplitPlateAt(Frame3d frame, double tolerance, CancellationToken cancellationToken,
        [NotNullWhen(true)] out Brep? positive)
    {
        positive = null;
        var domain = Bounds2d.Empty;
        var low = double.PositiveInfinity;
        var high = double.NegativeInfinity;
        foreach (var corner in GetBounds(modelTolerance: tolerance).GetCorners())
        {
            var projected = frame.ToLocal(corner);
            if (!projected.IsFinite)
                throw new ArithmeticException("The plate section bounds exceed double precision.");
            var uv = new Point2d(projected.X, projected.Y);
            domain = domain.IsInitial ? new(uv) : domain.Include(uv);
            low = Math.Min(low, projected.Z);
            high = Math.Max(high, projected.Z);
        }
        if (!(low < 0 && high > 0))
            return false;
        var margin = Math.Max(tolerance, 32 * (double.BitIncrement(1d) - 1) * domain.MaximumMagnitude);
        var plane = new PlanarSurface3d(frame.Origin, frame.XAxis, frame.YAxis);
        var halves = SplitBody(plane, domain.Expand(margin), cancellationToken) ??
            throw new NotSupportedException("The plate section could not be classified into closed material parts.");
        if (ReferenceEquals(halves.Positive, this))
            return false;
        positive = halves.Positive;
        return true;
    }
}
