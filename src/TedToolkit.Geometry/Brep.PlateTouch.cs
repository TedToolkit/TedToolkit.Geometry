// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the planar footprint and touching branch in SolidCore's plate_contact.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>The positive-area contact of a tab plate with the outward face of a receiving plate.</summary>
/// <param name="Frame">The receiving plane's frame in model space.</param>
/// <param name="Strip">The selected tab plate footprint, in that frame.</param>
/// <param name="ReceivingRegions">The receiving plane's outward face profiles, including holes.</param>
/// <param name="SignedOffset">The tab footprint's face level relative to the receiving plane.</param>
/// <param name="Thickness">The inferred plate thickness or the reason no unique thickness was found.</param>
public sealed record PlateTouchContact(Frame3d Frame, PlanarProfileRegion Strip,
    ImmutableArray<PlanarProfileRegion> ReceivingRegions, double SignedOffset, PlateThicknessResult Thickness);

public sealed partial class Brep
{
    /// <summary>Finds a planar, positive-area touch against a face of a receiving body.</summary>
    /// <param name="receiving">The receiving solid.</param>
    /// <param name="plane">The outward oriented plane of the receiving face.</param>
    /// <param name="tolerance">The positive finite distance tolerance for reading the common plane.</param>
    /// <param name="contact">The first touching footprint and its plate classification on success.</param>
    /// <param name="cancellationToken">Cancels face and profile traversal.</param>
    /// <returns>True when oppositely oriented planar faces share a positive area within the tolerance.</returns>
    /// <remarks>The strip carries the complete selected tab footprint in the receiving frame. The receiving
    /// regions retain their holes for subsequent slot checks. Transverse volume intersections use a different branch.</remarks>
    /// <exception cref="ArgumentNullException">The receiving body is null.</exception>
    /// <exception cref="ArgumentException">The plane, tolerance or profile dimensions are invalid.</exception>
    /// <exception cref="NotSupportedException">An outward face, profile or overlap could not be determined.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryGetPlateTouch(Brep receiving, Plane3d plane, double tolerance,
        [NotNullWhen(true)] out PlateTouchContact? contact, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(receiving);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var frame = PlateContactQueries.CreateContactFrame(plane);
        cancellationToken.ThrowIfCancellationRequested();
        contact = null;
        if (!IsManifoldSolid || !receiving.IsManifoldSolid)
            return false;

        var receivingFaces = new HashSet<int>();
        for (var i = 0; i < receiving._faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (receiving.TryReadPlatePlane(i, out var face) &&
                PlateContactQueries.GetBearing(face.Normal, plane.Normal).Bearing == PlateFaceBearing.Same &&
                receiving.PlateFaceWithinLevel(i, frame, tolerance))
                receivingFaces.Add(i);
        }
        if (receivingFaces.Count == 0)
            return false;
        var slotRegions = receiving.ReadPlanarSheetProfiles(frame, tolerance, receivingFaces, cancellationToken).Regions;

        var candidates = new List<Plane3d>();
        var footprints = new List<(int Face, double Offset)>();
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!TryReadPlatePlane(i, out var face))
                continue;
            candidates.Add(face);
            if (PlateContactQueries.GetTouchOffset(face, plane, tolerance) is { } offset && PlateFaceWithinLevel(i, frame, tolerance))
                footprints.Add((i, offset));
        }
        var planes = candidates.ToArray();
        foreach (var (face, offset) in footprints)
        {
            foreach (var footprint in ReadPlanarSheetProfiles(frame, tolerance, new HashSet<int> { face }, cancellationToken).Regions)
            {
                var overlap = PlanarProfileBoolean.Combine([footprint], slotRegions.AsSpan(), PlanarBooleanOperation.Intersection,
                    Math.Clamp(tolerance, 1e-9, 1d), cancellationToken);
                var area = MidJointGeometry3d.GetRegionsArea(overlap.AsSpan());
                if (!(area.Value > area.ErrorBound))
                    continue;
                var thickness = PlateContactQueries.GetPlateFaces(planes, frame, footprint, tolerance);
                contact = new(frame, footprint, slotRegions, offset, thickness);
                return true;
            }
        }
        return false;
    }

    private bool TryReadPlatePlane(int faceIndex, out Plane3d plane)
    {
        plane = default;
        var entity = _faces[faceIndex];
        var support = entity.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(entity.Surface, relativeTolerance: 0);
        if (support is null)
            return false;
        var outward = ReadOutwardFaceUse(new(faceIndex)).IsReversed ? support.Normal.Scale(-1) : support.Normal;
        plane = new(support.Origin, outward);
        return true;
    }

    private bool PlateFaceWithinLevel(int faceIndex, Frame3d frame, double tolerance)
    {
        var normal = frame.ZAxis;
        foreach (var point in _faces[faceIndex].Surface.ControlPoints)
            if (!(Math.Abs(normal.Dot(point.OffsetFrom(frame.Origin))) <= tolerance))
                return false;
        return true;
    }
}
