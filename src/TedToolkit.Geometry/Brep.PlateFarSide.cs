// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts slot_thickness_under in SolidCore's plate_contact.rs.

namespace TedToolkit.Geometry;

/// <summary>Classifies the opposite face of a receiving plate under a proposed slot.</summary>
public enum PlateFarSideKind
{
    /// <summary>No opposite face lies under the slot.</summary>
    Missing,
    /// <summary>A planar opposite face contains the complete slot.</summary>
    Flat,
    /// <summary>A face boundary or pocket crosses the slot.</summary>
    Uneven,
    /// <summary>The profiles could not be compared.</summary>
    Undecided,
}

/// <summary>The far-side result and the thickness measured under a slot with a flat opposite face.</summary>
/// <param name="Kind">The opposite-face classification.</param>
/// <param name="Thickness">The depth below the receiving plane for a flat face, or null.</param>
public readonly record struct PlateFarSideResult(PlateFarSideKind Kind, double? Thickness = null);

public sealed partial class Brep
{
    /// <summary>Reads the receiving plate's nearest outward opposite face under the slot outline.</summary>
    /// <param name="plane">The outward oriented plane above the proposed slot.</param>
    /// <param name="outline">The slot boundary in the receiving contact frame.</param>
    /// <param name="tolerance">The finite positive profile placement tolerance.</param>
    /// <param name="cancellationToken">Cancels face and profile traversal.</param>
    /// <returns>The thickness at a flat far side or the missing, uneven, or undecidable state.</returns>
    /// <exception cref="ArgumentNullException">The outline is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The plane or tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">A face's outward orientation or profile geometry cannot be read.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public PlateFarSideResult GetSlotFarSide(Plane3d plane, PlanarProfileLoop outline, double tolerance,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(outline);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        var frame = PlateContactQueries.CreateContactFrame(plane);
        if (!IsManifoldSolid || !outline.IsClosed(tolerance))
            return new(PlateFarSideKind.Undecided);

        var slotBox = ReadPlateProfileBox(outline);
        foreach (var (index, top, _) in ReadPlateFarFaces(plane, frame, tolerance, cancellationToken).OrderByDescending(face => face.Top))
        {
            var regions = ReadPlanarSheetProfiles(frame, tolerance, new HashSet<int> { index }, cancellationToken).Regions;
            foreach (var region in regions)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (AreApart(region.Outer))
                    continue;
                var placement = outline.GetPlacement(region.Outer, tolerance);
                if (!placement.HasValue)
                    return new(PlateFarSideKind.Undecided);
                if (placement == PlanarLoopPlacement.Outside)
                    continue;
                if (placement != PlanarLoopPlacement.Inside)
                    return new(PlateFarSideKind.Uneven);

                var inHole = false;
                foreach (var hole in region.Holes.AsSpan())
                {
                    if (AreApart(hole))
                        continue;
                    var againstHole = outline.GetPlacement(hole, tolerance);
                    if (!againstHole.HasValue)
                        return new(PlateFarSideKind.Undecided);
                    if (againstHole == PlanarLoopPlacement.Inside)
                    {
                        inHole = true;
                        break;
                    }
                    if (againstHole != PlanarLoopPlacement.Outside)
                        return new(PlateFarSideKind.Uneven);
                    var holds = outline.Contains(hole.Segments[0].Start);
                    if (!holds.HasValue)
                        return new(PlateFarSideKind.Undecided);
                    if (holds.Value)
                        return new(PlateFarSideKind.Uneven);
                }
                if (!inHole)
                    return new(PlateFarSideKind.Flat, -top);
            }
        }
        return new(PlateFarSideKind.Missing);

        bool AreApart(PlanarProfileLoop loop)
        {
            if (slotBox is not { } a || ReadPlateProfileBox(loop) is not { } b)
                return false;
            return a.Max.X + tolerance < b.Min.X || b.Max.X + tolerance < a.Min.X ||
                a.Max.Y + tolerance < b.Min.Y || b.Max.Y + tolerance < a.Min.Y;
        }
    }

    private List<(int Index, double Top, double Bottom)> ReadPlateFarFaces(Plane3d plane, Frame3d frame, double tolerance,
        CancellationToken cancellationToken)
    {
        var faces = new List<(int Index, double Top, double Bottom)>();
        var normal = frame.ZAxis;
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!TryReadPlatePlane(i, out var candidate) ||
                PlateContactQueries.GetBearing(plane.Normal, candidate.Normal).Bearing != PlateFaceBearing.Opposite)
                continue;
            var top = double.NegativeInfinity;
            var bottom = double.PositiveInfinity;
            foreach (var point in _faces[i].Surface.ControlPoints)
            {
                var height = normal.Dot(point.OffsetFrom(frame.Origin));
                top = Math.Max(top, height);
                bottom = Math.Min(bottom, height);
            }
            if (double.IsFinite(top) && double.IsFinite(bottom) && top < -tolerance)
                faces.Add((i, top, bottom));
        }
        return faces;
    }

    private static Bounds2d? ReadPlateProfileBox(PlanarProfileLoop loop)
    {
        if (!PlateContactQueries.TryGetProfileExtent(loop, new(1, 0), out var u) ||
            !PlateContactQueries.TryGetProfileExtent(loop, new(0, 1), out var v))
            return null;
        return new Bounds2d(u, v);
    }
}
