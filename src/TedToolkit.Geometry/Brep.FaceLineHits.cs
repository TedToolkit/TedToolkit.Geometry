// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/query/face_surface.rs::face_line_hits and query/line_meeting.rs.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

/// <summary>An isolated meeting of a line and a trimmed B-rep face.</summary>
/// <param name="Distance">The signed distance along the unit line direction from the supplied origin.</param>
/// <param name="SurfaceParameters">The coordinates in the managed face chart.</param>
/// <param name="Point">The position on the line at the signed distance.</param>
public readonly record struct BrepFaceLineHit(double Distance, Point2d SurfaceParameters, Point3d Point);

public sealed partial class Brep
{
    /// <summary>Finds the isolated meetings of a whole line with one trimmed face.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="through">The finite point on the line from which distances are measured.</param>
    /// <param name="direction">A finite nonzero direction, normalized before the search.</param>
    /// <returns>The contacts in signed distance order, with one witness per position within the face tolerance.</returns>
    /// <remarks>Contacts on a trim qualify. A line interval lying on the face yields no isolated contact there.
    /// The authored face tolerance, or the body tolerance when it is zero, controls trim membership and merging.</remarks>
    /// <exception cref="ArgumentException">The point or direction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is invalid.</exception>
    /// <exception cref="ArithmeticException">A search bound or required trim cannot be represented.</exception>
    public BrepFaceLineHit[] GetFaceLineHits(BrepFaceId face, Point3d through, Vector3d direction)
    {
        var entity = RequireFaceForQuery(face);
        if (!through.IsFinite)
            throw new ArgumentException("A finite point on the line is required.", nameof(through));
        if (!direction.TryNormalizeDirection(out var unit))
            throw new ArgumentException("A finite nonzero direction is required.", nameof(direction));

        var line = new Line3d(through, unit);
        var tolerance = entity.Tolerance > 0 ? entity.Tolerance : Tolerance;
        var surface = entity.Surface;
        var bounds = surface.GetControlNetBounds();
        var padding = tolerance + 1e-12 * (1 + through.MaximumMagnitude);
        var high = new Point3d(unit.X >= 0 ? bounds.Max.X : bounds.Min.X,
            unit.Y >= 0 ? bounds.Max.Y : bounds.Min.Y, unit.Z >= 0 ? bounds.Max.Z : bounds.Min.Z);
        var low = new Point3d(unit.X >= 0 ? bounds.Min.X : bounds.Max.X,
            unit.Y >= 0 ? bounds.Min.Y : bounds.Max.Y, unit.Z >= 0 ? bounds.Min.Z : bounds.Max.Z);
        var minimum = Math.BitDecrement(line.ClosestParameterTo(low) - padding);
        var maximum = Math.BitIncrement(line.ClosestParameterTo(high) + padding);
        if (!(double.IsFinite(minimum) && double.IsFinite(maximum) && double.IsFinite(maximum - minimum)))
            throw new ArithmeticException("The face bounds exceed the finite line parameter range.");

        var candidates = surface.IntersectCurve(line, tolerance, new(minimum, maximum), surface.ActiveSurfaceBounds);
        if (candidates.Points.IsEmpty)
            return [];
        var region = PrepareRayQueries().ReadRegion(face);
        var hits = new List<BrepFaceLineHit>();
        foreach (var hit in candidates.Points)
            if (region.Contains(hit.SurfaceParameters, tolerance, hit.SurfacePoint))
                hits.Add(new(hit.CurveParameter, hit.SurfaceParameters, line.Evaluate(hit.CurveParameter)));
        hits.Sort(static (first, second) => first.Distance.CompareTo(second.Distance));
        var retained = 0;
        var ordered = CollectionsMarshal.AsSpan(hits);
        foreach (var hit in ordered)
            if (retained == 0 || ordered[retained - 1].Point.OffsetFrom(hit.Point).Length > tolerance)
                ordered[retained++] = hit;
        return ordered[..retained].ToArray();
    }

    /// <summary>Finds the meeting with the smallest absolute distance from a point on a whole line.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="through">The point from which signed distances are measured.</param>
    /// <param name="direction">A finite nonzero direction, normalized before the search.</param>
    /// <param name="tieTolerance">The finite nonnegative distance allowance for a tie.</param>
    /// <returns>The furthest forward contact within the tie allowance of the nearest distance, or null for a miss.</returns>
    /// <remarks>The distance comparison allows for rounding in the computed contact parameters.</remarks>
    /// <inheritdoc cref="GetFaceLineHits" path="/exception"/>
    /// <exception cref="ArgumentOutOfRangeException">The tie tolerance is invalid.</exception>
    public BrepFaceLineHit? FindNearestFaceLineHit(BrepFaceId face, Point3d through, Vector3d direction, double tieTolerance = 0)
    {
        if (!(tieTolerance >= 0 && double.IsFinite(tieTolerance)))
            throw new ArgumentOutOfRangeException(nameof(tieTolerance));
        var hits = GetFaceLineHits(face, through, direction);
        if (hits.Length == 0)
            return null;

        var nearest = hits.Min(static hit => Math.Abs(hit.Distance));
        for (var i = hits.Length - 1; i >= 0; i--)
        {
            var distance = Math.Abs(hits[i].Distance);
            // Compare the gap so an exactly tied root survives rounding at the two distinct stations.
            var rounding = 4 * (Math.BitIncrement(1d) - 1d) * distance;
            if (distance - nearest <= tieTolerance + rounding)
                return hits[i];
        }
        return null;
    }
}
