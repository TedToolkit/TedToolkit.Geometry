// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts distinct_planes, choose_contact and contact_distance in SolidCore's plate_contact.rs.

namespace TedToolkit.Geometry;

/// <summary>The receiving plane selected for a plate pair and its geometric outcome.</summary>
/// <param name="Plane">The selected receiving plane when there is an unambiguous joint.</param>
/// <param name="Result">The selected contact or the diagnostic result when no plane is selected.</param>
public sealed record PlatePairSelection(Plane3d? Plane, PlatePairResult Result);

public static partial class PlateContactQueries
{
    /// <summary>Removes duplicate oriented planes while preserving the order of first occurrence.</summary>
    /// <param name="planes">Finite planes with unit normals in face order.</param>
    /// <param name="tolerance">The finite nonnegative offset tolerance in model units.</param>
    /// <returns>The chosen planes. A plane with the opposite normal remains distinct.</returns>
    public static Plane3d[] GetDistinctPlanes(ReadOnlySpan<Plane3d> planes, double tolerance)
    {
        ValidateTolerance(tolerance);
        var output = new List<(Plane3d Plane, double Offset)>();
        foreach (var plane in planes)
        {
            var level = ReadPlaneOffset(plane, nameof(planes));
            if (!output.Any(prior => prior.Plane.Normal.Dot(plane.Normal) > 1 - 1e-9 &&
                                    Math.Abs(prior.Offset - level) <= tolerance))
                output.Add((plane, level));
        }
        return output.Select(entry => entry.Plane).ToArray();
    }

    /// <summary>Chooses the nearest contact only when it leads all other contacts by more than the tolerance.</summary>
    /// <param name="distances">Distances in candidate order. Positive infinity denotes an unavailable distance.</param>
    /// <param name="tolerance">The finite nonnegative separation required between distances.</param>
    /// <returns>The uniquely nearer index, the index of a sole candidate, or null when none can be chosen.</returns>
    public static int? ChooseContact(ReadOnlySpan<double> distances, double tolerance)
    {
        ValidateTolerance(tolerance);
        var first = -1;
        var best = double.PositiveInfinity;
        var next = double.PositiveInfinity;
        for (var i = 0; i < distances.Length; i++)
        {
            var distance = distances[i];
            if (!(distance >= 0))
                throw new ArgumentOutOfRangeException(nameof(distances));
            if (distance < best)
            {
                next = best;
                best = distance;
                first = i;
            }
            else if (distance < next)
            {
                next = distance;
            }
        }
        return distances.Length == 1 ? 0 : first >= 0 && next - best > tolerance ? first : null;
    }
}

public sealed partial class Brep
{
    /// <summary>Finds the distinct outward planar supports of this closed plate, in face order.</summary>
    /// <param name="tolerance">The finite nonnegative offset tolerance.</param>
    /// <param name="cancellationToken">Cancels the face traversal.</param>
    /// <returns>The planes suitable to pass as candidates for a plate joint.</returns>
    /// <exception cref="NotSupportedException">The body has no decidable outward face uses.</exception>
    public Plane3d[] GetPlateContactPlanes(double tolerance, CancellationToken cancellationToken = default)
    {
        List<Plane3d> planes = [];
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (TryReadPlatePlane(i, out var plane))
                planes.Add(plane);
        }

        return PlateContactQueries.GetDistinctPlanes(planes.ToArray(), tolerance);
    }

    /// <summary>Chooses the receiving plane for a pair, optionally preferring the contact nearest a model-space point.</summary>
    /// <param name="receiving">The receiving plate snapshot.</param>
    /// <param name="planes">The candidate receiving planes, in priority order.</param>
    /// <param name="tolerance">The positive finite contact tolerance and distance separation.</param>
    /// <param name="near">The finite optional position used to distinguish several usable contacts.</param>
    /// <param name="cancellationToken">Cancels contact classification and planar comparisons.</param>
    /// <returns>The selected plane, or the diagnostic for a failed or ambiguous selection.</returns>
    public PlatePairSelection SelectPlatePair(Brep receiving, ReadOnlySpan<Plane3d> planes, double tolerance,
        Point3d? near = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(receiving);
        if (planes.IsEmpty)
            throw new ArgumentException("At least one receiving plane is required.", nameof(planes));
        if (near is { IsFinite: false })
            throw new ArgumentException("The query position must be finite.", nameof(near));

        var candidates = new List<PlatePairSelection>();
        PlatePairResult? firstRefusal = null;
        foreach (var plane in planes)
        {
            var result = ReadPlatePair(receiving, plane, tolerance, measureMiss: false, out _, cancellationToken);
            if (result.CanJoin)
                candidates.Add(new(plane, result));
            else
                firstRefusal ??= result;
        }
        if (candidates.Count == 0)
        {
            var refused = firstRefusal!;
            if (refused.Status == PlatePairStatus.NoContact)
                refused = GetPlatePair(receiving, planes[0], tolerance, cancellationToken);
            return new(null, refused);
        }
        if (candidates.Count == 1)
            return candidates[0];
        if (near is { } q)
        {
            var distances = new double[candidates.Count];
            for (var i = 0; i < candidates.Count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                distances[i] = GetPlateContactDistance(candidates[i].Result.Contact!, q, tolerance, cancellationToken);
            }
            if (PlateContactQueries.ChooseContact(distances, tolerance) is { } selected)
                return candidates[selected];
        }
        return new(null, new(PlatePairStatus.SeveralContacts));
    }

    private static double GetPlateContactDistance(PlateTouchContact contact, Point3d point, double tolerance,
        CancellationToken cancellationToken)
    {
        var local = contact.Frame.ToLocal(point);
        var xy = new Point2d(local.X, local.Y);
        var clipped = PlanarProfileBoolean.Combine([contact.Strip], contact.ReceivingRegions.AsSpan(),
            PlanarBooleanOperation.Intersection, Math.Clamp(tolerance, 1e-9, 1), cancellationToken);
        var closest = double.PositiveInfinity;
        foreach (var region in clipped)
        {
            if (region.Outer.Contains(xy) is true && (region.Holes.IsDefaultOrEmpty || region.Holes.All(hole => hole.Contains(xy) is false)))
                return Math.Abs(local.Z);
            closest = Math.Min(closest, DistanceFromLoop(region.Outer));
            foreach (var hole in region.Holes.AsSpan())
                closest = Math.Min(closest, DistanceFromLoop(hole));
        }
        return double.Hypot(closest, local.Z);

        double DistanceFromLoop(PlanarProfileLoop loop)
        {
            var distance = double.PositiveInfinity;
            foreach (var segment in loop.Segments)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var at = Math.Min(xy.DistanceTo(segment.Start), xy.DistanceTo(segment.End));
                switch (segment)
                {
                    case ProfileLine line:
                        var lineDirection = line.End.OffsetFrom(line.Start);
                        var t = Math.Clamp(xy.OffsetFrom(line.Start).Dot(lineDirection) / lineDirection.LengthSquared, 0, 1);
                        at = xy.DistanceTo(line.Start.Along(lineDirection, t));
                        break;
                    case ProfileArc arc:
                        var fromCenter = xy.OffsetFrom(arc.Center);
                        var angle = Math.Atan2(fromCenter.Y, fromCenter.X);
                        var advance = (angle - arc.StartAngleRadians) * Math.Sign(arc.SweepRadians) % Math.Tau;
                        if (advance < 0)
                            advance += Math.Tau;
                        if (advance <= Math.Abs(arc.SweepRadians))
                            at = Math.Abs(fromCenter.Length - arc.Radius);
                        break;
                }
                distance = Math.Min(distance, at);
            }
            return distance;
        }
    }
}
