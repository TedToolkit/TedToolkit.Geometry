// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-kernel/src/query/api_queries.rs::face_point_clear_of_edges.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Projects a pick onto a trimmed face and moves it inward if it lies too close to a physical boundary.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="near">The position to project in model space.</param>
    /// <param name="reach">The desired distance from the face's non-seam edges, in model units.</param>
    /// <param name="point">The selected point on the trimmed face, or the default value on failure.</param>
    /// <returns>Whether a point with the required clearance could be found.</returns>
    /// <remarks>The margin is capped at half the best clearance found by projections and interior scans.
    /// The search aims for the closest such point along a smooth edge or at a square corner. Other
    /// corners can return a point farther inside the face. Shared seams impose no margin.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is invalid or the reach is not positive and finite.</exception>
    /// <exception cref="ArgumentException">The position is not finite.</exception>
    /// <exception cref="ArithmeticException">The face, a trim or a projection cannot be resolved.</exception>
    public bool TryGetFacePointClearOfEdges(BrepFaceId face, Point3d near, double reach, out Point3d point)
    {
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(reach);
        if (!double.IsFinite(reach))
            throw new ArgumentOutOfRangeException(nameof(reach));
        if (!double.IsFinite(near.X) || !double.IsFinite(near.Y) || !double.IsFinite(near.Z))
            throw new ArgumentException("The reference point must be finite.", nameof(near));

        point = default;
        var wall = RequireFaceForQuery(face);
        var edges = GetFaceEdgeIds(face).Distinct().Where(edge => !IsFaceOnBothSidesOfEdge(face, edge)).ToArray();
        if (ClosestPointOnFace(face, near) is not { Point: var start } || !Measure(start, out var initial, out _))
            return false;
        if (initial >= reach)
        {
            point = start;
            return true;
        }

        // topology/face/p2.rs::interior_line_samples. The .5 station of every
        // interior span participates, including the far side of a hole.
        var samples = new List<(Point3d Site, double Distance)>();
        var room = initial;
        var surface = wall.Surface;
        var chart = surface.ActiveSurfaceBounds;
        var region = new FaceUvRegion(this, wall);
        for (var direction = 0; direction < 2; direction++)
        {
            var fixedU = direction == 1;
            var range = fixedU ? chart.U : chart.V;
            for (var i = 0; i < 20; i++)
            {
                var coordinate = range.Evaluate(i / 21d);
                foreach (var uv in region.InteriorIsocurveSamples(fixedU, coordinate, .5, chart))
                {
                    var site = surface.Evaluate(uv.X, uv.Y);
                    if (!Measure(site, out var gap, out _))
                        continue;
                    room = Math.Max(room, gap);
                    samples.Add((site, gap));
                }
            }
        }
        if (!(room > 0))
            return false;
        var margin = Math.Min(reach, .5 * room);
        if (initial >= margin)
        {
            point = start;
            return true;
        }

        var best = double.PositiveInfinity;
        Point3d? seed = null;
        foreach (var (site, gap) in samples)
        {
            if (gap < margin)
                continue;
            var distance = site.OffsetFrom(start).Length;
            // A strict comparison preserves the first classified interval on a tie.
            if (distance < best)
                (seed, best) = (site, distance);
        }
        var rough = margin / 8;
        if (seed is not { } inside || !Narrow(start, inside, rough, out var clear) || !Measure(clear, out _, out var foot))
            return false;

        // The first landing supplies the inward normal of the nearest edge.
        // Step across that edge from the pick, then check for a second wall.
        if (ClosestPointOnFace(face, start.Along(clear.OffsetFrom(foot), 2)) is not { Point: var across } ||
            !Measure(across, out var gapAcross, out _))
            return false;
        if (gapAcross >= margin)
            return Narrow(start, across, 0, out point);

        if (!Narrow(across, clear, rough, out var beside) || !Measure(beside, out _, out var nextFoot))
            return false;
        // At a square corner each normal contributes only the missing margin.
        if (Inward(clear, foot) is { } first && Inward(beside, nextFoot) is { } second)
        {
            if (ClosestPointOnFace(face, start.Along(first.Add(second), 1)) is not { Point: var corner } ||
                !Measure(corner, out var gapCorner, out _))
                return false;
            if (gapCorner >= margin)
                return Narrow(start, corner, 0, out point);
        }
        return Narrow(start, clear, 0, out point);

        Vector3d? Inward(Point3d site, Point3d rim) =>
            site.OffsetFrom(rim).TryNormalizeDirection(out var unit)
                ? unit.Scale(2 * Math.Max(0, margin - start.GetSignedProjection(rim, unit)))
                : null;

        bool Measure(Point3d site, out double distance, out Point3d closest)
        {
            distance = double.PositiveInfinity;
            closest = site;
            foreach (var edge in edges)
            {
                if (ClosestPointOnEdge(edge, site) is not { } hit)
                    return false;
                if (hit.Distance < distance)
                    (distance, closest) = (hit.Distance, hit.Point);
            }
            return true;
        }

        // Reproject every midpoint. Halving a chord need not halve its image
        // on a curved face, so use the double significand as the work limit.
        bool Narrow(Point3d outside, Point3d safe, double stop, out Point3d result)
        {
            result = default;
            for (var i = 0; i < 53; i++)
            {
                var span = safe.OffsetFrom(outside);
                if (span.Length <= stop)
                    break;
                if (ClosestPointOnFace(face, outside.Along(span, .5)) is not { Point: var middle } ||
                    !Measure(middle, out var gap, out _))
                    return false;
                if (gap >= margin)
                    safe = middle;
                else
                    outside = middle;
            }
            result = safe;
            return true;
        }
    }
}
