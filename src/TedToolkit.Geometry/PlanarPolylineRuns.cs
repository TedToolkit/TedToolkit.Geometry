// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/stroke_runs.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>An ordered part of a polyline, optionally joined from its last point back to its first.</summary>
public readonly record struct PlanarPolylineRun(ImmutableArray<Point2d> Points, bool Closed);

/// <summary>Divides a planar polyline into runs between sharp turns.</summary>
public static class PlanarPolylineRuns
{
    /// <summary>Splits a path at turns whose cosine is below the supplied bound.</summary>
    /// <param name="points">The original vertices. A turn with a missing direction also starts a new run.</param>
    /// <param name="closed">Whether the last and first vertices join.</param>
    /// <param name="minimumStep">The distance below which a vertex duplicates the last retained one.</param>
    /// <param name="smoothTurnCosine">The minimum cosine for a turn to remain within one run.</param>
    /// <returns>The runs in traversal order, sharing the corner at each split.</returns>
    /// <remarks>A smooth closed path forms a single closed run. A closed path with corners starts at its first sharp turn
    /// and ends at that same point. A singleton always forms an open run.</remarks>
    public static ImmutableArray<PlanarPolylineRun> Split(ReadOnlySpan<Point2d> points, bool closed,
        double minimumStep, double smoothTurnCosine)
    {
        var distinct = new List<Point2d>();
        foreach (var point in points)
            if (distinct.Count == 0 || !(distinct[^1].DistanceTo(point) < minimumStep))
                distinct.Add(point);
        while (closed && distinct.Count > 1 && distinct[^1].DistanceTo(distinct[0]) < minimumStep)
            distinct.RemoveAt(distinct.Count - 1);
        if (distinct.Count == 0)
            return [];

        var start = 0;
        var count = distinct.Count;
        if (closed && count > 2)
        {
            while (start < count &&
                !IsSharp(distinct[(start + count - 1) % count], distinct[start], distinct[(start + 1) % count], smoothTurnCosine))
                start++;
            if (start == count)
                return [new([.. distinct], true)];
            count++;
        }
        var result = ImmutableArray.CreateBuilder<PlanarPolylineRun>();
        var run = ImmutableArray.CreateBuilder<Point2d>();
        run.Add(At(0));
        for (var i = 1; i < count - 1; i++)
        {
            var point = At(i);
            run.Add(point);
            if (!IsSharp(At(i - 1), point, At(i + 1), smoothTurnCosine))
                continue;
            result.Add(new(run.ToImmutable(), false));
            run.Clear();
            run.Add(point);
        }
        if (count > 1)
            run.Add(At(count - 1));
        result.Add(new(run.ToImmutable(), false));
        return result.ToImmutable();

        Point2d At(int index) => distinct[(start + index) % distinct.Count];
    }

    private static bool IsSharp(Point2d previous, Point2d here, Point2d next, double cosine)
    {
        var incoming = here.OffsetFrom(previous);
        var outgoing = next.OffsetFrom(here);
        var scale = incoming.Length * outgoing.Length;
        return !(scale > 0 && incoming.Dot(outgoing) >= cosine * scale);
    }
}
