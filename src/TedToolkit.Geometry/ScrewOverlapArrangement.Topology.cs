// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the exposed, cap and closes rules in solidcore/src/sweep/screw/overlap.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

internal sealed partial class ScrewOverlapArrangement
{
    internal bool IsExposed(int arc, int earlier, int later)
    {
        for (var copy = -Math.Min(earlier, Reach); copy <= Math.Min(later, Reach); copy++)
            if (!CopyLeavesExposed(arc, copy))
                return false;
        return true;
    }

    internal ImmutableArray<(int Arc, int Copy)> ReadCap(bool start, int wholeTurns)
    {
        var count = Math.Min(wholeTurns, Reach);
        var sign = start ? 1 : -1;
        var boundary = ImmutableArray.CreateBuilder<(int Arc, int Copy)>();
        for (var arc = 0; arc < Arcs.Length; arc++)
        {
            var own = true;
            for (var copy = 1; copy <= count; copy++)
                if (ClassifyArc(arc, sign * copy) is ScrewArcExposure.Inside or ScrewArcExposure.SameSide)
                {
                    own = false;
                    break;
                }
            if (own)
                boundary.Add((arc, 0));
            for (var copy = 1; copy <= count; copy++)
            {
                if (ClassifyArc(arc, -sign * copy) != ScrewArcExposure.Inside)
                    continue;
                var exposed = true;
                for (var other = 1; other <= count; other++)
                    if (!CopyLeavesExposed(arc, sign * (other - copy)))
                    {
                        exposed = false;
                        break;
                    }
                if (exposed)
                    boundary.Add((arc, sign * copy));
            }
        }
        return boundary.ToImmutable();
    }

    internal void EnsureClosed(int earlier, int later, CancellationToken token = default)
    {
        foreach (var arc in Arcs)
        {
            token.ThrowIfCancellationRequested();
            for (var copy = -earlier; copy <= later; copy++)
            {
                Check(arc.Start, copy);
                Check(arc.End, copy);
            }
        }
        return;

        void Check(Point2d endpoint, int copy)
        {
            var shifted = new Point2d(endpoint.X + copy * _pitch, endpoint.Y);
            if (CountExposedEnds(shifted, earlier, later) is not (0 or 2))
                throw new ArgumentException("Neighbouring screw turns touch without producing a solid at the contact.");
        }
    }

    private bool CopyLeavesExposed(int arc, int copy) => ClassifyArc(arc, copy) switch
    {
        ScrewArcExposure.Outside => true,
        ScrewArcExposure.SameSide => copy > 0,
        _ => false,
    };

    private int CountExposedEnds(Point2d point, int earlier, int later)
    {
        var count = 0;
        for (var i = 0; i < Arcs.Length; i++)
        {
            var arc = Arcs[i];
            var start = FindCopy(arc.Start);
            var end = FindCopy(arc.End);
            if (Counts(start))
                count++;
            if (end != start && Counts(end))
                count++;

            int? FindCopy(Point2d endpoint)
            {
                var copy = Math.Round((point.X - endpoint.X) / _pitch, MidpointRounding.AwayFromZero);
                return copy >= -earlier && copy <= later &&
                    new Point2d(endpoint.X + copy * _pitch, endpoint.Y).DistanceTo(point) <= _tolerance ? (int)copy : null;
            }

            bool Counts(int? copy) => copy is { } at && IsExposed(i, earlier + at, later - at);
        }
        return count;
    }
}
