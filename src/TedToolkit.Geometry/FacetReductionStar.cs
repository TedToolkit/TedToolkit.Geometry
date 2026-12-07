// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's bounded directed vertex links in mesh_reduce.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static class FacetReductionStar
{
    internal const int MaximumSize = 128;

    internal static bool TryRead(uint vertex, (uint A, uint B, uint C)?[] faces, List<int> incident,
        bool requireInterior, Span<(uint From, uint To)> buffer, out uint? boundaryEnd)
    {
        boundaryEnd = null;
        if (incident.Count == 0 || incident.Count > buffer.Length || requireInterior && incident.Count < 3)
            return false;
        var links = buffer[..incident.Count];
        for (var i = 0; i < incident.Count; i++)
        {
            if (faces[incident[i]] is not { } face || !Contains(face, vertex))
                return false;
            var (a, b, c) = face;
            links[i] = a == vertex ? (b, c) : b == vertex ? (c, a) : (a, b);
        }
        links.Sort();
        for (var i = 1; i < links.Length; i++)
            if (links[i - 1].From == links[i].From)
                return false;
        var start = links[0].From;
        var open = false;
        if (!requireInterior)
        {
            foreach (var edge in links)
            {
                if (IsDestination(links, edge.From))
                    continue;
                if (open)
                    return false;
                start = edge.From;
                open = true;
            }
        }
        var next = start;
        for (var i = 0; i < links.Length; i++)
        {
            var index = Find(links, next);
            if (index < 0)
                return false;
            next = links[index].To;
            if (next == start)
                return !open && i + 1 == links.Length;
        }
        if (!open || Find(links, next) >= 0)
            return false;
        boundaryEnd = next;
        return true;
    }

    internal static int CommonNeighbors(ReadOnlySpan<(uint From, uint To)> first, ReadOnlySpan<(uint From, uint To)> second,
        uint? boundaryEnd)
    {
        var (i, j, count) = (0, 0, 0);
        while (i < first.Length && j < second.Length)
        {
            var (a, b) = (first[i].From, second[j].From);
            if (a == b)
                count++;
            if (a <= b)
                i++;
            if (b <= a)
                j++;
        }
        return boundaryEnd is { } end && Find(first, end) >= 0 ? count + 1 : count;
    }

    internal static bool Contains((uint A, uint B, uint C) face, uint vertex) =>
        face.A == vertex || face.B == vertex || face.C == vertex;

    private static bool IsDestination(ReadOnlySpan<(uint From, uint To)> links, uint vertex)
    {
        foreach (var link in links)
            if (link.To == vertex)
                return true;
        return false;
    }

    private static int Find(ReadOnlySpan<(uint From, uint To)> links, uint vertex)
    {
        var low = 0;
        var high = links.Length - 1;
        while (low <= high)
        {
            var mid = low + (high - low) / 2;
            var key = links[mid].From;
            if (key == vertex)
                return mid;
            if (key < vertex)
                low = mid + 1;
            else
                high = mid - 1;
        }
        return -1;
    }
}
