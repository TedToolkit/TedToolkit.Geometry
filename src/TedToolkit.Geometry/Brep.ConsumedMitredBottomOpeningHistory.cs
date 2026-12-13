// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private SupportOffsetLineage? ReadConsumedMitredBottomOrigins(Brep cavity, MitredBottomOpeningStock stock,
        BrepFaceId portal, double wall, double top, double budget, CancellationToken cancellationToken,
        IReadOnlyList<BooleanEdgeMate>? coincidentMates)
    {
        if (cavity._faces.Length != 6 || cavity._edges.Length != 12)
            return null;
        var faces = new int[cavity._faces.Length][];
        faces[portal.Index] = [stock.Opening.Index];
        var roles = 0;
        for (var i = 0; i < faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (i == portal.Index)
                continue;
            var face = cavity.GetFace(new(i));
            if (face.Plane is null)
                return null;
            var role = 0;
            for (; role < 5; role++)
                if (OnSupport(face, role))
                    break;
            if (role == 5 || (roles & (1 << role)) != 0)
                return null;
            roles |= 1 << role;
            faces[i] = [role == 4 ? stock.Lid.Index : stock.Sides[role].Wall.Index];
        }
        if (roles != 31)
            return null;

        var pairs = new Dictionary<(int, int), BrepEdgeId>();
        for (var i = 0; i < _edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            if (GetRadialEdgeUses(id) is not [var a, var b] || a.Face == b.Face ||
                !pairs.TryAdd(Pair(a.Face.Index, b.Face.Index), id))
                return null;
        }
        var edges = new int[cavity._edges.Length][];
        var rimSources = coincidentMates?.ToDictionary(mate => mate.Second, mate => mate.First);
        for (var i = 0; i < edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (cavity.GetRadialEdgeUses(new(i)) is not [var a, var b] || a.Face == b.Face)
                return null;
            var key = Pair(faces[a.Face.Index][0], faces[b.Face.Index][0]);
            if (a.Face == portal || b.Face == portal)
            {
                if (rimSources is not null)
                {
                    // Both operands supply the same authored rim and therefore the same source.
                    if (!rimSources.TryGetValue(new(i), out var original))
                        return null;
                    edges[i] = [original.Index];
                    continue;
                }
                // The opening lies inside the old rim. The collar and the old planar
                // side met different faces, so these four new aperture edges have no source.
                if (pairs.ContainsKey(key))
                    return null;
                edges[i] = [];
            }
            else
            {
                if (!pairs.TryGetValue(key, out var original) ||
                    !HasConsumedMitredEdgeOverlap(GetEdge(original), cavity.GetEdge(new(i)), budget))
                    return null;
                edges[i] = [original.Index];
            }
        }
        return edges.Count(origins => origins.Length == 0) == (rimSources is null ? 4 : 0) ? new(faces, edges) : null;

        bool OnSupport(BrepFace face, int role)
        {
            var level = role switch
            {
                0 or 3 => wall,
                1 => stock.Width - wall,
                2 => stock.Depth - wall,
                _ => top,
            };
            foreach (var point in face.Surface.ControlPoints)
            {
                var local = ToMitredBottomLocal(stock.Frame, point);
                var axis = role switch { 0 or 2 => local.Y, 1 or 3 => local.X, _ => local.Z };
                if (!(axis.TightSubtract(level).Magnitude <= budget))
                    return false;
            }
            return true;
        }

        static (int, int) Pair(int a, int b) => a < b ? (a, b) : (b, a);
    }

    private static bool HasConsumedMitredEdgeOverlap(BrepEdge source, BrepEdge target, double budget)
    {
        if (BrepCurveGeometry.ReadExactAffineSpline(source.Curve, source.Interval) is not
                { Degree: 1, ControlPoints: [var first, var last], Weights.IsEmpty: true } ||
            BrepCurveGeometry.ReadExactAffineSpline(target.Curve, target.Interval) is not
                { Degree: 1, ControlPoints: [var start, var end], Weights.IsEmpty: true } ||
            !last.OffsetFrom(first).TryNormalizeDirection(out var direction))
            return false;

        // Support-pair correspondence must have an actual positive longitudinal overlap.
        // The inner vertical edges may extend below the original straight wall segments.
        var origin = new RoundedVector3d(first);
        var axis = new RoundedVector3d(direction);
        var a = (new RoundedVector3d(last) - origin).Dot(axis);
        var b0 = (new RoundedVector3d(start) - origin).Dot(axis);
        var b1 = (new RoundedVector3d(end) - origin).Dot(axis);
        if (!(a.Low > budget))
            return false;
        var lo = Math.Max(0, Math.Min(b0.High, b1.High));
        var hi = Math.Min(a.Low, Math.Max(b0.Low, b1.Low));
        return ((RoundedInterval)hi).TightSubtract(lo).Low > budget;
    }
}
