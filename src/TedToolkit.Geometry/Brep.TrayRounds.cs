// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/tests/kernel_cases/fillets/1008-fillet-tray-floor-and-three-of-four-corners.json.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep? TryRoundTray(ReadOnlySpan<BrepEdgeRound> rounds, double tolerance, CancellationToken token)
    {
        token.ThrowIfCancellationRequested();
        if (rounds.Length != 7 || (_faces.Length, _loops.Length, _edges.Length, _vertices.Length) != (11, 12, 24, 16) ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0) ||
            _faces.Any(f => f.MassAttribute.HasValue || f.OffsetDefinition is not null || f.ProceduralBlend is not null ||
                f.ProceduralSweep is not null || f.DraftedSurface is not null || f.ScrewSweepDefinition is not null) ||
            _edges.Any(e => e.MassAttribute.HasValue || e.CurveLabel is not null) ||
            _vertices.Any(v => v.MassAttribute.HasValue))
            return null;

        var radius = rounds[0].Radius;
        var picked = new HashSet<BrepEdgeId>();
        foreach (var pick in rounds)
            if (pick.Radius != radius || (uint)pick.Edge.Index >= (uint)_edges.Length || !picked.Add(pick.Edge))
                return null;

        // The ring on the stock top identifies the four walls independently
        // of the picking order. Each wall must end at the same pocket floor.
        var reach = Math.Min(tolerance, Tolerance);
        var scale = Math.Max(1, _vertices.Max(v => v.Point.MaximumMagnitude));
        var roundoff = Math.BitIncrement(CertifiedGeometry.Gamma(1024) * scale);
        var roof = Array.FindIndex(_faces, f => f.Loops.Length == 2);
        if (roof < 0 || !(radius > reach && double.IsFinite(radius) && roundoff < reach / 16))
            return null;
        if (GetLoop(_faces[roof].Loops[1]).Edges.Length != 4)
            return null;
        var rim = GetLoop(_faces[roof].Loops[1]).Edges.ToArray().Select(use => use.Edge).ToArray();
        if (ReadRectangularPocket(rim, 0, 0, reach, token, readActualFloor: true, stationError: roundoff) is not { } pocket ||
            !(pocket.Depth > radius + reach))
            return null;
        foreach (var wall in pocket.Sides)
            if (!picked.Remove(wall.FloorRail))
                return null;

        var uprights = pocket.Sides.SelectMany(side => GetFaceEdgeIds(side.Face)).Distinct()
            .Where(id => !rim.Contains(id) && !pocket.Sides.Any(s => s.FloorRail == id)).ToArray();
        if (uprights.Length != 4 || !picked.IsSubsetOf(uprights))
            return null;

        // Choose the axes at the untouched upright. The two inward runs
        // there point along local -X and +Y. The opposite three vertices
        // receive spherical octants regardless of the input enumeration.
        var sharp = GetEdge(uprights.Single(id => !picked.Contains(id)));
        var top = pocket.Opening.Vertices.Contains(sharp.StartVertex!.Value) ? sharp.StartVertex!.Value : sharp.EndVertex!.Value;
        var origin = GetVertex(top).Point;
        var normal = pocket.Frame.ZAxis;
        var first = pocket.Frame.XAxis;
        var upper = pocket.Opening.Vertices.Select(id => GetVertex(id).Point.OffsetFrom(origin)).ToArray();
        if (upper.Any(v => v.Dot(first) > roundoff))
            first = first.Scale(-1);
        var second = normal.Cross(first);
        if (upper.Any(v => v.Dot(second) < -roundoff))
            first = second;
        if (!Frame3d.TryCreateFromStep(origin, normal, first, out var frame))
            return null;
        var local = Array.ConvertAll(_vertices, vertex => frame.ToLocal(vertex.Point));
        AlignTrayStations(local, roundoff);
        var lo = new Point3d(local.Min(p => p.X), local.Min(p => p.Y), local.Min(p => p.Z));
        var size = new Vector3d(local.Max(p => p.X) - lo.X, local.Max(p => p.Y) - lo.Y, -lo.Z);
        var window = PocketBounds(pocket.Opening.Vertices, local);
        if (!(window.Width > 2 * radius + reach && window.Height > 2 * radius + reach &&
            window.U.Max == 0 && window.V.Min == 0 && size.Z > pocket.Depth + reach))
            return null;

        var dimensions = new TightClosedPocketDimensions(size, window.U.Min - lo.X, -lo.X, -lo.Y,
            window.V.Max - lo.Y, size.Z - pocket.Depth, 0);
        if (!CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !CheckOutwardSolid(cancellationToken: token).IsOutward)
            return null;
        token.ThrowIfCancellationRequested();
        var axes = frame.Translate(frame.ToWorld(new Vector3d(lo.X, lo.Y, lo.Z)));
        var result = BrepPrimitives.CreateTrayRounds(dimensions, radius, Tolerance)
            .Transform(Transform3d.FromFrame(axes), preserveTolerances: true);
        if (!CarryTrayLimits(result, reach) || !result.IsManifoldSolid || result.GetMaterialCensus() != (1, 0) ||
            !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !result.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return null;
        return result;
    }

    // Boolean edge interpolation can move a roof vertex by a few ulps.
    // Identify equal stations in the local chart before testing incidence.
    // The first station anchors each group so chained drift cannot accumulate.
    private static void AlignTrayStations(Point3d[] sites, double roundoff)
    {
        var xs = new List<double>(4) { 0 };
        var ys = new List<double>(4) { 0 };
        var zs = new List<double>(3) { 0 };
        for (var i = 0; i < sites.Length; i++)
        {
            var point = sites[i];
            sites[i] = new(Station(xs, point.X), Station(ys, point.Y), Station(zs, point.Z));
        }

        double Station(List<double> levels, double value)
        {
            foreach (var existing in levels)
                if (Math.Abs(value - existing) <= roundoff)
                    return existing;
            levels.Add(value);
            return value;
        }
    }

    private bool CarryTrayLimits(Brep result, double reach)
    {
        // The wall and floor trims change but their support planes survive.
        // Match the original half-space as well as the distance to the plane.
        var seen = new HashSet<BrepFaceId>();
        for (var i = 0; i < _faces.Length; i++)
        {
            var target = new BrepFaceId(i);
            if (result.GetFace(target).Plane is not { } support)
                return false;
            var outward = result.PocketOutwardNormal(target, support);
            BrepFaceId? source = null;
            for (var j = 0; j < _faces.Length; j++)
            {
                var id = new BrepFaceId(j);
                if (_faces[j].Plane is not { } plane || outward.Dot(PocketOutwardNormal(id, plane)) < 1 - 1e-12 ||
                    Math.Abs(support.Origin.OffsetFrom(plane.Origin).Dot(outward)) > reach)
                    continue;
                if (source.HasValue)
                    return false;
                source = id;
            }
            if (source is not { } held || !seen.Add(held))
                return false;
            result._faces[i] = result._faces[i].WithTolerance(GetFace(held).Tolerance);
        }

        var retained = new Dictionary<int, BrepVertexId>();
        for (var i = 0; i < result._vertices.Length; i++)
        {
            var point = result._vertices[i].Point;
            var prior = Array.FindIndex(_vertices, vertex => vertex.Point.OffsetFrom(point).Length <= reach);
            if (prior < 0)
                continue;
            retained.Add(i, new(prior));
            result._vertices[i] = result._vertices[i] with { Tolerance = _vertices[prior].Tolerance };
        }
        for (var i = 0; i < result._edges.Length; i++)
        {
            var edge = result._edges[i];
            if (!retained.TryGetValue(edge.StartVertex!.Value.Index, out var start) ||
                !retained.TryGetValue(edge.EndVertex!.Value.Index, out var end))
                continue;
            var index = Array.FindIndex(_edges, e => e.StartVertex == start && e.EndVertex == end ||
                e.StartVertex == end && e.EndVertex == start);
            if (index < 0)
                continue;
            var old = _edges[index];
            result._edges[i] = edge with
            {
                Tolerance = old.Tolerance,
                RayTraversalIsReversed = old.RayTraversalIsReversed ^ (old.StartVertex != start),
            };
        }
        return true;
    }
}
