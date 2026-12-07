// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the five- and six-crossing patch fan in blend/blend_corner/chamfer.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Chamfers the five or six edges at a convex planar vertex and closes the noncoplanar junction with a fan of bilinear faces.</summary>
    /// <param name="vertex">The common vertex in this snapshot.</param>
    /// <param name="chamfers">All incident edges with their positive normal offsets from both support planes.</param>
    /// <param name="chamfered">The new outward solid, or <see langword="null"/> when the junction cannot be built.</param>
    /// <param name="patches">The closing faces in outward ring order on success, or an empty collection on refusal.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for the resulting boundary.</param>
    /// <param name="cancellationToken">Cancels support validation or solid reconstruction.</param>
    /// <returns>True when the fan and bevels bound one outward solid and every source support survives.</returns>
    /// <remarks>The input must be a convex polygonal solid. The crossings must form a strictly convex
    /// projected ring with a strictly triangulated outer hull. The closing faces share straight spokes
    /// from the mean crossing to the bevel end midpoints. Each face uses the unit parameter square.
    /// Source face mass attributes follow their retained faces. Edge and vertex mass attributes, curve labels,
    /// and face definitions are refused. Selection order does not change the offsets. The source is preserved.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The vertex, an edge ID, an offset, or the tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryInsertBilinearChamferCornerFan(BrepVertexId vertex, ReadOnlySpan<BrepEdgeChamfer> chamfers,
        [System.Diagnostics.CodeAnalysis.NotNullWhen(true)] out Brep? chamfered, out ImmutableArray<BrepFaceId> patches,
        double tolerance = 1e-8, CancellationToken cancellationToken = default)
    {
        var maximumOffset = ValidateChamferCornerArguments(vertex, chamfers, tolerance);
        cancellationToken.ThrowIfCancellationRequested();
        chamfered = null;
        patches = [];
        var count = chamfers.Length;
        if (count is not (5 or 6) || !CanRebuildPlanarChamferCorner())
            return false;

        try
        {
            if (!TryReadPlanarChamferCorner(vertex, chamfers, maximumOffset, tolerance, cancellationToken, out var corner) ||
                !TryReadChamferFanHull(corner, out var order, out var hull))
                return false;

            PlanarCellSupport[] planes = [.. corner.Planes, .. hull.Select(cap => cap.Plane)];
            if (!KeepsUnselectedChamferVertices(vertex, corner.Fan, planes.AsSpan(_faces.Length), corner.Origin,
                    corner.Resolution, cancellationToken) ||
                !TryBuildPlanarChamferCell(corner, planes, tolerance, cancellationToken, out var proxy) ||
                !TryReadChamferFanRim(proxy, corner, order, hull, out var ring, out var rim, out var bevels))
                return false;

            var caps = Enumerable.Range(corner.Planes.Length, hull.Length).Select(id => new BrepFaceId(id)).ToArray();
            var retained = proxy.RemoveFacesWithMaps(caps, out var edgeMap, out _, out _, cancellationToken);
            if (proxy.Edges.Length - retained.Edges.Length != count - 3 ||
                !TrySplitChamferFanRim(retained, rim, edgeMap, cancellationToken, out var split, out var middles) ||
                !TryBuildChamferFanSheets(corner, ring, middles, tolerance, out var sheets, out var center))
                return false;

            var sewn = BrepStitcher.ClosePreparedOpenings([split, .. sheets], corner.Resolution, preserveSourceData: true);
            var result = sewn.Body;
            var patchStart = split.Faces.Length;
            if (!sewn.ProducesSolid || sewn.StitchedEdgeCount != 3 * count || result.GetMaterialCensus() != (1, 0) ||
                result.Faces.Length != patchStart + count || result.Edges.Length != split.Edges.Length + count ||
                result.Vertices.Length != split.Vertices.Length + 1)
                return false;

            for (var i = 0; i < count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var previous = (i + count - 1) % count;
                BrepFaceId patch = new(patchStart + i);
                Point3d[] points = [center, middles[previous], ring[i], middles[i]];
                BrepFaceId[] neighbors = [new(patchStart + previous), bevels[previous], bevels[i], new(patchStart + (i + 1) % count)];
                if (!MatchesSewnChamferFanPatch(result, patch, points, neighbors, corner.Gate) ||
                    !TryReinstateBilinearPatchTrims(result, patch))
                    return false;
            }
            if (!CertifyPlanarChamferCorner(result, tolerance, cancellationToken))
                return false;

            chamfered = result;
            patches = [.. Enumerable.Range(patchStart, count).Select(index => new BrepFaceId(index))];
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryReadChamferFanHull(PlanarChamferCorner corner, out int[] order, out ChamferFanCap[] hull)
    {
        hull = [];
        var ring = (Vector3d[])corner.Crossings.Clone();
        order = Enumerable.Range(0, ring.Length).ToArray();
        if (!IsNoncoplanarChamferRing(ring, corner.Gate, out var outward))
            return false;
        var center = MeanChamferFanCrossing(ring);
        if (ring[1].Subtract(ring[0]).Cross(center.Subtract(ring[0])).Dot(outward) < 0)
        {
            Array.Reverse(order);
            Array.Reverse(ring);
        }
        if (!IsStrictProjectedChamferFanRing(ring, outward, corner.Gate))
            return false;

        // A strict apex-facing convex hull gives a planar proxy with the ring as its outer boundary.
        // Enumerate the facets for this bounded fan size and refuse ambiguously coplanar hull faces.
        var caps = new List<ChamferFanCap>(ring.Length - 2);
        for (var i = 0; i < ring.Length - 2; i++)
        for (var j = i + 1; j < ring.Length - 1; j++)
        for (var k = j + 1; k < ring.Length; k++)
        {
            if (!ring[j].Subtract(ring[i]).Cross(ring[k].Subtract(ring[i])).TryNormalizeDirection(out var normal) ||
                !(normal.Dot(outward) > 0))
                return false;
            var level = normal.Dot(ring[i]);
            if (!(level < -corner.Gate))
                continue;
            var retained = true;
            for (var other = 0; other < ring.Length; other++)
                if (other != i && other != j && other != k && !(level - normal.Dot(ring[other]) > corner.Gate))
                    retained = false;
            if (retained)
                caps.Add(new(new(normal, level, true), (1 << i) | (1 << j) | (1 << k)));
        }
        if (caps.Count != ring.Length - 2)
            return false;
        hull = caps.ToArray();
        return true;
    }

    private static bool IsStrictProjectedChamferFanRing(ReadOnlySpan<Vector3d> ring, Vector3d outward, double gate)
    {
        for (var i = 0; i < ring.Length; i++)
        {
            var next = (i + 1) % ring.Length;
            var direction = ring[next].Subtract(ring[i]);
            var allowance = gate * direction.Length;
            for (var j = 0; j < ring.Length; j++)
                if (j != i && j != next &&
                    !(direction.Cross(ring[j].Subtract(ring[i])).Dot(outward) > allowance))
                    return false;
        }
        return true;
    }

    private static Vector3d MeanChamferFanCrossing(ReadOnlySpan<Vector3d> ring)
    {
        var center = default(Vector3d);
        foreach (var point in ring)
            center = center.Add(point.Divide(ring.Length));
        return center;
    }

    private static bool TryReadChamferFanRim(Brep proxy, PlanarChamferCorner corner, int[] order, ChamferFanCap[] hull,
        out Point3d[] ring, out BrepEdgeId[] rim, out BrepFaceId[] bevels)
    {
        var count = order.Length;
        ring = new Point3d[count];
        rim = new BrepEdgeId[count];
        bevels = new BrepFaceId[count];
        var expected = Array.ConvertAll(order, i => corner.Crossings[i]);
        var mapped = new BrepVertexId?[count];
        var incidence = new Dictionary<BrepEdgeId, int>();
        for (var i = 0; i < hull.Length; i++)
        {
            var face = proxy.GetFace(new(corner.Planes.Length + i));
            var (vertices, edges) = proxy.GetFaceBoundary(face);
            if (face.Loops.Length != 1 || proxy.GetLoop(face.Loops[0]).TrimCount != 3 ||
                vertices.Length != 3 || edges.Length != 3)
                return false;

            var found = 0;
            foreach (var vertex in vertices)
            {
                var point = proxy.GetVertex(vertex).Point.OffsetFrom(corner.Origin);
                var slot = Array.FindIndex(expected, site => site.Subtract(point).Length <= corner.Gate);
                if (slot < 0 || (found & (1 << slot)) != 0 || (mapped[slot] is { } known && known != vertex))
                    return false;
                mapped[slot] = vertex;
                found |= 1 << slot;
            }
            if (found != hull[i].Corners)
                return false;
            foreach (var edge in edges)
                incidence[edge] = incidence.GetValueOrDefault(edge) + 1;
        }

        var boundary = new Dictionary<(BrepVertexId, BrepVertexId), BrepEdgeId>();
        foreach (var (id, uses) in incidence)
        {
            var edge = proxy.GetEdge(id);
            if (uses is not (1 or 2) || edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                return false;
            if (uses == 1 && !boundary.TryAdd(OrderedEnds(start, end), id))
                return false;
        }
        if (boundary.Count != count || incidence.Count - boundary.Count != count - 3)
            return false;

        var bevelStart = corner.Planes.Length - count;
        for (var i = 0; i < count; i++)
        {
            var next = (i + 1) % count;
            if (mapped[i] is not { } a || mapped[next] is not { } b ||
                !boundary.TryGetValue(OrderedEnds(a, b), out rim[i]))
                return false;
            ring[i] = proxy.GetVertex(a).Point;
            var bevel = order[next] == (order[i] + 1) % count ? order[i] : order[next];
            bevels[i] = new(bevelStart + bevel);
            var radial = proxy.GetRadialEdgeUses(rim[i]);
            if (radial.Length != 2 ||
                !(radial[0].Face == bevels[i] && radial[1].Face.Index >= corner.Planes.Length ||
                  radial[1].Face == bevels[i] && radial[0].Face.Index >= corner.Planes.Length))
                return false;
        }
        return true;

        static (BrepVertexId, BrepVertexId) OrderedEnds(BrepVertexId a, BrepVertexId b) => a.Index < b.Index ? (a, b) : (b, a);
    }

    private static bool TrySplitChamferFanRim(Brep retained, BrepEdgeId[] rim, Dictionary<BrepEdgeId, BrepEdgeId> edgeMap,
        CancellationToken cancellationToken, [System.Diagnostics.CodeAnalysis.NotNullWhen(true)] out Brep? body,
        out Point3d[] middles)
    {
        body = null;
        middles = new Point3d[rim.Length];
        var vertices = new List<BrepVertex>(retained._vertices);
        var cuts = new Dictionary<BrepEdgeId, List<(double Parameter, BrepVertexId Vertex)>>();
        for (var i = 0; i < rim.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!edgeMap.TryGetValue(rim[i], out var id))
                return false;
            var edge = retained.GetEdge(id);
            if (edge.Curve is not LineSegment3d line || edge.Interval != new ParameterInterval(0, 1))
                return false;
            middles[i] = line.Evaluate(.5);
            cuts.Add(id, [(.5, new(vertices.Count))]);
            vertices.Add(new(middles[i]));
        }

        var (split, pieces) = retained.ApplyBoundarySplits(vertices.ToArray(), cuts, cancellationToken, preserveMatchedTrimParameters: true);
        var rewrittenLoops = new Dictionary<BrepLoopId, BrepTrim[]>();
        foreach (var child in pieces.Values.SelectMany(children => children))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = split.GetEdge(child);
            var radial = split.GetRadialEdgeUses(child);
            if (radial.Length != 1 || edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                return false;
            var use = radial[0];
            var loopId = split.GetFace(use.Face).Loops[use.LoopIndex];
            if (!rewrittenLoops.TryGetValue(loopId, out var trims))
            {
                var loop = split.GetLoop(loopId);
                trims = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
                rewrittenLoops.Add(loopId, trims);
            }
            var trim = trims[use.TrimIndex];
            var curve = trim.ParameterCurve;
            if (curve.DomainStart != edge.Interval.Min || curve.DomainEnd != edge.Interval.Max)
                return false;
            var uvA = curve.Evaluate(edge.Interval.Min);
            var uvB = curve.Evaluate(edge.Interval.Max);

            // Sew both halves in the unit edge interval shared by the fill. The original
            // trims were affine, so these endpoint controls exactly retain their directed lifts.
            split._edges[child.Index] = edge with
            {
                Curve = new LineSegment3d(split.GetVertex(start).Point, split.GetVertex(end).Point),
                Interval = new(0, 1),
            };
            trims[use.TrimIndex] = trim with
            {
                ParameterCurve = new BSplineCurve2d(1, [new(uvA.X, uvA.Y), new(uvB.X, uvB.Y)], [0, 0, 1, 1]),
            };
        }
        foreach (var (id, trims) in rewrittenLoops)
            split._loops[id.Index] = new(trims);
        body = split;
        return true;
    }

    private static bool TryBuildChamferFanSheets(PlanarChamferCorner corner, Point3d[] ring, Point3d[] middles, double tolerance,
        out Brep[] sheets, out Point3d center)
    {
        sheets = new Brep[ring.Length];
        center = default;
        var crossings = Array.ConvertAll(ring, point => point.OffsetFrom(corner.Origin));
        var localMiddles = Array.ConvertAll(middles, point => point.OffsetFrom(corner.Origin));
        if (!IsNoncoplanarChamferRing(crossings, corner.Gate, out var outward) ||
            !IsStrictProjectedChamferFanRing(crossings, outward, corner.Gate))
            return false;

        center = corner.Origin.Along(MeanChamferFanCrossing(crossings), 1);
        var localCenter = center.OffsetFrom(corner.Origin);
        foreach (var plane in corner.Planes)
        {
            // Every patch is a positive bilinear combination of these points. A strictly
            // retained center separates all patch interiors from the retained workpiece faces.
            if (!(plane.Level - plane.Normal.Dot(localCenter) > corner.Gate))
                return false;
            for (var i = 0; i < ring.Length; i++)
                if (!(plane.Normal.Dot(crossings[i]) - plane.Level <= corner.Resolution &&
                      plane.Normal.Dot(localMiddles[i]) - plane.Level <= corner.Resolution))
                    return false;
        }

        for (var i = 0; i < ring.Length; i++)
        {
            var previous = (i + ring.Length - 1) % ring.Length;
            if (!IsNonfoldedBilinearChamferRing([localCenter, localMiddles[previous], crossings[i], localMiddles[i]],
                    outward, corner.Gate) ||
                !TryBuildBilinearChamferSheet([center, middles[previous], ring[i], middles[i]], tolerance, out var sheet, unitChart: true))
                return false;
            sheets[i] = sheet;
        }
        return true;
    }

    private static bool MatchesSewnChamferFanPatch(Brep result, BrepFaceId patch, Point3d[] corners, BrepFaceId[] neighbors,
        double gate)
    {
        var face = result.GetFace(patch);
        if (face.Loops.Length != 1)
            return false;
        var loop = result.GetLoop(face.Loops[0]);
        if (loop.TrimCount != 4 || loop.Edges.Length != 4)
            return false;
        var found = 0;
        foreach (var use in loop.Edges)
        {
            var edge = result.GetEdge(use.Edge);
            var from = use.IsReversed ? edge.EndVertex : edge.StartVertex;
            var to = use.IsReversed ? edge.StartVertex : edge.EndVertex;
            if (from is not { } start || to is not { } end)
                return false;
            var a = result.GetVertex(start).Point;
            var b = result.GetVertex(end).Point;
            var i = Array.FindIndex(corners, point => point.OffsetFrom(a).Length <= gate);
            if (i < 0 || (found & (1 << i)) != 0 || !(corners[(i + 1) % 4].OffsetFrom(b).Length <= gate))
                return false;
            var radial = result.GetRadialEdgeUses(use.Edge);
            if (radial.Length != 2 || !(radial[0].Face == patch && radial[1].Face == neighbors[i] ||
                                        radial[1].Face == patch && radial[0].Face == neighbors[i]))
                return false;
            found |= 1 << i;
        }
        return found == 0b1111;
    }

    private readonly record struct ChamferFanCap(PlanarCellSupport Plane, int Corners);
}
