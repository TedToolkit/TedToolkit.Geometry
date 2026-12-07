// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the corner rail and rib insertion in SolidCore's blend/fillet_executive/session/insertion.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Specifies the constant normal offset used to place the contact rails of a chamfer.</summary>
/// <param name="Edge">The edge ID in the input snapshot.</param>
/// <param name="Offset">The finite positive offset from each support in model units.</param>
public readonly record struct BrepEdgeChamfer(BrepEdgeId Edge, double Offset);

public static partial class ExactRoundBuilder
{
    /// <summary>Inserts two rounds at a corner with one convex edge and one concave edge.</summary>
    /// <param name="body">The closed solid containing both selected edges.</param>
    /// <param name="first">One edge ID and its positive radius in model units.</param>
    /// <param name="second">The other edge ID and its positive radius in model units.</param>
    /// <param name="rounded">The closed result on success. Its topology IDs belong to the new snapshot.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for contacts and UV lifts.</param>
    /// <returns>True when the round charts, corner, and modified host boundaries form a closed solid.</returns>
    /// <remarks>Supported corners include two straight edges on planar faces, or a straight edge on two planes
    /// meeting a circular edge on a plane and a coaxial cylinder or cone. The planar-host case also accepts
    /// curved end caps when their sections meet both of the adjacent original edges.
    /// Edge order does not affect the radius assigned to either edge. The operation leaves the source snapshot intact.</remarks>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An edge ID, radius, or the tolerance is outside its valid range.</exception>
    public static bool TryInsertMixedRound(Brep body, BrepEdgeRound first, BrepEdgeRound second,
        [NotNullWhen(true)] out Brep? rounded, double tolerance = 1e-7) =>
        TryInsertMixedBlend(body, first.Edge, first.Radius, second.Edge, second.Radius, chamfer: false, out rounded, tolerance) ||
        TryInsertPlanarMixedRound(body, first, second, out rounded, tolerance);

    /// <summary>Inserts a convex straight chamfer and a concave circular chamfer that meet at a mixed corner.</summary>
    /// <param name="body">The closed solid containing both selected edges.</param>
    /// <param name="first">One edge ID and its positive offset from both supports.</param>
    /// <param name="second">The other edge ID and its positive offset from both supports.</param>
    /// <param name="chamfered">The closed result on success. Its topology IDs belong to the new snapshot.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for contacts and UV lifts.</param>
    /// <returns>True when the ruled faces, corner, and modified host boundaries form a closed solid.</returns>
    /// <remarks>The two edges share a planar face and terminate on planar caps. The straight edge has a planar wall
    /// and the circular edge has a coaxial cylindrical or conical wall. Edge order preserves each edge's offset.</remarks>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An edge ID, offset, or the tolerance is outside its valid range.</exception>
    public static bool TryInsertMixedChamfer(Brep body, BrepEdgeChamfer first, BrepEdgeChamfer second,
        [NotNullWhen(true)] out Brep? chamfered, double tolerance = 1e-7) =>
        TryInsertMixedBlend(body, first.Edge, first.Offset, second.Edge, second.Offset, chamfer: true, out chamfered, tolerance);

    private static bool TryInsertMixedBlend(Brep body, BrepEdgeId first, double firstSize, BrepEdgeId second, double secondSize,
        bool chamfer, [NotNullWhen(true)] out Brep? rounded, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(body);
        if ((uint)first.Index >= body.Edges.Length || !(firstSize > 0 && double.IsFinite(firstSize)))
            throw new ArgumentOutOfRangeException(nameof(first));
        if ((uint)second.Index >= body.Edges.Length || !(secondSize > 0 && double.IsFinite(secondSize)))
            throw new ArgumentOutOfRangeException(nameof(second));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        rounded = null;
        if (body.Shells.Length != 2 || body.GetMaterialCensus() != (1, 0) || !body.IsManifoldSolid)
            return false;
        const double tangencyTolerance = 10 * Math.PI / 180;
        return TryPrepareMixedBlend(body, first, firstSize, second, secondSize, tolerance, tangencyTolerance, chamfer, out var preparation) &&
            TryTrimMixedBlend(body, preparation, tolerance, out var trimming) &&
            TryAttachMixedBlend(body, preparation.Ring, trimming, tolerance, out rounded);
    }

    private static bool TryAttachMixedBlend(Brep body, MixedRoundRing ring, MixedRoundTrimming trimming, double tolerance,
        [NotNullWhen(true)] out Brep? rounded)
    {
        rounded = null;
        var convex = trimming.Convex;
        var concave = trimming.Concave;
        try
        {
            if (convex.Cap == concave.Cap ||
                !TryChartOpenBlendPlanes(body, [ring.Common, ring.ConvexWall, convex.Cap, concave.Cap], tolerance, out var host))
                return false;
            return new MixedBlendAttachment(host, ring, trimming, tolerance).TryBuild(out rounded);
        }
        catch (ArithmeticException)
        {
            return false;
        }
        catch (ArgumentException)
        {
            return false;
        }
    }

    private sealed class MixedBlendAttachment(Brep host, MixedRoundRing ring, MixedRoundTrimming trimming, double tolerance)
    {
        private readonly Brep _sheet = trimming.Shell;
        private readonly List<BrepVertex> _vertices = new(host.Vertices.ToArray());
        private readonly List<BrepEdge> _edges = [];
        private readonly BrepEdgeId[] _oldEdges = new BrepEdgeId[host.Edges.Length];
        private readonly BrepEdgeId[] _roundEdges = new BrepEdgeId[trimming.Shell.Edges.Length];
        private readonly BrepVertexId[] _roundVertices = new BrepVertexId[trimming.Shell.Vertices.Length];
        private readonly Dictionary<(BrepFaceId Face, BrepEdgeId Edge), BrepEdgeId[]> _replacements = [];
        private readonly Dictionary<BrepFaceId, BrepEdgeId[]> _bridges = [];
        private readonly HashSet<BrepEdgeId> _shortened = [];

        internal bool TryBuild([NotNullWhen(true)] out Brep? rounded)
        {
            rounded = null;
            var convex = trimming.Convex;
            var concave = trimming.Concave;
            var cornerVertex = _sheet.GetEdge(new((int)MixedCornerEdge.Inflection)).EndVertex!.Value.Index;
            var convexCapVertex = _sheet.GetEdge(convex.CommonRail).StartVertex!.Value.Index;
            var concaveCapVertex = _sheet.GetEdge(concave.CommonRail).StartVertex!.Value.Index;
            for (var i = 0; i < _roundVertices.Length; i++)
            {
                var vertex = i == cornerVertex ? ring.Vertex :
                    i == convexCapVertex ? convex.OriginalVertex :
                    i == concaveCapVertex ? concave.OriginalVertex : new(_vertices.Count);
                _roundVertices[i] = vertex;
                if (vertex.Index == _vertices.Count)
                    _vertices.Add(_sheet.Vertices[i]);
                else
                    _vertices[vertex.Index] = _vertices[vertex.Index] with { Point = _sheet.Vertices[i].Point };
            }

            for (var i = 0; i < host.Edges.Length; i++)
            {
                var id = new BrepEdgeId(i);
                if (id == ring.Convex || id == ring.Concave)
                    continue;
                _oldEdges[i] = new(_edges.Count);
                _edges.Add(host.Edges[i]);
            }
            for (var i = 0; i < _sheet.Edges.Length; i++)
            {
                var edge = _sheet.Edges[i];
                _roundEdges[i] = new(_edges.Count);
                _edges.Add(edge with { StartVertex = _roundVertices[edge.StartVertex!.Value.Index],
                    EndVertex = _roundVertices[edge.EndVertex!.Value.Index] });
            }

            var convexWall = CornerEdge(MixedCornerEdge.ConvexWall);
            var concaveWall = CornerEdge(MixedCornerEdge.ConcaveWall);
            var seamLower = CornerEdge(MixedCornerEdge.SeamBelowVertex);
            var seamUpper = CornerEdge(MixedCornerEdge.SeamAboveVertex);
            if (!MoveEnd(ring.Seam, ring.Vertex, _edges[seamLower.Index].EndVertex!.Value) ||
                !ReadFarCap(convex) || !ReadFarCap(concave))
                return false;
            _replacements.Add((ring.Common, ring.Convex), [_roundEdges[convex.CommonRail.Index]]);
            _replacements.Add((ring.Common, ring.Concave), [_roundEdges[concave.CommonRail.Index]]);
            _replacements.Add((ring.ConvexWall, ring.Convex), [_roundEdges[convex.WallRail.Index], convexWall]);
            if (ring.Beyond is { } beyond)
            {
                if (!MoveEnd(beyond, ring.Vertex, _edges[seamUpper.Index].EndVertex!.Value) ||
                    !TryReadSector(host, ring.Seam, out var sector) ||
                    !_bridges.TryAdd(sector.Other(ring.ConvexWall), [seamLower, seamUpper]))
                    return false;
                _replacements.Add((ring.ConcaveWall, ring.Concave), [_roundEdges[concave.WallRail.Index], concaveWall]);
            }
            else
                _replacements.Add((ring.ConcaveWall, ring.Concave), [_roundEdges[concave.WallRail.Index], concaveWall, seamUpper, seamLower]);

            var faces = new List<BrepFace>(host.Faces.ToArray());
            faces[convex.Cap.Index] = convex.CapSupport;
            faces[concave.Cap.Index] = concave.CapSupport;
            var loops = new List<BrepLoop>(host.Loops.ToArray());
            for (var i = 0; i < faces.Count; i++)
                foreach (var id in faces[i].Loops)
                {
                    if (!TryRewriteLoop(new(i), faces[i], host.GetLoop(id), out var loop))
                        return false;
                    loops[id.Index] = loop;
                }

            foreach (var face in _sheet.Faces)
            {
                var loop = _sheet.GetLoop(face.Loops[0]);
                var uses = Array.ConvertAll(loop.Edges.ToArray(), use => use with { Edge = _roundEdges[use.Edge.Index] });
                faces.Add(face.WithLoops([new(loops.Count)]));
                loops.Add(new(uses));
            }
            if (!TryCloseShells(faces, loops, out var shells))
                return false;
            var result = new Brep(_vertices.ToArray(), _edges.ToArray(), loops.ToArray(), faces.ToArray(), shells, host.Regions.ToArray(),
                tolerance: host.Tolerance);
            if (!result.IsManifoldSolid)
                return false;
            rounded = result;
            return true;
        }

        private BrepEdgeId CornerEdge(MixedCornerEdge edge) => _roundEdges[(int)edge];

        private bool ReadFarCap(MixedRoundTrimmedEnd patch)
        {
            var cap = host.GetFace(patch.Cap);
            var rib = _sheet.GetEdge(patch.Rib);
            var onCommon = _roundVertices[rib.StartVertex!.Value.Index];
            var onWall = _roundVertices[rib.EndVertex!.Value.Index];
            if (!MoveEnd(patch.CapCommonEdge, patch.OriginalVertex, onCommon) ||
                !MoveEnd(patch.CapWallEdge, patch.OriginalVertex, onWall))
                return false;
            var capBoundary = host.GetLoop(cap.Loops[0]).Edges.ToArray();
            if (!capBoundary.Any(use => use.Edge == patch.CapWallEdge))
            {
                var lower = capBoundary.Where(use => use.Edge != patch.CapCommonEdge &&
                    Touches(host.GetEdge(use.Edge), patch.OriginalVertex)).ToArray();
                if (lower.Length != 1 || !MoveEnd(lower[0].Edge, patch.OriginalVertex, onWall))
                    return false;
            }
            return _bridges.TryAdd(patch.Cap, [_roundEdges[patch.Rib.Index]]);
        }

        private bool MoveEnd(BrepEdgeId id, BrepVertexId original, BrepVertexId replacement)
        {
            var edge = host.GetEdge(id);
            if (!_shortened.Add(id) || !IsOpen(edge) || !Touches(edge, original))
                return false;
            var a = edge.StartVertex!.Value;
            var b = edge.EndVertex!.Value;
            var start = host.GetVertex(a).Point;
            var finish = host.GetVertex(b).Point;
            if (!FollowsBoxSegment(edge, start, finish, tolerance))
                return false;
            a = a == original ? replacement : a;
            b = b == original ? replacement : b;
            if (!LineSegment3d.TryCreate(_vertices[a.Index].Point, _vertices[b.Index].Point, out var segment))
                return false;
            _edges[_oldEdges[id.Index].Index] = edge with { StartVertex = a, EndVertex = b, Curve = segment,
                Interval = new(0, 1), CurveLabel = null };
            return true;
        }

        private bool TryRewriteLoop(BrepFaceId id, BrepFace face, BrepLoop source, [NotNullWhen(true)] out BrepLoop? loop)
        {
            loop = null;
            var changed = _bridges.TryGetValue(id, out var bridge);
            foreach (var use in source.Edges)
                changed |= _shortened.Contains(use.Edge) || use.Edge == ring.Convex || use.Edge == ring.Concave;
            if (!changed)
            {
                var trims = new BrepTrim[source.TrimCount];
                for (var i = 0; i < trims.Length; i++)
                {
                    var trim = source.GetTrim(i);
                    trims[i] = trim.Edge is { } edge ? trim with { Edge = _oldEdges[edge.Index] } : trim;
                }
                loop = new(trims, source.Vertex);
                return true;
            }
            if (source.TrimCount != source.Edges.Length || source.Edges.Length == 0)
                return false;

            var uses = new List<BrepEdgeUse>();
            foreach (var use in source.Edges)
            {
                if (_replacements.TryGetValue((id, use.Edge), out var path))
                {
                    var guide = host.GetEdge(use.Edge);
                    var startsAtCorner = (use.IsReversed ? guide.EndVertex : guide.StartVertex) == ring.Vertex;
                    var from = _edges[path[0].Index].StartVertex!.Value;
                    if (!TryBuildPath(path, from, id, face, out var newUses))
                        return false;
                    if (startsAtCorner)
                    {
                        Array.Reverse(newUses);
                        for (var i = 0; i < newUses.Length; i++)
                            newUses[i] = newUses[i] with { IsReversed = !newUses[i].IsReversed };
                    }
                    uses.AddRange(newUses);
                }
                else
                {
                    if (use.Edge == ring.Convex || use.Edge == ring.Concave)
                        return false;
                    var edge = _oldEdges[use.Edge.Index];
                    var trim = use.ParameterCurve;
                    if (_shortened.Contains(use.Edge) && !TryReadTrim(id, face, edge, out trim))
                        return false;
                    uses.Add(new(edge, use.IsReversed, trim));
                }
            }

            var closed = new List<BrepEdgeUse>(uses.Count + (bridge?.Length ?? 0));
            var hasBridge = false;
            for (var i = 0; i < uses.Count; i++)
            {
                var current = uses[i];
                var next = uses[(i + 1) % uses.Count];
                closed.Add(current);
                var end = TraversalEnd(current);
                var start = TraversalStart(next);
                if (end == start)
                    continue;
                if (hasBridge || bridge is null)
                    return false;
                var sequence = Touches(_edges[bridge[0].Index], end) ? bridge : bridge.Reverse().ToArray();
                if (!TryBuildPath(sequence, end, id, face, out var added) || TraversalEnd(added[^1]) != start)
                    return false;
                closed.AddRange(added);
                hasBridge = true;
            }
            if (hasBridge != (bridge is not null))
                return false;
            loop = new(closed.ToArray());
            return true;
        }

        private bool TryBuildPath(BrepEdgeId[] path, BrepVertexId start, BrepFaceId id, BrepFace face,
            [NotNullWhen(true)] out BrepEdgeUse[]? uses)
        {
            uses = new BrepEdgeUse[path.Length];
            for (var i = 0; i < path.Length; i++)
            {
                var edgeId = path[i];
                var edge = _edges[edgeId.Index];
                if (!Touches(edge, start) || !TryReadTrim(id, face, edgeId, out var trim))
                    return false;
                var reversed = edge.EndVertex == start;
                uses[i] = new(edgeId, reversed, trim);
                start = (reversed ? edge.StartVertex : edge.EndVertex)!.Value;
            }
            return true;
        }

        private bool TryReadTrim(BrepFaceId id, BrepFace face, BrepEdgeId edge, [NotNullWhen(true)] out ICurve3d? trim)
        {
            foreach (var cap in new[] { trimming.Convex, trimming.Concave })
                if (id == cap.Cap && edge == _roundEdges[cap.Rib.Index])
                {
                    trim = cap.CapParameters;
                    return true;
                }
            var geometry = _edges[edge.Index];
            var range = new SurfaceBoundaryEdge(geometry.Curve, geometry.Interval);
            var bound = face.Surface.ActiveSurfaceBounds;
            var surface = (ISurface3d?)face.Plane ?? face.Surface;
            trim = null;
            if (!SurfaceParameterCurves.TryRecoverExact(surface, range, out var uv, tolerance, bound) &&
                !SurfaceParameterCurves.TryFit(surface, range, out uv, tolerance / 4, bound))
                return false;
            trim = uv as ICurve3d;
            return trim is not null;
        }

        private BrepVertexId TraversalStart(BrepEdgeUse use) =>
            (use.IsReversed ? _edges[use.Edge.Index].EndVertex : _edges[use.Edge.Index].StartVertex)!.Value;

        private BrepVertexId TraversalEnd(BrepEdgeUse use) =>
            (use.IsReversed ? _edges[use.Edge.Index].StartVertex : _edges[use.Edge.Index].EndVertex)!.Value;

        private bool TryCloseShells(List<BrepFace> faces, List<BrepLoop> loops, out BrepShell[] shells)
        {
            shells = new BrepShell[host.Shells.Length];
            var rail = _roundEdges[trimming.Convex.CommonRail.Index];
            var common = loops[faces[ring.Common.Index].Loops[0].Index].Edges.ToArray().Single(use => use.Edge == rail);
            var straight = loops[faces[host.Faces.Length + 2].Loops[0].Index].Edges.ToArray().Single(use => use.Edge == rail);
            for (var i = 0; i < shells.Length; i++)
            {
                var shell = host.Shells[i];
                var originalSide = shell.Faces.ToArray().Where(side => side.Face == ring.Common).ToArray();
                if (originalSide.Length != 1)
                    return false;
                var flip = (common.IsReversed ^ originalSide[0].IsReversed) == straight.IsReversed;
                var uses = new List<BrepFaceUse>(shell.Faces.ToArray());
                for (var f = host.Faces.Length; f < faces.Count; f++)
                {
                    uses.Add(new(new(f), flip));
                    if (!host.GetRegion(shell.Region).IsVoid)
                        faces[f] = faces[f].WithLoops(faces[f].Loops.ToArray(), flip);
                }
                var counts = new int[_edges.Count];
                var direction = new int[_edges.Count];
                foreach (var use in uses)
                    foreach (var loop in faces[use.Face.Index].Loops)
                        foreach (var edge in loops[loop.Index].Edges)
                        {
                            counts[edge.Edge.Index]++;
                            direction[edge.Edge.Index] += edge.IsReversed ^ use.IsReversed ? -1 : 1;
                        }
                if (counts.Any(count => count != 2) || direction.Any(sense => sense != 0))
                    return false;
                shells[i] = new(shell.Region, uses.ToArray());
            }
            return true;
        }
    }
}
