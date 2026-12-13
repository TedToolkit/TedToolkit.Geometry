// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the disconnected pocket and boss copies in session/keep_features.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep? RoundThroughPocketAndBoss(BrepEdgeRound round, CancellationToken token, out BrepFaceId band)
    {
        band = default;
        if ((_faces.Length, _edges.Length, _vertices.Length, _loops.Length) != (16, 36, 24, 18) ||
            _shells.Length != 2 || _shells.Any(s => s.Vertex.HasValue || !s.WireEdges.IsEmpty) ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0) || _loops.Any(l => l.Edges.Length != 4) ||
            _faces.Any(f => ReadJoinPlane(f) is null || f.MassAttribute is not null || f.DraftedSurface is not null ||
                f.NativeScrewProvenance is not null) || _vertices.Any(v => v.MassAttribute is not null) ||
            _edges.Any(e => e.MassAttribute is not null || !IsAffineBooleanEdge(e.Curve) || e.StartVertex is null || e.EndVertex is null) ||
            GetRadialEdgeUses(round.Edge) is not [var a, var b] || a.LoopIndex != 0 || b.LoopIndex != 0) return null;
        if (GetFace(a.Face).Loops.Length != 3) (a, b) = (b, a);
        var roof = GetFace(a.Face);
        if (roof.Loops is not [var outline, var first, var second] || !TryReadChamferFaceSides(a.Face, b.Face, out var side, out _))
            return null;
        var guide = GetEdge(round.Edge);
        if (!TryGetEdgeUseBinormal(a, guide.Interval.Midpoint, side, out var upper, projectWhenTrimMissing: true) ||
            !CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid || !CheckOutwardSolid(cancellationToken: token).IsOutward)
            return null;
        var margin = Math.Max(Tolerance, _edges.Max(e => e.Tolerance));
        margin = Math.Max(margin, Math.Max(_faces.Max(f => f.Tolerance), _vertices.Max(v => v.Tolerance)));
        try
        {
            if (ReadComponent(first) is not { } x || ReadComponent(second) is not { } y ||
                x.Boss == y.Boss || x.Faces.Overlaps(y.Faces) ||
                !(x.Max < y.Min - 64 * margin || y.Max < x.Min - 64 * margin)) return null;
            var positive = x.Boss ? x : y;
            var negative = y.Boss ? x : y;
            var boss = Isolate([outline, positive.Rim], negative.Faces, out var bossEdge);
            var hole = Isolate([outline, negative.Rim], positive.Faces, out var holeEdge);
            var bare = Isolate([outline], positive.Faces.Union(negative.Faces).ToHashSet(), out _);
            if (bossEdge < 0 || holeEdge < 0 || bare.Faces.Length != 6 ||
                boss.RoundThroughRectangularFeature(new(new(bossEdge), round.Radius), token, out var bossBand) is not { } bossResult ||
                hole.RoundThroughRectangularFeature(new(new(holeEdge), round.Radius), token, out var holeBand) is not { } holeResult ||
                bossResult.GetFace(bossBand).Loops.Length != 2 || holeResult.GetFace(holeBand).Loops.Length != 2) return null;
            // The negative feature is the material missing from the intact block. Its platform
            // cap lies strictly above the complete intersection with the round inside this footprint.
            var tool = Boolean(bare, hole, BrepBooleanOperation.Difference, cancellationToken: token);
            if (tool._faces.Length != 6 || !tool.IsManifoldSolid || tool.GetMaterialCensus() != (1, 0) ||
                !tool.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid || !tool.CheckOutwardSolid().IsOutward)
                return null;
            var joined = Boolean(bossResult, tool, BrepBooleanOperation.Difference, cancellationToken: token);
            var at = Array.FindIndex(joined._faces, f => f.SurfaceLabel is CylinderFaceLabel);
            if (joined.Faces.Length != 17 || at < 0 || joined._faces[at].Loops is not [_, var one, var two] ||
                !joined.IsManifoldSolid || joined.GetMaterialCensus() != (1, 0) ||
                !joined.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid || !joined.CheckOutwardSolid().IsOutward)
                return null;
            var walls = new HashSet<BrepFaceId>();
            foreach (var loop in new[] { one, two })
            {
                if (joined.GetLoop(loop).Edges is not { Length: 4 } uses) return null;
                foreach (var use in uses)
                {
                    if (joined.GetRadialEdgeUses(use.Edge) is not [var c, var d] || (c.Face.Index == at) == (d.Face.Index == at) ||
                        !walls.Add(c.Face.Index == at ? d.Face : c.Face)) return null;
                }
            }
            var length = GetVertex(guide.EndVertex!.Value).Point.OffsetFrom(GetVertex(guide.StartVertex!.Value).Point).Length;
            var baseVolume = bare.GetVolume(1e-8) - length * round.Radius * round.Radius * (1 - Math.PI / 4);
            var expected = bossResult.GetVolume(1e-8) + holeResult.GetVolume(1e-8) - baseVolume;
            if (!(expected > 0 && Math.Abs(joined.GetVolume(1e-8) - expected) < 1e-9 * expected)) return null;
            band = new(at);
            return joined;
        }
        catch (Exception error) when (error is ArgumentException or InvalidOperationException or NotSupportedException or ArithmeticException)
        {
            return null;
        }

        (BrepLoopId Rim, HashSet<BrepFaceId> Faces, bool Boss, double Min, double Max)? ReadComponent(BrepLoopId rim)
        {
            var boundary = GetLoop(rim).Edges.ToArray().Select(e => e.Edge).ToHashSet();
            var queue = new Queue<BrepFaceId>();
            var component = new HashSet<BrepFaceId>();
            foreach (var edge in boundary)
            {
                if (GetRadialEdgeUses(edge) is not [var u, var v] || (u.Face == a.Face) == (v.Face == a.Face)) return null;
                var wall = u.Face == a.Face ? v.Face : u.Face;
                if (!component.Add(wall)) return null;
                queue.Enqueue(wall);
            }
            var zmin = double.PositiveInfinity;
            var zmax = double.NegativeInfinity;
            var xmin = double.PositiveInfinity;
            var xmax = double.NegativeInfinity;
            while (queue.TryDequeue(out var face))
            {
                token.ThrowIfCancellationRequested();
                foreach (var id in GetFaceEdgeIds(face))
                {
                    var e = GetEdge(id);
                    foreach (var vertex in new[] { e.StartVertex!.Value, e.EndVertex!.Value })
                    {
                        var delta = GetVertex(vertex).Point.OffsetFrom(upper.Point);
                        var z = delta.Dot(upper.FaceNormal);
                        var along = delta.Dot(upper.Tangent);
                        zmin = Math.Min(zmin, z);
                        zmax = Math.Max(zmax, z);
                        xmin = Math.Min(xmin, along);
                        xmax = Math.Max(xmax, along);
                    }
                    if (boundary.Contains(id)) continue;
                    if (GetRadialEdgeUses(id) is not [var u, var v]) return null;
                    var adjacent = u.Face == face ? v.Face : u.Face;
                    if (adjacent == a.Face) return null;
                    if (component.Add(adjacent)) queue.Enqueue(adjacent);
                }
                if (component.Count > 5) return null;
            }
            if (component.Count != 5 || !(zmin >= -margin && zmax > 64 * margin || zmax <= margin && zmin < -64 * margin))
                return null;
            return (rim, component, zmax > 64 * margin, xmin, xmax);
        }

        Brep Isolate(BrepLoopId[] loops, HashSet<BrepFaceId> omit, out int selected)
        {
            var source = (BrepFace[])_faces.Clone();
            source[a.Face.Index] = roof.WithLoops(loops);
            var kept = Enumerable.Range(0, _faces.Length).Select(i => new BrepFaceId(i))
                .Where(id => !omit.Contains(id)).Select(ReadOutwardFaceUse).ToArray();
            var origins = new SupportOffsetLineage();
            var result = CreateFootprintSolid(source, _loops, kept, Tolerance, origins);
            selected = origins.Edges is { } edges ? Array.FindIndex(edges, ids => ids.Length == 1 && ids[0] == round.Edge.Index) : -1;
            return result;
        }
    }
}
