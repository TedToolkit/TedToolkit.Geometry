// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the upright prismatic walls continued to a convex band in session/keep_features.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep? RoundThroughRectangularFeature(BrepEdgeRound round, CancellationToken token, out BrepFaceId band)
    {
        band = default;
        if ((_faces.Length, _edges.Length, _vertices.Length, _loops.Length) != (11, 24, 16, 12) ||
            GetMaterialCensus() != (1, 0) || !IsManifoldSolid ||
            _faces.Any(f => ReadJoinPlane(f) is null || f.MassAttribute is not null || f.DraftedSurface is not null ||
                f.NativeScrewProvenance is not null) ||
            _edges.Any(e => e.StartVertex is null || e.EndVertex is null || e.MassAttribute is not null || !IsAffineBooleanEdge(e.Curve)) ||
            _vertices.Any(v => v.MassAttribute is not null) || _loops.Any(l => l.Edges.Length != 4) ||
            GetRadialEdgeUses(round.Edge) is not [var a, var b] || a.LoopIndex != 0 || b.LoopIndex != 0) return null;
        if (GetFace(a.Face).Loops.Length != 2) (a, b) = (b, a);
        var roof = GetFace(a.Face);
        var guide = GetEdge(round.Edge);
        var origin = GetVertex(guide.StartVertex!.Value).Point;
        var end = GetVertex(guide.EndVertex!.Value).Point;
        if (roof.Loops is not [var outer, var rim] || GetFace(b.Face).Loops.Length != 1 ||
            !TryReadChamferFaceSides(a.Face, b.Face, out var upper, out var side) ||
            !TryGetEdgeUseBinormal(a, guide.Interval.Midpoint, upper, out var top, projectWhenTrimMissing: true) ||
            !TryGetEdgeUseBinormal(b, guide.Interval.Midpoint, side, out var flank, projectWhenTrimMissing: true) ||
            top.Binormal.Dot(flank.FaceNormal) > -1 + 1e-12 || flank.Binormal.Dot(top.FaceNormal) > -1 + 1e-12 ||
            !Frame3d.TryCreateFromStep(origin, top.FaceNormal, top.Binormal.Cross(top.FaceNormal), out var frame))
            return null;
        try
        {
            var margin = Math.Max(Tolerance, _edges.Max(e => e.Tolerance));
            margin = Math.Max(margin, Math.Max(_faces.Max(f => f.Tolerance), _vertices.Max(v => v.Tolerance)));
            var precision = Math.Max(1e-12, CertifiedGeometry.Gamma(128) * _vertices.Max(v => v.Point.MaximumMagnitude));
            var radius = round.Radius;
            if (!(precision < 1e-8 && radius > 64 * margin) ||
                !CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid || !CheckOutwardSolid().IsOutward) return null;
            var rimIds = GetLoop(rim).Edges.ToArray().Select(e => GetEdge(e.Edge).StartVertex!.Value)
                .Concat(GetLoop(rim).Edges.ToArray().Select(e => GetEdge(e.Edge).EndVertex!.Value)).ToHashSet();
            if (rimIds.Count != 4) return null;
            var points = rimIds.Select(id => frame.ToLocal(GetVertex(id).Point)).ToArray();
            var xmin = points.Min(p => p.X);
            var xmax = points.Max(p => p.X);
            var ymin = points.Min(p => p.Y);
            var ymax = points.Max(p => p.Y);
            var guideX = frame.ToLocal(end).X;
            var astride = ymax > radius + margin;
            if (!(xmin > Math.Min(0, guideX) + margin && xmax < Math.Max(0, guideX) - margin &&
                ymin > margin && ymin < radius - margin && (ymax < radius - margin || astride) &&
                xmax - xmin > 64 * margin && ymax - ymin > 64 * margin))
                return null;
            var mask = 0;
            foreach (var p in points)
            {
                if (Math.Abs(p.Z) > precision ||
                    Math.Min(Math.Abs(p.X - xmin), Math.Abs(p.X - xmax)) > precision ||
                    Math.Min(Math.Abs(p.Y - ymin), Math.Abs(p.Y - ymax)) > precision) return null;
                mask |= 1 << ((Math.Abs(p.X - xmin) <= precision ? 0 : 1) + (Math.Abs(p.Y - ymin) <= precision ? 0 : 2));
            }
            if (mask != 15) return null;
            foreach (var use in GetLoop(rim).Edges)
            {
                var e = GetEdge(use.Edge);
                var p = frame.ToLocal(GetVertex(e.StartVertex!.Value).Point);
                var q = frame.ToLocal(GetVertex(e.EndVertex!.Value).Point);
                if ((Math.Abs(p.X - q.X) <= precision) == (Math.Abs(p.Y - q.Y) <= precision)) return null;
            }
            var tips = new HashSet<BrepVertexId>();
            double? height = null;
            foreach (var e in _edges)
            {
                var from = e.StartVertex!.Value;
                var to = e.EndVertex!.Value;
                if (rimIds.Contains(from) == rimIds.Contains(to)) continue;
                if (rimIds.Contains(to)) (from, to) = (to, from);
                var here = frame.ToLocal(GetVertex(from).Point);
                var tip = frame.ToLocal(GetVertex(to).Point);
                if (!tips.Add(to) || Math.Abs(tip.X - here.X) > precision || Math.Abs(tip.Y - here.Y) > precision ||
                    height is { } previous && Math.Abs(tip.Z - previous) > precision) return null;
                height = tip.Z;
            }
            var lowBand = Math.Sqrt(ymin * (2 * radius - ymin)) - radius;
            if (tips.Count != 4 || height is not { } h || !(h > 64 * margin || h < lowBand - 64 * margin) ||
                (astride && h > 0)) return null;
            var featureVertices = rimIds.Concat(tips).ToHashSet();
            var outside = new List<BrepFaceUse>();
            var featurePlanes = new HashSet<int>();
            for (var i = 0; i < _faces.Length; ++i)
            {
                var id = new BrepFaceId(i);
                var edgeIds = GetFaceEdgeIds(id);
                var corners = edgeIds.SelectMany(e => new[] { GetEdge(e).StartVertex!.Value, GetEdge(e).EndVertex!.Value })
                    .Distinct().ToArray();
                if (id == a.Face || !corners.Any(featureVertices.Contains))
                {
                    outside.Add(ReadOutwardFaceUse(id));
                    continue;
                }
                if (corners.Length != 4 || !corners.All(featureVertices.Contains)) return null;
                var facePoints = corners.Select(v => frame.ToLocal(GetVertex(v).Point)).ToArray();
                var pane = facePoints.All(p => Math.Abs(p.X - xmin) <= precision) ? 0 :
                    facePoints.All(p => Math.Abs(p.X - xmax) <= precision) ? 1 :
                    facePoints.All(p => Math.Abs(p.Y - ymin) <= precision) ? 2 :
                    facePoints.All(p => Math.Abs(p.Y - ymax) <= precision) ? 3 :
                    facePoints.All(p => Math.Abs(p.Z - h) <= precision) ? 4 : -1;
                if (pane < 0 || !featurePlanes.Add(pane)) return null;
            }
            if (outside.Count != 6 || featurePlanes.Count != 5) return null;
            var stockFaces = (BrepFace[])_faces.Clone();
            stockFaces[a.Face.Index] = roof.WithLoops([outer]);
            var origins = new SupportOffsetLineage();
            var bare = CreateFootprintSolid(stockFaces, _loops, outside.ToArray(), Tolerance, origins);
            if (origins.Edges is not { } edgeSources) return null;
            var selected = Array.FindIndex(edgeSources, ids => ids.Length == 1 && ids[0] == round.Edge.Index);
            if (selected < 0 || !ExactRoundBuilder.TryRoundSelectedBoxEdges(bare, [new(new(selected), radius)],
                out var skin, out _, 1e-8, token)) return null;
            // Stop the tool inside the stock, below every contact on the near edge of its footprint.
            // The blind tool keeps its authored floor and reaches above the skin.
            var boss = h > 0;
            var z0 = boss ? (lowBand - radius) / 2 : h;
            var z1 = boss ? h : radius / 2;
            var toolFrame = frame.Translate(frame.ToWorld(new Vector3d(xmin, ymin, z0)));
            var tool = BrepPrimitives.CreateBox(toolFrame, xmax - xmin, ymax - ymin, z1 - z0);
            var joined = Boolean(skin, tool, boss ? BrepBooleanOperation.Union : BrepBooleanOperation.Difference, cancellationToken: token);
            var idBand = Array.FindIndex(joined._faces, f => f.SurfaceLabel is CylinderFaceLabel);
            if (joined._faces.Length != 12 || idBand < 0 || joined._faces[idBand].Loops.Length != (astride ? 1 : 2) ||
                (!astride && joined.GetLoop(joined._faces[idBand].Loops[1]).Edges.Length != 4) ||
                joined.GetMaterialCensus() != (1, 0) || !joined.IsManifoldSolid ||
                !joined.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid || !joined.CheckOutwardSolid().IsOutward)
                return null;
            if (astride && !joined.HasAstridePocketCreases(new(idBand), frame, Math.Min(0, guideX), xmin, xmax,
                    ymin, ymax, radius, margin)) return null;
            // The integral of the round's cut depth over the rectangular footprint is the
            // material left underneath the extended boss, or the void already cut in the blind hole.
            double Integral(double y)
            {
                var t = y - radius;
                return radius * y - (t * Math.Sqrt(y * (2 * radius - y)) + radius * radius * Math.Asin(t / radius)) / 2;
            }
            var column = (xmax - xmin) * (Integral(Math.Min(ymax, radius)) - Integral(ymin));
            var expected = GetVolume(1e-8) - Math.Abs(guideX) * radius * radius * (1 - Math.PI / 4) + column;
            if (!(expected > 0 && column > 1e-8 * expected && Math.Abs(joined.GetVolume(1e-8) - expected) < 1e-9 * expected)) return null;
            band = new(idBand);
            return joined;
        }
        catch (Exception error) when (error is ArgumentException or InvalidOperationException or NotSupportedException or ArithmeticException)
        {
            return null;
        }
    }

    private bool HasAstridePocketCreases(BrepFaceId band, Frame3d frame, double guideMin, double xmin,
        double xmax, double ymin, double ymax, double radius, double tolerance)
    {
        var lowY = (ymin + radius) / 2;
        var highY = (radius + ymax) / 2;
        var middleX = (xmin + xmax) / 2;
        var topProbe = frame.ToWorld(new Point3d((guideMin + xmin) / 2, highY, 0));
        if (FindFace(topProbe, tolerance) is not { } roof || roof == band || ReadJoinPlane(GetFace(roof)) is null)
            return false;
        var left = Neighbor(roof, xmin, highY, 0);
        var right = Neighbor(roof, xmax, highY, 0);
        var back = Neighbor(roof, middleX, ymax, 0);
        var front = Neighbor(band, middleX, ymin, Height(ymin));
        return left.HasValue && right.HasValue && front.HasValue && back.HasValue &&
            new[] { left, right, front, back }.Distinct().Count() == 4 &&
            Neighbor(band, xmin, lowY, Height(lowY)) == left &&
            Neighbor(band, xmax, lowY, Height(lowY)) == right;

        double Height(double y) => Math.Sqrt(y * (2 * radius - y)) - radius;
        BrepFaceId? Neighbor(BrepFaceId support, double x, double y, double z)
        {
            var p = frame.ToWorld(new Point3d(x, y, z));
            if (ClosestEdgeTo(p) is not { Edge: { } edge } nearest || nearest.Distance > tolerance ||
                GetRadialEdgeUses(edge) is not [var a, var b] ||
                (a.Face == support) == (b.Face == support)) return null;
            return a.Face == support ? b.Face : a.Face;
        }
    }
}
