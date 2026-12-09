// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the authored edge midpoint and encroachment criteria from solidcore-tess/src/mesher/shape.rs.

using static TedToolkit.Geometry.Tess.PlanarTriangulation;

namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    private sealed partial class Plan
    {
        private const int MaximumQualityRetryFaces = 4;
        private const int MaximumQualityRetryStations = 4;
        private const int MaximumQualityRetryFaceTriangles = 1_024;
        private const int MaximumQualityRetryDefects = 12;
        private const double QualityRetryRoundoff = 1e-10;
        private const double QualityRetryCrowdClearance = .25;

        internal (Plan Plan, BrepMesh Mesh) BuildQuality()
        {
            var baseline = Build(includeOpenGeometry: true, evaluateNormals: false);
            if (_requestBoundarySplits || _coincident.Count != 0 || _triangleParameters is null ||
                options is not { MaximumEdgeLength: null, MaximumEdgeLengthAt: null, MinimumTriangleAngleRadians: double angle } ||
                !baseline.EdgeSamplingLimits.IsEmpty || !baseline.FaceRefinementLimits.IsEmpty ||
                !baseline.FaceShapingLimits.Any(limit => IsNarrowQualityWall(limit, angle)) ||
                !(body.IsManifoldSolid || qualityWires is { HasClosedFaceBoundary: true }) || !HasCompleteTriangleIncidence())
                return (this, baseline);

            try
            {
                if (StageQualityBoundaryStations(baseline, angle) is not { } staged)
                    return (this, baseline);
                var retry = new Plan(body, options: options, keepTriangleParameters: true, qualityWires: qualityWires)
                {
                    _splitSamples = staged.Stations,
                };
                if (retry.TryBuildQualityRetry() is { } mesh && retry.AcceptQualityBoundaryRetry(baseline, mesh, staged.Faces, angle))
                    return (retry, mesh);
            }
            catch (Exception error) when (IsGeometryRefusal(error))
            {
                // An optional shaping retry cannot replace a complete baseline with a refusal.
            }
            return (this, baseline);
        }

        private BrepMesh? TryBuildQualityRetry()
        {
            try
            {
                return Build(includeOpenGeometry: true, evaluateNormals: false);
            }
            catch (ArgumentException)
            {
                // A new shared station can reach beyond the neighbouring face's chart domain.
                return null;
            }
        }

        private bool IsNarrowQualityWall(BrepFaceShapingLimit limit, double angle) =>
            limit.MinimumAngleRadians + QualityRetryRoundoff < angle &&
            (limit.Reason & FaceShapingLimitReason.NarrowRegion) != 0 &&
            (limit.Reason & FaceShapingLimitReason.BoundaryCorner) == 0 &&
            body.GetFace(new(limit.Face)).Plane is not null;

        private (Dictionary<int, SortedDictionary<double, AdaptiveEdgeSampling.EdgeSample>> Stations, HashSet<int> Faces)?
            StageQualityBoundaryStations(BrepMesh mesh, double angle)
        {
            var candidates = mesh.FaceShapingLimits.Where(limit => IsNarrowQualityWall(limit, angle))
                .Take(MaximumQualityRetryFaces + 1).Select(limit => limit.Face).ToHashSet();
            if (candidates.Count > MaximumQualityRetryFaces)
                return null;

            var stations = new HashSet<EdgeSpan>();
            var admitted = new HashSet<int>();
            var byFace = Enumerable.Range(0, mesh.Triangles.Length).Where(i => candidates.Contains(mesh.Triangles[i].Face))
                .ToLookup(i => mesh.Triangles[i].Face);
            foreach (var face in candidates.Order())
            {
                var indices = byFace[face].Take(MaximumQualityRetryFaceTriangles + 1).ToArray();
                if (indices.Length > MaximumQualityRetryFaceTriangles ||
                    ReadQualityBoundaryStations(mesh, face, indices, angle) is not { } spans)
                    continue;
                stations.UnionWith(spans);
                admitted.Add(face);
            }
            if (stations.Count is 0 or > MaximumQualityRetryStations)
                return null;

            // Rebuild from the authored source with only the admitted stations. Its ordinary
            // contact repair must discover snaps in its own order and retain both edge owners.
            var staged = new Dictionary<int, SortedDictionary<double, AdaptiveEdgeSampling.EdgeSample>>();
            if (!AddSplitSamples(stations.Select(span => new EdgeSplit(span, .5)), exact: false, staged) ||
                staged.Values.Sum(samples => samples.Count) != stations.Count)
                return null;
            return (staged, admitted);
        }

        private EdgeSpan[]? ReadQualityBoundaryStations(BrepMesh mesh, int face, int[] indices, double angle)
        {
            var defects = indices.Where(i => MinimumQualityAngle(mesh.Triangles[i]) + QualityRetryRoundoff < angle)
                .Take(MaximumQualityRetryDefects + 1).ToArray();
            if (defects.Length is 0 or > MaximumQualityRetryDefects ||
                ReadConvexQualityBoundary(mesh, face, indices) is not { } fixedSides)
                return null;

            var neighbours = indices.SelectMany(i => QualitySides(mesh.Triangles[i]).Select(side => (side, i)))
                .ToLookup(item => item.side, item => item.i);
            var fixedVertices = fixedSides.Keys.SelectMany(side => new[] { side.A, side.B }).ToHashSet();
            var corner = new HashSet<EdgeSpan>();
            var separate = new HashSet<EdgeSpan>();
            foreach (var i in defects)
            {
                var triangle = mesh.Triangles[i];
                if (ReadQualityBlocker(mesh, triangle, indices, neighbours, fixedSides) is not { } blocker)
                    continue;
                var a = Position(triangle.A);
                var ab = Position(triangle.B).OffsetFrom(a).Divide(blocker.Longest);
                var ac = Position(triangle.C).OffsetFrom(a).Divide(blocker.Longest);
                var narrow = ab.Cross(ac).Length < options!.ChordTolerance / blocker.Longest;
                var allHeld = fixedVertices.Contains(triangle.A) && fixedVertices.Contains(triangle.B) &&
                    fixedVertices.Contains(triangle.C);
                if (narrow && allHeld && HasTransverseQualityCorner(triangle, blocker.Side, fixedSides, angle))
                    corner.Add(blocker.Span);
                else if (!narrow && !allHeld)
                    separate.Add(blocker.Span);
            }
            return corner.Count == 1 && separate.Count <= 1 ? [.. corner, .. separate] : null;
        }

        private Dictionary<Side, EdgeSpan>? ReadConvexQualityBoundary(BrepMesh mesh, int face, int[] indices)
        {
            var entity = body.GetFace(new(face));
            if (entity.Plane is null || entity.Loops is not [var loop])
                return null;

            var chart = new Dictionary<int, Point2d>();
            foreach (var index in indices)
            {
                var triangle = mesh.Triangles[index];
                var uv = _triangleParameters![index];
                chart.TryAdd(triangle.A, uv.A);
                chart.TryAdd(triangle.B, uv.B);
                chart.TryAdd(triangle.C, uv.C);
            }
            var sides = new Dictionary<Side, EdgeSpan>();
            var ring = new List<Point2d>();
            var count = body.GetLoop(loop).TrimCount;
            for (var trimIndex = 0; trimIndex < count; trimIndex++)
            {
                var trim = body.GetLoopTrim(new(new(face), false), loop, trimIndex);
                if (trim.Edge is not { } id || !IsAffineSegment(body.GetEdge(id).Curve))
                    return null;
                var nodes = mesh.EdgeVertices[id.Index];
                for (var i = 0; i + 1 < nodes.Length; i++)
                {
                    var start = trim.IsReversed ? nodes.Length - 1 - i : i;
                    var end = trim.IsReversed ? start - 1 : start + 1;
                    if (!chart.TryGetValue(nodes[start], out var point) ||
                        !sides.TryAdd(Side.Of(nodes[start], nodes[end]), new(id.Index, Math.Min(start, end))))
                        return null;
                    ring.Add(point);
                }
            }
            if (ring.Count < 3 || ring.Distinct().Count() != ring.Count)
                return null;
            var test = new PlanarPredicates(ring);
            var sense = 0;
            for (var i = 0; i < ring.Count; i++)
            {
                var turn = test.Orientation(i, (i + 1) % ring.Count, (i + 2) % ring.Count);
                if (turn == 0)
                    continue;
                if (sense != 0 && sense != turn)
                    return null;
                sense = turn;
            }
            return sense == 0 ? null : sides;
        }

        private (Side Side, EdgeSpan Span, double Longest)? ReadQualityBlocker(BrepMesh mesh, MeshTriangle triangle,
            int[] indices, ILookup<Side, int> neighbours, Dictionary<Side, EdgeSpan> fixedSides)
        {
            var a = Position(triangle.A);
            var b = Position(triangle.B);
            var c = Position(triangle.C);
            var chord = options!.ChordTolerance;
            if (!TriangleShapeGeometry.TryCircumcenter(a, b, c, chord, out var center, out var radius, out _, out _) ||
                body.GetFace(new(triangle.Face)).Plane is not { } plane ||
                !new SurfaceProjector(plane).TryProject(center, out var projection, radius + chord))
                return null;

            var containing = indices.Where(i => ContainsQualitySite(_triangleParameters![i], projection.Parameters)).ToArray();
            if (containing.Length is 0 or > 2)
                return null;
            var longest = Math.Max(b.OffsetFrom(a).Length, Math.Max(c.OffsetFrom(b).Length, a.OffsetFrom(c).Length));
            var sides = containing.SelectMany(i => QualitySides(mesh.Triangles[i]))
                .SelectMany(side => neighbours[side]).Distinct().SelectMany(i => QualitySides(mesh.Triangles[i])).Distinct().ToArray();
            center = projection.Point;
            if (sides.Any(side => Position(side.A).OffsetFrom(center).Length < QualityRetryCrowdClearance * longest ||
                Position(side.B).OffsetFrom(center).Length < QualityRetryCrowdClearance * longest))
                return null;

            var encroached = sides.Where(side => fixedSides.ContainsKey(side) && EncroachesQualityChord(center, Position(side.A), Position(side.B)))
                .Take(2).ToArray();
            if (encroached is not [var held])
                return null;
            var span = fixedSides[held];
            if (mesh.EdgeFaces[span.Edge] is not [var first, var second] || first == second ||
                !ClearsQualityMidpoint(center, held, span, chord))
                return null;
            return (held, span, longest);
        }

        private bool ClearsQualityMidpoint(Point3d center, Side held, EdgeSpan span, double chord)
        {
            var fractions = _edges[span.Edge].Fractions!;
            var edge = body.GetEdge(new(span.Edge));
            var parameter = edge.Interval.Evaluate(double.Lerp(fractions[span.Start], fractions[span.Start + 1], .5));
            var midpoint = edge.Curve.Evaluate(parameter);
            var a = Position(held.A);
            var b = Position(held.B);
            var rounding = Math.Min(chord * 1e-8, CertifiedGeometry.Gamma(64) * Math.Max(a.MaximumMagnitude, b.MaximumMagnitude));
            return midpoint.OffsetFrom(a.Midpoint(b)).Length <= rounding &&
                Clears(a, midpoint) && Clears(midpoint, b);

            bool Clears(Point3d x, Point3d y) =>
                center.OffsetFrom(x.Midpoint(y)).Length > .5 * y.OffsetFrom(x).Length * (1 + QualityRetryRoundoff);
        }

        private bool HasTransverseQualityCorner(MeshTriangle triangle, Side blocker, Dictionary<Side, EdgeSpan> fixedSides, double angle)
        {
            var constrained = QualitySides(triangle).Where(fixedSides.ContainsKey).ToArray();
            if (constrained is not [var side] || side == blocker)
                return false;
            var opposite = triangle.A != side.A && triangle.A != side.B ? triangle.A :
                triangle.B != side.A && triangle.B != side.B ? triangle.B : triangle.C;
            if (opposite != blocker.A && opposite != blocker.B)
                return false;
            var a = Position(side.B).OffsetFrom(Position(side.A));
            var b = Position(blocker.B).OffsetFrom(Position(blocker.A));
            var chord = options!.ChordTolerance;
            return a.Length > 0 && a.Length < chord && b.Length > 0 && b.Length < chord &&
                Math.Abs(a.Dot(b) / a.Length / b.Length) <= Math.Cos(2 * angle);
        }

        private bool AcceptQualityBoundaryRetry(BrepMesh baseline, BrepMesh mesh, HashSet<int> admitted, double angle)
        {
            if (_coincident.Count != 0 || !mesh.EdgeSamplingLimits.IsEmpty || !mesh.FaceRefinementLimits.IsEmpty ||
                !HasCompleteTriangleIncidence() || !PreservesAuthoredQualitySides(baseline, mesh) ||
                !ReadQualitySharpFaces(baseline).SequenceEqual(ReadQualitySharpFaces(mesh)) ||
                mesh.FaceShapingLimits.Any(limit => admitted.Contains(limit.Face)))
                return false;

            var before = ReadMinimumQualityAngles(baseline);
            var after = ReadMinimumQualityAngles(mesh);
            for (var face = 0; face < after.Length; face++)
            {
                var floor = admitted.Contains(face) ? angle : Math.Min(angle, before[face]);
                if (!(after[face] + QualityRetryRoundoff >= floor))
                    return false;
            }
            return HasOutwardQualityFacets(mesh);
        }

        private double[] ReadMinimumQualityAngles(BrepMesh mesh)
        {
            var angles = Enumerable.Repeat(Math.PI, body.Faces.Length).ToArray();
            foreach (var triangle in mesh.Triangles)
            {
                var a = mesh.Vertices[triangle.A];
                var b = mesh.Vertices[triangle.B];
                var c = mesh.Vertices[triangle.C];
                angles[triangle.Face] = Math.Min(angles[triangle.Face], MinimumQualityAngle(
                    new(a.X, a.Y, a.Z), new(b.X, b.Y, b.Z), new(c.X, c.Y, c.Z)));
            }
            return angles;
        }

        private bool HasOutwardQualityFacets(BrepMesh mesh)
        {
            var evaluated = EvaluateCornerNormals(body, mesh, ReadMeshOrientations(body), _triangleParameters!, options!.ChordTolerance);
            for (var i = 0; i < mesh.Triangles.Length; i++)
            {
                if (evaluated.CornerNormals[i] is not { A: { } a, B: { } b, C: { } c })
                    return false;
                var triangle = mesh.Triangles[i];
                var origin = new RoundedVector3d(Position(triangle.A));
                var first = new RoundedVector3d(Position(triangle.B)) - origin;
                var second = new RoundedVector3d(Position(triangle.C)) - origin;
                var normal = new RoundedVector3d(a) + new RoundedVector3d(b) + new RoundedVector3d(c);
                if (!(first.Cross(second).Dot(normal).Low > 0))
                    return false;
            }
            return true;
        }

        private bool PreservesAuthoredQualitySides(BrepMesh baseline, BrepMesh mesh)
        {
            if (!baseline.UnsampledEdges.SequenceEqual(mesh.UnsampledEdges))
                return false;
            var owners = new Dictionary<Side, (int First, int Last, int FaceBits)>();
            for (var edge = 0; edge < mesh.EdgeVertices.Length; edge++)
            {
                var nodes = mesh.EdgeVertices[edge];
                var faces = mesh.EdgeFaces[edge];
                if (faces.IsEmpty && qualityWires is { HasClosedFaceBoundary: true } && qualityWires.Edges.Contains(edge))
                {
                    var oldNodes = baseline.EdgeVertices[edge];
                    if (!baseline.EdgeFaces[edge].IsEmpty || nodes.Length != oldNodes.Length)
                        return false;
                    for (var i = 0; i < nodes.Length; i++)
                        if (mesh.Vertices[nodes[i]] != baseline.Vertices[oldNodes[i]])
                            return false;
                    continue;
                }
                if (nodes.Length < 2 || faces.Length is < 1 or > 2)
                    return false;
                for (var i = 1; i < nodes.Length; i++)
                    if (!owners.TryAdd(Side.Of(nodes[i - 1], nodes[i]), (faces[0], faces[^1], 0)))
                        return false;
            }
            foreach (var triangle in mesh.Triangles)
                if (!ReadOwner(triangle.A, triangle.B, triangle.Face) ||
                    !ReadOwner(triangle.B, triangle.C, triangle.Face) ||
                    !ReadOwner(triangle.C, triangle.A, triangle.Face))
                    return false;
            // BuildQuality has already certified one triangle in each global direction.
            return owners.Values.All(owner => owner.FaceBits == (owner.First == owner.Last ? 1 : 3));

            bool ReadOwner(int a, int b, int face)
            {
                var side = Side.Of(a, b);
                if (!owners.TryGetValue(side, out var owner))
                    return true;
                var bit = face == owner.First ? 1 : face == owner.Last ? 2 : 0;
                if (bit == 0)
                    return false;
                owners[side] = (owner.First, owner.Last, owner.FaceBits | bit);
                return true;
            }
        }

        private double MinimumQualityAngle(MeshTriangle triangle) =>
            MinimumQualityAngle(Position(triangle.A), Position(triangle.B), Position(triangle.C));

        private static double MinimumQualityAngle(Point3d a, Point3d b, Point3d c) =>
            Math.Min(TriangleShapeGeometry.Angle(a, b, c), Math.Min(TriangleShapeGeometry.Angle(b, c, a), TriangleShapeGeometry.Angle(c, a, b)));

        private static IEnumerable<int> ReadQualitySharpFaces(BrepMesh mesh) => mesh.FaceShapingLimits
            .Where(limit => (limit.Reason & FaceShapingLimitReason.BoundaryCorner) != 0).Select(limit => limit.Face).Order();

        private static Side[] QualitySides(MeshTriangle triangle) =>
            [Side.Of(triangle.A, triangle.B), Side.Of(triangle.B, triangle.C), Side.Of(triangle.C, triangle.A)];

        private static bool EncroachesQualityChord(Point3d point, Point3d a, Point3d b) =>
            point.OffsetFrom(a.Midpoint(b)).Length < .5 * b.OffsetFrom(a).Length;

        private static bool ContainsQualitySite(TriangleParameters triangle, Point2d site)
        {
            var a = triangle.B.OffsetFrom(triangle.A).Cross(site.OffsetFrom(triangle.A));
            var b = triangle.C.OffsetFrom(triangle.B).Cross(site.OffsetFrom(triangle.B));
            var c = triangle.A.OffsetFrom(triangle.C).Cross(site.OffsetFrom(triangle.C));
            return a >= 0 && b >= 0 && c >= 0 || a <= 0 && b <= 0 && c <= 0;
        }
    }
}
