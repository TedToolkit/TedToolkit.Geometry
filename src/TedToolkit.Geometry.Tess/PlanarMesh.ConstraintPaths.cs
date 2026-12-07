// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts constrain_existing in solidcore-tess/src/mesher/cdt.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using static TedToolkit.Geometry.Tess.PlanarTriangulation;

namespace TedToolkit.Geometry.Tess;

/// <summary>A refined planar mesh and the ordered chains of mesh vertices along its constraint paths.</summary>
/// <param name="Mesh">The refined mesh, keeping the original vertex prefix and winding.</param>
/// <param name="Paths">One chain per input path, including intersections inserted on its segments.</param>
public sealed record ConstrainedPlanarMesh(PlanarMesh Mesh, ImmutableArray<ImmutableArray<int>> Paths);

public static partial class PlanarMeshTessellator
{
    /// <summary>Subdivides a triangulated convex chart so each path is embedded as a chain of mesh sides.</summary>
    /// <param name="mesh">The original indexed triangulation in the unit square, with a consistent winding.</param>
    /// <param name="paths">The ordered paths, each with at least two distinct consecutive stations in the unit square.</param>
    /// <param name="result">The refined geometry and path indices on success.</param>
    /// <returns>True when the constraints were embedded, the original sides subdivided, and the covered area retained.</returns>
    /// <remarks>Original vertices keep their slots. Exact coincident sites can share the first corresponding index.
    /// This operation accepts up to 20,000 input stations, including mesh vertices, and bounds refinement work.</remarks>
    /// <exception cref="ArgumentNullException">The mesh is null.</exception>
    public static bool TryConstrainPaths(PlanarMesh mesh, ReadOnlySpan<ImmutableArray<Point2d>> paths,
        [NotNullWhen(true)] out ConstrainedPlanarMesh? result)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        result = null;
        const int maximumInput = 20_000;
        if (mesh.Vertices.IsDefault || mesh.Triangles.IsDefault)
            return false;
        var count = mesh.Vertices.Length;
        if (count is < 3 or > maximumInput || mesh.Triangles.Length is < 1 or > maximumInput * 2)
            return false;
        foreach (var path in paths)
        {
            if (path.IsDefault || path.Length < 2 || path.Length > maximumInput - count)
                return false;
            count += path.Length;
        }
        return new ChartArrangement(mesh).TryBuild(paths, out result);
    }

    private sealed class ChartArrangement(PlanarMesh input)
    {
        private const int MaximumOutput = 100_000;
        private const int MaximumMemberships = 400_000;
        private const int MaximumSweepWork = 20_000_000;
        private const double MachineEpsilon = 2.2204460492503131e-16;
        private const double MinimumCoordinate = 1.793662034335766e-43; // 2^-142 in SolidCore's CDT.
        private readonly ImmutableArray<Point2d>.Builder _vertices = input.Vertices.ToBuilder();
        private readonly Dictionary<Point2d, int> _sites = [];
        private readonly List<Point2d> _points = [];
        private readonly List<int> _outputIndices = [];
        private readonly Dictionary<Side, Member> _segments = [];

        internal bool TryBuild(ReadOnlySpan<ImmutableArray<Point2d>> paths, [NotNullWhen(true)] out ConstrainedPlanarMesh? result)
        {
            result = null;
            var original = new int[input.Vertices.Length];
            for (var i = 0; i < original.Length; i++)
            {
                original[i] = Add(input.Vertices[i], i);
                if (original[i] < 0)
                    return false;
            }
            var originalSiteCount = _points.Count;
            var winding = 0;
            var area = 0d;
            foreach (var (a, b, c) in input.Triangles)
            {
                if ((uint)a >= (uint)original.Length || (uint)b >= (uint)original.Length || (uint)c >= (uint)original.Length)
                    return false;
                var signed = DoubleArea(input.Vertices[a], input.Vertices[b], input.Vertices[c]);
                if (signed == 0)
                    continue;
                var sign = Math.Sign(signed);
                if (winding != 0 && sign != winding)
                    return false;
                winding = sign;
                area += Math.Abs(signed);
                AddSegment(original[a], original[b]).FromTriangles = true;
                AddSegment(original[b], original[c]).FromTriangles = true;
                AddSegment(original[c], original[a]).FromTriangles = true;
            }
            if (winding == 0)
                return false;

            var guides = new (Member Segment, bool Reverse)[paths.Length][];
            for (var i = 0; i < paths.Length; i++)
            {
                var source = paths[i];
                var last = Add(source[0]);
                if (last < 0)
                    return false;
                var guide = new (Member, bool)[source.Length - 1];
                for (var j = 1; j < source.Length; j++)
                {
                    var next = Add(source[j]);
                    if (next < 0 || last == next)
                        return false;
                    guide[j - 1] = (AddSegment(last, next), last > next);
                    last = next;
                }
                guides[i] = guide;
            }
            if (!SplitAtIntersections(originalSiteCount))
                return false;

            var constraints = new HashSet<Side>();
            foreach (var segment in _segments.Values)
            {
                segment.OrderCuts(_points);
                for (var i = 1; i < segment.Nodes.Count; i++)
                    constraints.Add(Side.Of(segment.Nodes[i - 1], segment.Nodes[i]));
            }
            var triangles = TriangulateClipped(_points, constraints.OrderBy(edge => edge.A).ThenBy(edge => edge.B).ToArray(), _ => true);
            if (triangles is null || triangles.Length > 2 * MaximumOutput ||
                !TryReadTriangles(triangles, winding, area, constraints, out var refined))
                return false;
            var chains = ImmutableArray.CreateBuilder<ImmutableArray<int>>(guides.Length);
            var memberships = 0;
            foreach (var path in guides)
            {
                var chain = ImmutableArray.CreateBuilder<int>();
                foreach (var (segment, reverse) in path)
                    for (var i = 0; i < segment.Nodes.Count; i++)
                    {
                        var node = _outputIndices[segment.Nodes[reverse ? segment.Nodes.Count - 1 - i : i]];
                        if (chain.Count != 0 && chain[^1] == node)
                            continue;
                        if (++memberships > MaximumMemberships)
                            return false;
                        chain.Add(node);
                    }
                chains.Add(chain.ToImmutable());
            }
            result = new(new(_vertices.ToImmutable(), refined), chains.MoveToImmutable());
            return true;
        }

        private bool SplitAtIntersections(int originalSiteCount)
        {
            var used = new bool[originalSiteCount];
            var members = new List<Member>(_segments.Count);
            foreach (var member in _segments.Values)
            {
                members.Add(member);
                var (a, b) = (member.Edge.A, member.Edge.B);
                if (a < originalSiteCount)
                    used[a] = true;
                if (b < originalSiteCount)
                    used[b] = true;
            }
            // An unused original site still participates in a retained side it lies on.
            for (var i = 0; i < used.Length; i++)
                if (!used[i])
                    members.Add(new(Side.Of(i, i), _points[i], _points[i]));
            var ordered = members.OrderBy(member => member.Min.X).ThenBy(member => member.Min.Y).ToArray();
            var predicates = new PlanarPredicates(_points);
            var work = MaximumSweepWork;
            for (var i = 0; i < ordered.Length; i++)
            {
                var first = ordered[i];
                var a = first.Edge;
                for (var j = i + 1; j < ordered.Length && ordered[j].Min.X <= first.Max.X; j++)
                {
                    if (--work < 0)
                        return false;
                    var second = ordered[j];
                    if (first.Min.Y > second.Max.Y || second.Min.Y > first.Max.Y)
                        continue;
                    var b = second.Edge;
                    var ab0 = predicates.Orientation(a.A, a.B, b.A);
                    var ab1 = predicates.Orientation(a.A, a.B, b.B);
                    var ba0 = predicates.Orientation(b.A, b.B, a.A);
                    var ba1 = predicates.Orientation(b.A, b.B, a.B);
                    if (ab0 * ab1 < 0 && ba0 * ba1 < 0)
                    {
                        if (first.FromTriangles && second.FromTriangles)
                            return false;
                        var u = _points[a.B].OffsetFrom(_points[a.A]);
                        var v = _points[b.B].OffsetFrom(_points[b.A]);
                        var x = u.X * v.Y;
                        var y = u.Y * v.X;
                        if (Math.Abs(x - y) <= 64 * MachineEpsilon * (Math.Abs(x) + Math.Abs(y)))
                            return false;
                        var crossing = Add(predicates.Intersection(a.A, a.B, b.A, b.B));
                        if (crossing < 0)
                            return false;
                        first.AddCut(crossing);
                        second.AddCut(crossing);
                    }
                    else
                    {
                        if (ab0 == 0 && first.Contains(_points[b.A]))
                            first.AddCut(b.A);
                        if (ab1 == 0 && first.Contains(_points[b.B]))
                            first.AddCut(b.B);
                        if (ba0 == 0 && second.Contains(_points[a.A]))
                            second.AddCut(a.A);
                        if (ba1 == 0 && second.Contains(_points[a.B]))
                            second.AddCut(a.B);
                    }
                }
            }
            return true;
        }

        private bool TryReadTriangles(ChartTriangle[] triangles, int winding, double originalArea,
            HashSet<Side> constraints, out ImmutableArray<PlanarMeshTriangle> result)
        {
            result = default;
            var output = ImmutableArray.CreateBuilder<PlanarMeshTriangle>(triangles.Length);
            var newArea = 0d;
            foreach (var (a, b, c) in triangles)
            {
                var signed = DoubleArea(_points[a], _points[b], _points[c]);
                if (!(signed > 0))
                    return false;
                newArea += signed;
                constraints.Remove(Side.Of(a, b));
                constraints.Remove(Side.Of(b, c));
                constraints.Remove(Side.Of(c, a));
                output.Add(winding > 0 ? new(_outputIndices[a], _outputIndices[b], _outputIndices[c]) :
                    new(_outputIndices[a], _outputIndices[c], _outputIndices[b]));
            }
            if (constraints.Count != 0 || Math.Abs(newArea - originalArea) > 2048 * MachineEpsilon * (input.Triangles.Length + triangles.Length))
                return false;
            result = output.MoveToImmutable();
            return true;
        }

        private Member AddSegment(int from, int to)
        {
            var side = Side.Of(from, to);
            if (_segments.TryGetValue(side, out var member))
                return member;
            member = new(side, _points[side.A], _points[side.B]);
            _segments.Add(side, member);
            return member;
        }

        private int Add(Point2d point, int original = -1)
        {
            if (!IsCoordinateAllowed(point.X) || !IsCoordinateAllowed(point.Y))
                return -1;
            if (_sites.TryGetValue(point, out var id))
                return id;
            if (original < 0)
            {
                if (_vertices.Count == MaximumOutput)
                    return -1;
                original = _vertices.Count;
                _vertices.Add(point);
            }
            id = _points.Count;
            _sites.Add(point, id);
            _points.Add(point);
            _outputIndices.Add(original);
            return id;
        }

        private static bool IsCoordinateAllowed(double value) => value == 0 || value is >= MinimumCoordinate and <= 1;

        private static double DoubleArea(Point2d a, Point2d b, Point2d c)
        {
            var u = b.OffsetFrom(a);
            var v = c.OffsetFrom(a);
            return u.Cross(v);
        }

        private sealed class Member(Side edge, Point2d a, Point2d b)
        {
            private HashSet<int>? _cuts;
            internal Side Edge { get; } = edge;
            internal Point2d Min { get; } = new(Math.Min(a.X, b.X), Math.Min(a.Y, b.Y));
            internal Point2d Max { get; } = new(Math.Max(a.X, b.X), Math.Max(a.Y, b.Y));
            internal bool FromTriangles { get; set; }
            internal List<int> Nodes { get; } = [edge.A, edge.B];

            internal void AddCut(int site)
            {
                if (site != Edge.A && site != Edge.B && (_cuts ??= []).Add(site))
                    Nodes.Add(site);
            }

            internal bool Contains(Point2d point) =>
                point.X >= Min.X && point.X <= Max.X && point.Y >= Min.Y && point.Y <= Max.Y;

            internal void OrderCuts(List<Point2d> points)
            {
                if (Nodes.Count <= 2)
                    return;
                var vector = b.OffsetFrom(a);
                var alongU = Math.Abs(vector.X) >= Math.Abs(vector.Y);
                var direction = Math.Sign(alongU ? vector.X : vector.Y);
                Nodes.Sort((left, right) =>
                {
                    var first = points[left];
                    var second = points[right];
                    return direction * (alongU ? first.X.CompareTo(second.X) : first.Y.CompareTo(second.Y));
                });
            }
        }
    }
}
