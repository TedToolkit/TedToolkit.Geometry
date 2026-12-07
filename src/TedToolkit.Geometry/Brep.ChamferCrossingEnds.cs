// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the convex planar crossing ends in solidcore/src/blend/blend_corner/crossing_ends.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private const double CrossingEndAngularRoundoff = 1.5e-14;

    internal bool TryInsertCrossingEndChamfers(ReadOnlySpan<BrepEdgeId> selected, double setback,
        [NotNullWhen(true)] out Brep? chamfered, out IReadOnlyList<BrepFaceId> chamferFaces,
        double tolerance, CancellationToken cancellationToken)
    {
        chamfered = null;
        chamferFaces = [];
        cancellationToken.ThrowIfCancellationRequested();
        if (selected.Length is not (2 or 4) || setback <= tolerance || !CanRebuildPlanarChamferCorner() ||
            CheckTopology(cancellationToken).Length != 0)
            return false;

        try
        {
            var (origin, resolution) = ReadPlanarCellFrame(setback, tolerance);
            var source = ReadPlanarFaceSupports(new bool[_faces.Length], origin, resolution, cancellationToken);
            var charts = new PlanarSurface3d?[_faces.Length + selected.Length];
            for (var i = 0; i < _faces.Length; i++)
            {
                var face = _faces[i];
                var chart = ReadJoinPlane(face) ?? SurfaceParameterCurves.TryReadAffinePatch(face.NurbsForm, CrossingEndAngularRoundoff);
                if (chart is null || Math.Abs(chart.Normal.Dot(source[i].Normal)) < 1 - CrossingEndAngularRoundoff)
                    return false;
                foreach (var control in face.Surface.ControlPoints)
                    if (!(Math.Abs(source[i].Normal.Dot(control.OffsetFrom(origin)) - source[i].Level) <= resolution))
                        return false;
                charts[i] = chart;
            }
            if (!IsConvexCell(source, origin, resolution, cancellationToken) ||
                !TryReadCrossingEndPicks(selected, source, origin, setback, resolution, cancellationToken,
                    out var common, out var picks, out var ends) ||
                !TryReadCrossingEndJoins(common, picks, ends, origin, setback, resolution, cancellationToken, out var joins) ||
                !KeepsCrossingEndFeatures(picks, ends, origin, resolution, tolerance, cancellationToken) ||
                !CertifyPlanarChamferCorner(this, tolerance, cancellationToken))
                return false;

            // These chamfers are material-side plane cuts. Intersecting them together gives
            // the same convex cell as either admissible ordering of the native two passes.
            PlanarCellSupport[] planes = [.. source, .. picks.Select(pick => pick.Bevel)];
            var emitted = new List<int>(planes.Length);
            var result = BrepPrimitives.BuildPlanarCell(planes, origin, 0, tolerance, resolution,
                cancellationToken, emitted, charts);
            if (emitted.Count != planes.Length || result.GetMaterialCensus() != (1, 0) ||
                !KeepsCrossingEndJoins(result, common, joins, ends, tolerance, cancellationToken) ||
                !CertifyPlanarChamferCorner(result, tolerance, cancellationToken))
                return false;

            for (var i = 0; i < _faces.Length; i++)
                result._faces[i] = result._faces[i].WithMassAttribute(_faces[i].MassAttribute);
            chamferFaces = Array.AsReadOnly(Enumerable.Range(_faces.Length, selected.Length).Select(i => new BrepFaceId(i)).ToArray());
            chamfered = result;
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private bool TryReadCrossingEndPicks(ReadOnlySpan<BrepEdgeId> selected, PlanarCellSupport[] source, Point3d origin,
        double setback, double resolution, CancellationToken cancellationToken, out BrepFaceId common,
        out CrossingEndPick[] picks, out Dictionary<BrepVertexId, int> ends)
    {
        common = default;
        picks = new CrossingEndPick[selected.Length];
        ends = new Dictionary<BrepVertexId, int>(2 * selected.Length);
        var first = GetRadialEdgeUses(selected[0]);
        if (first.Length != 2 || first[0].Face == first[1].Face)
            return false;
        var a = first[0].Face;
        var b = first[1].Face;
        var sharesA = true;
        var sharesB = true;
        foreach (var id in selected)
        {
            var radial = GetRadialEdgeUses(id);
            if (radial.Length != 2 || radial[0].Face == radial[1].Face)
                return false;
            sharesA &= radial[0].Face == a || radial[1].Face == a;
            sharesB &= radial[0].Face == b || radial[1].Face == b;
        }
        if (sharesA == sharesB)
            return false;
        common = sharesA ? a : b;
        var support = source[common.Index];
        var sides = new HashSet<BrepFaceId>();
        for (var i = 0; i < selected.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = selected[i];
            if (!TryReadCrossingEndLine(GetEdge(id), origin, resolution, out var line) ||
                !ends.TryAdd(line.StartVertex, i) || !ends.TryAdd(line.EndVertex, i))
                return false;
            var radial = GetRadialEdgeUses(id);
            var side = radial[0].Face == common ? radial[1].Face : radial[0].Face;
            if (!sides.Add(side) || !TryReadCrossingEndBevel(line, support, source[side.Index], setback, resolution,
                    out var inward, out var bevel))
                return false;
            picks[i] = new(line, inward, bevel);
        }
        return true;
    }

    private bool TryReadCrossingEndLine(BrepEdge edge, Point3d origin, double resolution, out CrossingEndLine line)
    {
        line = default;
        if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end ||
            !IsAffineBooleanEdge(edge.Curve) || !(edge.Interval.Length > 0))
            return false;
        var a = GetVertex(start).Point;
        var b = GetVertex(end).Point;
        var chord = b.OffsetFrom(a);
        var length = chord.Length;
        if (!(length > resolution && double.IsFinite(length) && chord.TryNormalizeDirection(out var direction)) ||
            !(edge.Curve.Evaluate(edge.Interval.Min).OffsetFrom(a).Length <= resolution) ||
            !(edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left).OffsetFrom(b).Length <= resolution))
            return false;
        line = new(start, end, a.OffsetFrom(origin), b.OffsetFrom(origin), direction, length);
        return true;
    }

    private static bool TryReadCrossingEndBevel(CrossingEndLine line, PlanarCellSupport common, PlanarCellSupport side,
        double setback, double resolution, out Vector3d inward, out PlanarCellSupport bevel)
    {
        inward = default;
        bevel = default;
        var cosine = common.Normal.Dot(side.Normal);
        if (!common.Normal.Scale(cosine).Subtract(side.Normal).TryNormalizeDirection(out inward) ||
            !side.Normal.Scale(cosine).Subtract(common.Normal).TryNormalizeDirection(out var sideInward) ||
            !common.Normal.Add(side.Normal).TryNormalizeDirection(out var normal) ||
            Math.Abs(normal.Dot(line.Direction)) > CrossingEndAngularRoundoff)
            return false;

        var commonRail = normal.Dot(line.Start.Add(inward.Scale(setback)));
        var sideRail = normal.Dot(line.Start.Add(sideInward.Scale(setback)));
        var level = double.Lerp(commonRail, sideRail, .5);
        if (!(Math.Abs(commonRail - sideRail) <= resolution &&
              normal.Dot(line.Start) - level > resolution && normal.Dot(line.End) - level > resolution))
            return false;
        bevel = new(normal, level, true);
        return true;
    }

    private bool TryReadCrossingEndJoins(BrepFaceId common, CrossingEndPick[] picks, Dictionary<BrepVertexId, int> ends,
        Point3d origin, double setback, double resolution, CancellationToken cancellationToken,
        out Dictionary<(int First, int Second), BrepFaceId> joins)
    {
        joins = [];
        var degree = new int[_vertices.Length];
        foreach (var edge in _edges)
        {
            if (edge.StartVertex is { } start)
                degree[start.Index]++;
            if (edge.EndVertex is { } end)
                degree[end.Index]++;
        }
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = _edges[i];
            if (edge.StartVertex is not { } a || edge.EndVertex is not { } b ||
                !ends.TryGetValue(a, out var first) || !ends.TryGetValue(b, out var second) || first == second)
                continue;
            var radial = GetRadialEdgeUses(new(i));
            if (radial.Length != 2 || (radial[0].Face != common && radial[1].Face != common))
                continue;
            var across = radial[0].Face == common ? radial[1].Face : radial[0].Face;
            var connectorVector = ReadCrossingEndVector(a, b);
            var connectorLength = connectorVector.ScaledLength();
            if (across == common || degree[a.Index] != 3 || degree[b.Index] != 3 ||
                !TryReadCrossingEndLine(edge, origin, resolution, out var connector) ||
                !TryReadCrossingEndReach(picks[first], a, connector.Direction, connectorVector, connectorLength,
                    setback, out var directionA, out var reachA) ||
                !TryReadCrossingEndReach(picks[second], b, connector.Direction.Scale(-1), connectorVector, connectorLength,
                    setback, out var directionB, out var reachB))
                return false;

            var overlap = reachA.TightAdd(reachB).TightSubtract(connectorLength);
            if (overlap.High <= Tolerance)
                continue;
            // Only certified overlaps participate in the crossing graph. Parallel or converging bands are not local cuts.
            if (!(overlap.Low > Tolerance + resolution) || !(directionA.Dot(picks[second].Inward) > CrossingEndAngularRoundoff) ||
                !(directionB.Dot(picks[first].Inward) > CrossingEndAngularRoundoff) || !joins.TryAdd(Ordered(first, second), across))
                return false;
        }
        return joins.Count != 0 && CanSeparateCrossingEndPasses(picks.Length, joins.Keys);
    }

    private bool TryReadCrossingEndReach(CrossingEndPick pick, BrepVertexId vertex, Vector3d connector,
        RoundedVector3d connectorVector, RoundedInterval connectorLength, double setback,
        out Vector3d direction, out RoundedInterval reach)
    {
        direction = pick.Line.StartVertex == vertex ? pick.Line.Direction : pick.Line.Direction.Scale(-1);
        var across = connector.Subtract(direction.Scale(connector.Dot(direction)));
        var pickVector = ReadCrossingEndVector(pick.Line.StartVertex, pick.Line.EndVertex);
        var sine = pickVector.Cross(connectorVector).ScaledLength()
            .TightDivide(pickVector.ScaledLength().TightMultiply(connectorLength));
        reach = default;
        if (!(sine.IsFinite && sine.Low > CrossingEndAngularRoundoff && across.Dot(pick.Inward) > CrossingEndAngularRoundoff))
            return false;
        reach = ((RoundedInterval)setback).TightDivide(sine);
        return reach.IsFinite;
    }

    private RoundedVector3d ReadCrossingEndVector(BrepVertexId start, BrepVertexId end) =>
        new RoundedVector3d(GetVertex(end).Point) - new RoundedVector3d(GetVertex(start).Point);

    private static bool CanSeparateCrossingEndPasses(int count, IEnumerable<(int First, int Second)> joins)
    {
        Span<int> colors = stackalloc int[count];
        colors.Clear();
        var pending = new Queue<int>();
        for (var start = 0; start < count; start++)
        {
            if (colors[start] != 0)
                continue;
            colors[start] = 1;
            pending.Enqueue(start);
            while (pending.TryDequeue(out var current))
            {
                foreach (var (a, b) in joins)
                {
                    var other = a == current ? b : b == current ? a : -1;
                    if (other < 0)
                        continue;
                    if (colors[other] == colors[current])
                        return false;
                    if (colors[other] != 0)
                        continue;
                    colors[other] = -colors[current];
                    pending.Enqueue(other);
                }
            }
        }
        return true;
    }

    private bool KeepsCrossingEndFeatures(CrossingEndPick[] picks, Dictionary<BrepVertexId, int> ends,
        Point3d origin, double resolution, double tolerance, CancellationToken cancellationToken)
    {
        for (var i = 0; i < _vertices.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (ends.ContainsKey(new(i)))
                continue;
            var point = _vertices[i].Point.OffsetFrom(origin);
            if (picks.Any(pick => !(pick.Bevel.Normal.Dot(point) < pick.Bevel.Level - resolution)))
                return false;
        }
        for (var i = 0; i < picks.Length; i++)
        {
            // Keep a positive interval of each pick available even if all other cuts are made first.
            var line = picks[i].Line;
            var min = 0d;
            var max = 1d;
            for (var j = 0; j < picks.Length; j++)
            {
                if (i == j)
                    continue;
                var bevel = picks[j].Bevel;
                var first = bevel.Normal.Dot(line.Start) - bevel.Level + resolution;
                var last = bevel.Normal.Dot(line.End) - bevel.Level + resolution;
                if (first > 0 && last > 0)
                    return false;
                if (first > 0)
                    min = Math.Max(min, first / (first - last));
                if (last > 0)
                    max = Math.Min(max, first / (first - last));
            }
            if (!((max - min) * line.Length > tolerance))
                return false;
        }
        return true;
    }

    private bool KeepsCrossingEndJoins(Brep result, BrepFaceId common, Dictionary<(int First, int Second), BrepFaceId> joins,
        Dictionary<BrepVertexId, int> ends, double tolerance, CancellationToken cancellationToken)
    {
        var commonVertices = result.GetFaceBoundary(result.GetFace(common)).Vertices;
        for (var i = 0; i < result._edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var radial = result.GetRadialEdgeUses(new(i));
            if (radial.Length != 2 || radial[0].Face.Index < _faces.Length || radial[1].Face.Index < _faces.Length)
                continue;
            var pair = Ordered(radial[0].Face.Index - _faces.Length, radial[1].Face.Index - _faces.Length);
            var edge = result._edges[i];
            if (!joins.Remove(pair, out var across) || edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
                !(result.GetVertex(start).Point.OffsetFrom(result.GetVertex(end).Point).Length > tolerance))
                return false;
            var acrossVertices = result.GetFaceBoundary(result.GetFace(across)).Vertices;
            if (!(commonVertices.Contains(start) && acrossVertices.Contains(end) ||
                  commonVertices.Contains(end) && acrossVertices.Contains(start)))
                return false;
        }
        if (joins.Count != 0)
            return false;
        for (var i = 0; i < _vertices.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!ends.ContainsKey(new(i)) && !result._vertices.Any(point =>
                    point.Point.OffsetFrom(_vertices[i].Point).Length <= tolerance))
                return false;
        }
        return true;
    }

    private static (int First, int Second) Ordered(int a, int b) => a < b ? (a, b) : (b, a);

    private readonly record struct CrossingEndLine(BrepVertexId StartVertex, BrepVertexId EndVertex, Vector3d Start,
        Vector3d End, Vector3d Direction, double Length);

    private readonly record struct CrossingEndPick(CrossingEndLine Line, Vector3d Inward, PlanarCellSupport Bevel);
}
