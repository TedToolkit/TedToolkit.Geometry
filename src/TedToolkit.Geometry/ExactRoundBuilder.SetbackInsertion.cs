// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the setback patch registration and local stitching in SolidCore's blend/blend_corner/setback.rs
// and blend/fillet_executive/session/insertion.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Represents the faces of a marked setback corner patch.</summary>
/// <param name="SourceCorner">The corner vertex ID in the input solid.</param>
/// <param name="PatchFaces">The fill face IDs in result face order.</param>
public readonly record struct BrepSetbackPatchReport(BrepVertexId SourceCorner, ImmutableArray<BrepFaceId> PatchFaces);

public static partial class ExactRoundBuilder
{
    /// <summary>Inserts a G1 setback fill and its retained rounds at a planar corner of a closed solid.</summary>
    /// <param name="body">The input solid, with one material shell and its matching exterior shell.</param>
    /// <param name="corner">The vertex from this snapshot where the selected edges meet.</param>
    /// <param name="rounds">The complete set of incident edges and their constant radii.</param>
    /// <param name="setback">The positive distance along each selected edge to its round end, in model units.</param>
    /// <param name="rounded">The stitched solid on success.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for the fill and its joins.</param>
    /// <returns>True if the prepared fill, retained rounds, and edited host faces form a closed solid.</returns>
    /// <remarks>The edited faces have convex planar boundaries. Each selected edge is straight and terminates on a
    /// planar end face where the section fits between two surviving straight edges.</remarks>
    /// <exception cref="ArgumentNullException">The input solid is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The vertex, an edge, a radius, the setback, or the tolerance is invalid.</exception>
    public static bool TryInsertPlanarSetback(Brep body, BrepVertexId corner, ReadOnlySpan<BrepEdgeRound> rounds,
        double setback, [NotNullWhen(true)] out Brep? rounded, double tolerance = 1e-8) =>
        TryInsertPlanarSetbackCore(body, corner, rounds, setback, out rounded, out _, tolerance);

    /// <summary>Inserts a G1 planar setback and optionally reports the faces of its fill.</summary>
    /// <param name="body">The input solid, with one material shell and its matching exterior shell.</param>
    /// <param name="corner">The input vertex where the selected edges meet.</param>
    /// <param name="rounds">The complete set of incident edges and their constant radii.</param>
    /// <param name="setback">The positive distance along each selected edge to its round end, in model units.</param>
    /// <param name="rounded">The stitched solid on success, or <see langword="null"/> on refusal.</param>
    /// <param name="patchReport">The fill faces in the result and the input corner when marking is enabled and construction succeeds.
    /// Otherwise <see langword="null"/>.</param>
    /// <param name="markCornerPatches">Whether to report the fill faces. The default is false.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for the fill and its joins.</param>
    /// <returns>True if the fill, retained rounds, and edited host faces form a closed solid.</returns>
    /// <remarks>Marking reports transient face IDs and has no effect on the constructed solid.</remarks>
    /// <exception cref="ArgumentNullException">The input solid is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The vertex, an edge, a radius, the setback, or the tolerance is invalid.</exception>
    public static bool TryInsertPlanarSetback(Brep body, BrepVertexId corner, ReadOnlySpan<BrepEdgeRound> rounds,
        double setback, [NotNullWhen(true)] out Brep? rounded, out BrepSetbackPatchReport? patchReport,
        bool markCornerPatches = false, double tolerance = 1e-8) =>
        TryInsertPlanarSetbackCore(body, corner, rounds, setback, out rounded, out patchReport, tolerance, markCornerPatches);

    /// <summary>Chooses distances for a certified G1 setback and inserts it at a planar corner of a closed solid.</summary>
    /// <param name="body">The input solid, with one material shell and its matching exterior shell.</param>
    /// <param name="corner">The vertex from this snapshot where the selected edges meet.</param>
    /// <param name="rounds">The complete set of incident edges and their constant radii.</param>
    /// <param name="rounded">The stitched solid on success.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for the fill and its joins.</param>
    /// <returns>True if a feasible setback certifies and the edited faces form a closed solid.</returns>
    /// <remarks>Each setback starts at the default for its edge and can grow by a common factor up to two, subject
    /// to the available room on that edge. The selected edges and edited host boundaries must be straight and planar
    /// as in the overload with a supplied distance.</remarks>
    /// <exception cref="ArgumentNullException">The input solid is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The vertex, an edge, a radius, or the tolerance is invalid.</exception>
    public static bool TryInsertPlanarSetback(Brep body, BrepVertexId corner, ReadOnlySpan<BrepEdgeRound> rounds,
        [NotNullWhen(true)] out Brep? rounded, double tolerance = 1e-8) =>
        TryInsertPlanarSetbackCore(body, corner, rounds, null, out rounded, out _, tolerance);

    /// <summary>Inserts a curvature-continuous setback fill and retained rounds at a planar corner.</summary>
    /// <param name="body">The input solid, with one material shell and its matching exterior shell.</param>
    /// <param name="corner">The vertex from this snapshot where the selected edges meet.</param>
    /// <param name="rounds">The complete set of incident straight edges, all convex or all concave, and their constant radii.</param>
    /// <param name="setback">The positive distance along each selected edge to its round end, in model units.</param>
    /// <param name="rounded">The stitched solid on success.</param>
    /// <param name="thumbweight">The finite section shape weight below one, or null to preserve the area of the circular section.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for the fill and its joins.</param>
    /// <returns>True if the G2 fill, retained rounds, and edited host faces form a certified closed solid.</returns>
    /// <remarks>The edited faces have convex planar boundaries. Each selected edge terminates on a planar end face
    /// where the round section fits between two surviving straight edges.</remarks>
    /// <exception cref="ArgumentNullException">The input solid is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A vertex, edge, radius, setback, shape weight, or tolerance is invalid.</exception>
    public static bool TryInsertPlanarG2Setback(Brep body, BrepVertexId corner, ReadOnlySpan<BrepEdgeRound> rounds,
        double setback, [NotNullWhen(true)] out Brep? rounded, double? thumbweight = null, double tolerance = 1e-8) =>
        TryInsertPlanarSetbackCore(body, corner, rounds, setback, out rounded, out _, tolerance, order: 2, thumbweight: thumbweight);

    /// <summary>Uses the per-edge rule distances to insert a curvature-continuous setback fill at a planar corner.</summary>
    /// <param name="body">The input solid, with one material shell and its matching exterior shell.</param>
    /// <param name="corner">The vertex from this snapshot where the selected edges meet.</param>
    /// <param name="rounds">The complete set of incident straight edges, all convex or all concave, and their constant radii.</param>
    /// <param name="rounded">The stitched solid on success.</param>
    /// <param name="thumbweight">The finite section shape weight below one, or null to preserve the area of the circular section.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for the fill and its joins.</param>
    /// <returns>True if the rule distances fit and the result forms a certified closed solid.</returns>
    /// <remarks>The rule distances leave a quarter radius of room on each edge. The same planar boundary and end
    /// face constraints apply as for an explicit setback distance.</remarks>
    /// <exception cref="ArgumentNullException">The input solid is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A vertex, edge, radius, shape weight, or tolerance is invalid.</exception>
    public static bool TryInsertPlanarG2Setback(Brep body, BrepVertexId corner, ReadOnlySpan<BrepEdgeRound> rounds,
        [NotNullWhen(true)] out Brep? rounded, double? thumbweight = null, double tolerance = 1e-8) =>
        TryInsertPlanarSetbackCore(body, corner, rounds, null, out rounded, out _, tolerance, order: 2, thumbweight: thumbweight);

    /// <summary>Inserts a G2 setback that eases the retained circular rounds into their flat-contact sections.</summary>
    /// <param name="body">The input solid, with one material shell and its matching exterior shell.</param>
    /// <param name="corner">The vertex from this snapshot where the selected edges meet.</param>
    /// <param name="rounds">The complete set of incident straight edges, all convex or all concave, and their constant radii.</param>
    /// <param name="setback">The positive distance from the corner to each retained round's near end.</param>
    /// <param name="easeLength">The positive distance from the near end to the start of the transition into the G2 section.</param>
    /// <param name="rounded">The stitched solid on success.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for the fill and its joins.</param>
    /// <returns>True if the transitions fit and the edited faces form a certified closed solid.</returns>
    /// <remarks>The transition ends at the setback in an order-two section with shape weight zero. The
    /// selected straight edges, edited planar faces, and end faces follow the constraints of the G2 setback.</remarks>
    /// <exception cref="ArgumentNullException">The input solid is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A vertex, edge, radius, distance, or tolerance is invalid.</exception>
    public static bool TryInsertPlanarEasedSetback(Brep body, BrepVertexId corner, ReadOnlySpan<BrepEdgeRound> rounds,
        double setback, double easeLength, [NotNullWhen(true)] out Brep? rounded, double tolerance = 1e-8)
    {
        ArgumentNullException.ThrowIfNull(body);
        if (!(easeLength > 0 && double.IsFinite(easeLength)))
            throw new ArgumentOutOfRangeException(nameof(easeLength));
        return TryInsertPlanarSetbackCore(body, corner, rounds, setback, out rounded, out _, tolerance,
            order: 2, thumbweight: 0, easeLength: easeLength);
    }

    private static bool TryInsertPlanarSetbackCore(Brep body, BrepVertexId corner, ReadOnlySpan<BrepEdgeRound> rounds,
        double? setback, [NotNullWhen(true)] out Brep? rounded, out BrepSetbackPatchReport? patchReport, double tolerance,
        bool markCornerPatches = false, int order = 1, double? thumbweight = null, double easeLength = 0)
    {
        ArgumentNullException.ThrowIfNull(body);
        if ((uint)corner.Index >= body.Vertices.Length)
            throw new ArgumentOutOfRangeException(nameof(corner));
        if (setback is { } distance && !(distance > 0 && double.IsFinite(distance)))
            throw new ArgumentOutOfRangeException(nameof(setback));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (thumbweight is { } weight)
            ValidateThumbweight(weight);
        foreach (var (edge, radius) in rounds)
            if ((uint)edge.Index >= body.Edges.Length || !(radius > 0 && double.IsFinite(radius)))
                throw new ArgumentOutOfRangeException(nameof(rounds));

        rounded = null;
        patchReport = null;
        if (body.Shells.Length != 2 || body.GetMaterialCensus() != (1, 0) || !body.IsManifoldSolid)
            return false;
        double[]? setbacks = null;
        if (setback is { } supplied)
        {
            setbacks = new double[rounds.Length];
            Array.Fill(setbacks, supplied);
        }
        if (!TryPrepareSetback(body, corner, rounds, tolerance, out var input, setbacks, useSetbackRule: setback is null,
                order, thumbweight, easeLength) ||
            input.Faces.Any(face => face.Surface is not PlanarSurface3d))
            return false;
        try
        {
            SetbackFill? fill;
            SetbackFillDefinition3d definition;
            if (order == 2)
            {
                var hahn = SetbackHahnBoundary.FromCycle(input.Faces, input.Rounds, input.Cycle, faceOrder: 2, tolerance);
                fill = SetbackHahnFill.Create(hahn, tolerance);
                if (fill is null)
                    return false;
                definition = SetbackFillDefinition3d.FromBuilt(input, hahn, fill, tolerance);
            }
            else
            {
                var boundary = SetbackGraphBoundary.Create(input.Faces, input.Rounds, input.Cycle, tolerance);
                fill = SetbackPlanarGraph.Create(boundary, tolerance);
                if (fill is null)
                    return false;
                definition = SetbackFillDefinition3d.FromBuilt(input, boundary, fill, tolerance);
            }
            var attachment = new PlanarSetbackAttachment(body, corner, rounds.ToArray(), input, tolerance);
            if (!attachment.TryBuild(fill, definition, out rounded, out var firstPatchFace))
                return false;
            if (markCornerPatches)
            {
                var patchFaces = Enumerable.Range(firstPatchFace, fill.Patches.Length).Select(index => new BrepFaceId(index));
                patchReport = new(corner, [.. patchFaces]);
            }
            return true;
        }
        catch (ArgumentException)
        {
            return false;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private sealed class PlanarSetbackAttachment(Brep host, BrepVertexId corner, BrepEdgeRound[] selection,
        SetbackPreparation input, double tolerance)
    {
        private sealed record PlanarFaceChart(AffineSurfaceChart Map, Point3d[] Boundary);
        private readonly List<BrepVertex> _vertices = new(host.Vertices.ToArray());
        private readonly List<BrepEdge> _edges = [];
        private readonly List<BrepFace> _faces = new(host.Faces.ToArray());
        private readonly List<BrepLoop> _loops = new(host.Loops.ToArray());
        private readonly BrepEdgeId[] _oldEdges = new BrepEdgeId[host.Edges.Length];
        private readonly HashSet<BrepEdgeId> _removed = [.. selection.Select(round => round.Edge)];
        private readonly Dictionary<(BrepFaceId Face, BrepEdgeId Guide), BrepEdgeId> _rails = [];
        private readonly Dictionary<(BrepEdgeId Edge, BrepVertexId Old), BrepVertexId> _moves = [];
        private readonly HashSet<BrepEdgeId> _shortened = [];
        private readonly Dictionary<BrepFaceId, List<BrepEdgeId[]>> _joins = [];
        private readonly Dictionary<BrepFaceId, PlanarFaceChart> _charts = [];

        internal bool TryBuild(SetbackFill fill, SetbackFillDefinition3d definition, [NotNullWhen(true)] out Brep? result,
            out int firstPatchFace)
        {
            result = null;
            for (var i = 0; i < host.Edges.Length; i++)
            {
                if (_removed.Contains(new(i)))
                    continue;
                _oldEdges[i] = new(_edges.Count);
                _edges.Add(host.Edges[i]);
            }
            firstPatchFace = _faces.Count;
            var parts = SetbackPatchTopology.Append(fill.Patches, definition, _vertices, _edges, _loops, _faces, tolerance,
                junctionZoneBudget: definition.Order == 1 ? Math.Min(tolerance, host.Tolerance) : 0);
            for (var i = 0; i < parts.Length; i++)
            {
                var previous = (i + parts.Length - 1) % parts.Length;
                var face = input.FaceIds[input.Cycle[i].FaceIndex];
                if (!TryReadChart(face, out _))
                    return false;
                AddJoin(face, [parts[i].StartSide, parts[previous].EndSide]);
                if (!AttachRound(i, parts[i].Section))
                    return false;
            }

            foreach (var id in _shortened)
            {
                var old = host.GetEdge(id);
                var start = MovedEnd(id, old.StartVertex!.Value);
                var end = MovedEnd(id, old.EndVertex!.Value);
                var chord = _vertices[end.Index].Point.OffsetFrom(_vertices[start.Index].Point);
                var original = host.GetVertex(old.EndVertex.Value).Point.OffsetFrom(host.GetVertex(old.StartVertex.Value).Point);
                if (!(chord.Dot(original) > tolerance * original.Length))
                    return false;
                _edges[_oldEdges[id.Index].Index] = old with { StartVertex = start, EndVertex = end,
                    Curve = new LineSegment3d(_vertices[start.Index].Point, _vertices[end.Index].Point),
                    Interval = new(0, 1), CurveLabel = null };
            }

            for (var i = 0; i < host.Faces.Length; i++)
            foreach (var id in host.Faces[i].Loops)
            {
                if (!TryRewriteLoop(new(i), host.GetLoop(id), out var loop))
                    return false;
                _loops[id.Index] = loop;
            }
            var shells = CloseShells();
            if (shells is null)
                return false;
            var attached = new Brep(CompactVertices(), _edges.ToArray(), _loops.ToArray(), _faces.ToArray(), shells, host.Regions.ToArray(),
                tolerance: host.Tolerance);
            if (!attached.IsManifoldSolid)
                return false;
            result = attached;
            return true;
        }

        private bool AttachRound(int index, BrepEdgeId nearSection)
        {
            var current = input.Cycle[index];
            var guideId = selection[current.RoundIndex].Edge;
            var original = host.GetEdge(guideId);
            var remote = (original.StartVertex == corner ? original.EndVertex : original.StartVertex)!.Value;
            var first = input.FaceIds[current.FaceIndex];
            var second = input.FaceIds[input.Cycle[(index + 1) % input.Cycle.Length].FaceIndex];
            var round = input.Rounds[current.RoundIndex].Surface;
            if (current.Reversed)
                round = round.ReverseV();
            var u = round.ActiveSurfaceBounds.U;
            var v = round.ActiveSurfaceBounds.V;
            var join = _edges[nearSection.Index];
            var nearby = round.CreateIsoCurveAtU(u.Min);
            if (!SetbackPatchTopology.CurvesAgree((BSplineCurve)join.Curve, nearby, tolerance))
                return false;
            var distant = round.CreateIsoCurveAtU(u.Max);
            var a = AddVertex(distant.ControlPoints[0]);
            var b = AddVertex(distant.ControlPoints[^1]);
            if (!TryShortenEnd(first, second, guideId, remote, a, out var capA) ||
                !TryShortenEnd(second, first, guideId, remote, b, out var capB) || capA != capB || capA == first || capA == second)
                return false;

            var railA = AddEdge(round.CreateIsoCurveAtV(v.Min), join.StartVertex!.Value, a);
            var railB = AddEdge(round.CreateIsoCurveAtV(v.Max), join.EndVertex!.Value, b);
            var section = AddEdge(distant, a, b);
            if (!TryTrim(capA, section, out _))
                return false;
            AddJoin(capA, [section]);
            _rails.Add((first, guideId), railA);
            _rails.Add((second, guideId), railB);
            _faces.Add(new(round, [new(_loops.Count)], false, surfaceLabel: input.RoundLabels[current.RoundIndex]));
            _loops.Add(new(new BrepEdgeUse[]
            {
                SetbackPatchTopology.Use(railA, u.Min, v.Min, u.Max, v.Min),
                SetbackPatchTopology.Use(section, u.Max, v.Min, u.Max, v.Max),
                SetbackPatchTopology.Use(railB, u.Min, v.Max, u.Max, v.Max, true),
                SetbackPatchTopology.Use(nearSection, u.Min, v.Min, u.Min, v.Max, true),
            }));
            return true;
        }

        private bool TryShortenEnd(BrepFaceId support, BrepFaceId otherSupport, BrepEdgeId guide, BrepVertexId remote,
            BrepVertexId replacement, out BrepFaceId cap)
        {
            cap = default;
            if (!TryReadChart(support, out _))
                return false;
            BrepEdgeId? adjacent = null;
            foreach (var use in host.GetLoop(host.GetFace(support).Loops[0]).Edges)
            {
                if (use.Edge == guide || !Touches(host.GetEdge(use.Edge), remote))
                    continue;
                if (adjacent.HasValue || _removed.Contains(use.Edge))
                    return false;
                adjacent = use.Edge;
            }
            if (adjacent is not { } edgeId || !TryReadSector(host, edgeId, out var sector))
                return false;
            cap = sector.Other(support);
            if (cap == otherSupport || !TryReadChart(cap, out _))
                return false;
            var edge = host.GetEdge(edgeId);
            if (!IsOpen(edge))
                return false;
            var far = (edge.StartVertex == remote ? edge.EndVertex : edge.StartVertex)!.Value;
            var start = host.GetVertex(remote).Point;
            var end = host.GetVertex(far).Point;
            var along = end.OffsetFrom(start);
            var length = along.Length;
            var point = _vertices[replacement.Index].Point;
            var t = point.OffsetFrom(start).Dot(along) / along.LengthSquared;
            if (!(t * length > tolerance && (1 - t) * length > tolerance) || point.OffsetFrom(start.Along(along, t)).Length > tolerance ||
                !_moves.TryAdd((edgeId, remote), replacement))
                return false;
            _shortened.Add(edgeId);
            return true;
        }

        private bool TryRewriteLoop(BrepFaceId face, BrepLoop source, [NotNullWhen(true)] out BrepLoop? loop)
        {
            loop = null;
            var joins = _joins.GetValueOrDefault(face);
            var changed = joins is not null;
            foreach (var use in source.Edges)
                changed |= _shortened.Contains(use.Edge) || _removed.Contains(use.Edge);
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
            if (!TryReadChart(face, out _))
                return false;

            var uses = new BrepEdgeUse[source.Edges.Length];
            for (var i = 0; i < uses.Length; i++)
            {
                var original = source.Edges[i];
                if (_rails.TryGetValue((face, original.Edge), out var rail))
                {
                    if (!TryTrim(face, rail, out var trim))
                        return false;
                    var guide = host.GetEdge(original.Edge);
                    var near = (original.IsReversed ? guide.EndVertex : guide.StartVertex) == corner;
                    uses[i] = new(rail, !near, trim);
                }
                else
                {
                    if (_removed.Contains(original.Edge))
                        return false;
                    var edge = _oldEdges[original.Edge.Index];
                    ICurve3d? trim = original.ParameterCurve;
                    if (_shortened.Contains(original.Edge) && !TryTrim(face, edge, out trim))
                        return false;
                    uses[i] = new(edge, original.IsReversed, trim);
                }
            }

            var complete = new List<BrepEdgeUse>();
            var used = new HashSet<int>();
            for (var i = 0; i < uses.Length; i++)
            {
                complete.Add(uses[i]);
                var from = End(uses[i]);
                var to = Start(uses[(i + 1) % uses.Length]);
                if (from == to)
                    continue;
                if (joins is null || !TryBridge(face, joins, used, from, to, complete))
                    return false;
            }
            if (used.Count != (joins?.Count ?? 0))
                return false;
            loop = new(complete.ToArray());
            return true;
        }

        private bool TryBridge(BrepFaceId face, List<BrepEdgeId[]> joins, HashSet<int> used, BrepVertexId from, BrepVertexId to,
            List<BrepEdgeUse> output)
        {
            for (var i = 0; i < joins.Count; i++)
            {
                if (used.Contains(i))
                    continue;
                var path = joins[i];
                var reverse = !Touches(_edges[path[0].Index], from);
                var current = from;
                var count = output.Count;
                for (var j = 0; j < path.Length; j++)
                {
                    var id = path[reverse ? path.Length - 1 - j : j];
                    var edge = _edges[id.Index];
                    if (!Touches(edge, current) || !TryTrim(face, id, out var trim))
                        break;
                    var use = new BrepEdgeUse(id, edge.EndVertex == current, trim);
                    output.Add(use);
                    current = End(use);
                }
                if (current == to && output.Count - count == path.Length)
                {
                    used.Add(i);
                    return true;
                }
                output.RemoveRange(count, output.Count - count);
            }
            return false;
        }

        private bool TryReadChart(BrepFaceId id, [NotNullWhen(true)] out PlanarFaceChart? chart)
        {
            if (_charts.TryGetValue(id, out chart))
                return true;
            var face = host.GetFace(id);
            if (face.Loops.Length != 1 || !AffineSurfaceChart.TryCreate(face.Surface, out var map))
                return false;
            var loop = host.GetLoop(face.Loops[0]);
            if (loop.Edges.Length < 3 || loop.TrimCount != loop.Edges.Length)
                return false;
            var points = new Point3d[loop.Edges.Length];
            for (var i = 0; i < points.Length; i++)
            {
                var use = loop.Edges[i];
                var edge = host.GetEdge(use.Edge);
                if (!IsOpen(edge))
                    return false;
                var a = host.GetVertex(edge.StartVertex!.Value).Point;
                var b = host.GetVertex(edge.EndVertex!.Value).Point;
                if (!FollowsBoxSegment(edge, a, b, tolerance))
                    return false;
                points[i] = map.Frame.ToLocal(use.IsReversed ? b : a);
            }

            // Certify each original polygon side as a supporting line. This
            // keeps the replacement rails and cuts in a single convex host loop.
            foreach (var point in points)
                if (!InConvexBoundary(points, point))
                    return false;
            chart = new(map, points);
            _charts.Add(id, chart);
            return true;
        }

        private bool TryTrim(BrepFaceId face, BrepEdgeId id, [NotNullWhen(true)] out ICurve3d? trim)
        {
            trim = null;
            if (!TryReadChart(face, out var chart))
                return false;
            var edge = _edges[id.Index];
            if (edge.Curve is LineSegment3d line)
            {
                if (!Project(line.Start, out var a) || !Project(line.End, out var b))
                    return false;
                trim = new LineSegment3d(a, b);
                return true;
            }
            if (edge.Curve is not BSplineCurve spline)
                return false;
            var points = new Point3d[spline.ControlPoints.Length];
            for (var i = 0; i < points.Length; i++)
                if (!Project(spline.ControlPoints[i], out points[i]))
                    return false;
            trim = new BSplineCurve(spline.Degree, points, spline.Knots, spline.Weights);
            return true;

            bool Project(Point3d point, out Point3d parametric)
            {
                var local = chart.Map.Frame.ToLocal(point);
                var uv = chart.Map.ParametersOf(new Point2d(local.X, local.Y));
                parametric = new(Math.Clamp(uv.X, chart.Map.U.Min, chart.Map.U.Max),
                    Math.Clamp(uv.Y, chart.Map.V.Min, chart.Map.V.Max), 0);
                return Math.Abs(local.Z) <= tolerance && InConvexBoundary(chart.Boundary, local);
            }
        }

        private bool InConvexBoundary(ReadOnlySpan<Point3d> boundary, Point3d point)
        {
            for (var i = 0; i < boundary.Length; i++)
            {
                var a = boundary[i];
                var edge = boundary[(i + 1) % boundary.Length].OffsetFrom(a);
                if (edge.Cross(point.OffsetFrom(a)).Z < -tolerance * edge.Length)
                    return false;
            }
            return true;
        }

        private BrepShell[]? CloseShells()
        {
            var incident = new List<(int Face, bool Reversed)>[_edges.Count];
            for (var i = 0; i < _faces.Count; i++)
            foreach (var loop in _faces[i].Loops)
            foreach (var use in _loops[loop.Index].Edges)
                (incident[use.Edge.Index] ??= []).Add((i, use.IsReversed));
            if (incident.Any(uses => uses is not { Count: 2 }))
                return null;

            var result = new BrepShell[host.Shells.Length];
            for (var i = 0; i < result.Length; i++)
            {
                var shell = host.Shells[i];
                if (shell.Faces.Length != host.Faces.Length || shell.Vertex.HasValue || !shell.WireEdges.IsEmpty)
                    return null;
                var queue = new Queue<int>();
                var flip = new bool?[_faces.Count];
                foreach (var old in shell.Faces)
                {
                    flip[old.Face.Index] = old.IsReversed;
                    queue.Enqueue(old.Face.Index);
                }
                while (queue.TryDequeue(out var face))
                {
                    foreach (var loop in _faces[face].Loops)
                    foreach (var use in _loops[loop.Index].Edges)
                    {
                        var two = incident[use.Edge.Index];
                        var other = two[0].Face == face && two[0].Reversed == use.IsReversed ? two[1] : two[0];
                        var expected = !(flip[face]!.Value ^ use.IsReversed ^ other.Reversed);
                        if (flip[other.Face] is { } existing)
                        {
                            if (existing != expected)
                                return null;
                        }
                        else
                        {
                            flip[other.Face] = expected;
                            queue.Enqueue(other.Face);
                        }
                    }
                }
                var sides = new BrepFaceUse[_faces.Count];
                for (var f = 0; f < sides.Length; f++)
                {
                    if (flip[f] is not { } known)
                        return null;
                    sides[f] = new(new(f), known);
                    if (f >= host.Faces.Length && !host.GetRegion(shell.Region).IsVoid)
                        _faces[f] = _faces[f].WithLoops(_faces[f].Loops.ToArray(), known);
                }
                result[i] = new(shell.Region, sides);
            }
            return result;
        }

        private BrepVertex[] CompactVertices()
        {
            var active = new bool[_vertices.Count];
            foreach (var edge in _edges)
            {
                if (edge.StartVertex is { } a)
                    active[a.Index] = true;
                if (edge.EndVertex is { } b)
                    active[b.Index] = true;
            }
            foreach (var loop in _loops)
            {
                if (loop.Vertex is { } vertex)
                    active[vertex.Index] = true;
                for (var j = 0; j < loop.TrimCount; j++)
                    if (loop.GetTrim(j).SingularVertex is { } singular)
                        active[singular.Index] = true;
            }
            var remap = new BrepVertexId[active.Length];
            var vertices = new List<BrepVertex>();
            for (var i = 0; i < active.Length; i++)
            {
                if (!active[i])
                    continue;
                remap[i] = new(vertices.Count);
                vertices.Add(_vertices[i]);
            }
            for (var i = 0; i < _edges.Count; i++)
                _edges[i] = _edges[i] with { StartVertex = Remap(_edges[i].StartVertex), EndVertex = Remap(_edges[i].EndVertex) };
            for (var i = 0; i < _loops.Count; i++)
            {
                var loop = _loops[i];
                if (!loop.Vertex.HasValue && loop.TrimCount == loop.Edges.Length)
                    continue;
                var trims = new BrepTrim[loop.TrimCount];
                for (var j = 0; j < trims.Length; j++)
                    trims[j] = loop.GetTrim(j) with { SingularVertex = Remap(loop.GetTrim(j).SingularVertex) };
                _loops[i] = new(trims, Remap(loop.Vertex));
            }
            return vertices.ToArray();

            BrepVertexId? Remap(BrepVertexId? id) => id is { } value ? remap[value.Index] : null;
        }

        private BrepVertexId MovedEnd(BrepEdgeId edge, BrepVertexId vertex) => _moves.GetValueOrDefault((edge, vertex), vertex);
        private BrepVertexId Start(BrepEdgeUse use) => (use.IsReversed ? _edges[use.Edge.Index].EndVertex : _edges[use.Edge.Index].StartVertex)!.Value;
        private BrepVertexId End(BrepEdgeUse use) => (use.IsReversed ? _edges[use.Edge.Index].StartVertex : _edges[use.Edge.Index].EndVertex)!.Value;

        private BrepVertexId AddVertex(Point3d point)
        {
            var id = new BrepVertexId(_vertices.Count);
            _vertices.Add(new(point));
            return id;
        }

        private BrepEdgeId AddEdge(BSplineCurve curve, BrepVertexId a, BrepVertexId b)
        {
            var id = new BrepEdgeId(_edges.Count);
            _edges.Add(SetbackPatchTopology.CreateEdge(curve, a, b));
            return id;
        }

        private void AddJoin(BrepFaceId face, BrepEdgeId[] path)
        {
            if (!_joins.TryGetValue(face, out var paths))
                _joins.Add(face, paths = []);
            paths.Add(path);
        }
    }
}
