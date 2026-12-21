// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the edge and vertex matching passes of SmStitch::DoStitching, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public static partial class BrepStitcher
{
    private static Point3d EdgePoint(BrepEdge edge, double fraction) =>
        edge.Curve.Evaluate(edge.Interval.Evaluate(fraction), fraction == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);

    private static CurvePointSolution? Drop(BrepEdge edge, Point3d point, double fraction) =>
        edge.Curve.DropPoint(point, new(InitialParameter: edge.Interval.Evaluate(fraction)), edge.Interval).Solution;

    internal static bool IsNonAffineSewnTrim(ICurve3d curve) => curve switch
    {
        BoundedUvCurve bounded => IsNonAffineSewnTrim(bounded.Source),
        NormalizedCurveSpan span => IsNonAffineSewnTrim(span.ReadSourceWindow().Curve),
        _ => StitchState.IsNonAffineSewnTrim(curve),
    };

    private sealed partial class StitchState
    {
        internal static bool IsNonAffineSewnTrim(ICurve3d curve) => curve is StitchedParameterCurve;

        private readonly Brep _source;
        private readonly bool _solid;
        private readonly bool _wellFormed;
        private readonly BrepAdvancedStitchOptions? _advanced;
        private readonly bool _manifoldOnly;
        private readonly bool _fastEdgeCompare;
        private readonly bool _strictTolerance;
        private readonly bool _closeAtSharedEdges;
        private readonly HashSet<BrepFaceId>? _selectedFaces;
        private readonly bool[]? _retainedOutwardSenses;
        private readonly CancellationToken _preparedCancellationToken;
        private readonly List<BrepEdge> _edges;
        private readonly List<int[]>? _edgeOrigins;
        private readonly List<BrepProvenanceEdit>? _provenanceEdits;
        private readonly List<BrepProvenanceEdit>? _vertexProvenanceEdits;
        private readonly BrepLoop[] _loops;
        private readonly int[] _vertexParent;
        private readonly Dictionary<BrepVertexId, Point3d> _vertexPositions = [];
        private readonly List<List<int>> _edgeFaces;
        private readonly List<BrepEdgeId>[] _shellWires;
        private readonly HashSet<BrepEdgeId> _wires;
        private readonly HashSet<BrepEdgeId> _joined = [];
        private readonly HashSet<BrepEdgeId> _squeezed = [];
        private readonly HashSet<BrepFaceId> _changedFaces = [];
        private double _vertexGap;
        private double _edgeGap;
        private bool _edited;

        public StitchState(Brep source, bool solid, bool wellFormed, BrepAdvancedStitchOptions? advanced = null,
            bool fastEdgeCompare = false, HashSet<BrepFaceId>? selectedFaces = null, bool closeAtSharedEdges = false,
            bool trackOrigins = false, bool trackProvenance = false, ClosureTracking? closureTracking = null,
            bool[]? retainedOutwardSenses = null, CancellationToken preparedCancellationToken = default, bool strictTolerance = false)
        {
            _source = source;
            _solid = solid;
            _wellFormed = wellFormed;
            _advanced = advanced;
            _manifoldOnly = advanced?.ManifoldOnly ?? true;
            _fastEdgeCompare = fastEdgeCompare;
            _strictTolerance = strictTolerance;
            _closeAtSharedEdges = closeAtSharedEdges;
            _selectedFaces = selectedFaces;
            _retainedOutwardSenses = retainedOutwardSenses;
            _preparedCancellationToken = preparedCancellationToken;
            _edges = [.. source.Edges];
            _closureTracking = closureTracking;
            if (closureTracking is not null)
            {
                _vertexTolerances = new double[source.Vertices.Length];
                for (var i = 0; i < _vertexTolerances.Length; i++)
                    _vertexTolerances[i] = source.Vertices[i].Tolerance;
            }
            if (trackOrigins)
                _edgeOrigins = Enumerable.Range(0, _edges.Count).Select(index => new[] { index }).ToList();
            if (trackProvenance)
            {
                _provenanceEdits = [];
                _vertexProvenanceEdits = [];
            }
            _loops = source.Loops.ToArray();
            _vertexParent = Enumerable.Range(0, source.Vertices.Length).ToArray();
            _edgeFaces = Enumerable.Range(0, _edges.Count).Select(_ => new List<int>()).ToList();
            _shellWires = source.Shells.ToArray().Select(shell => shell.WireEdges.ToArray().ToList()).ToArray();
            _wires = _shellWires.SelectMany(wires => wires).ToHashSet();
            for (var i = 0; i < source.Faces.Length; i++)
                foreach (var loop in source.Faces[i].Loops)
                    foreach (var use in _loops[loop.Index].Edges)
                        _edgeFaces[use.Edge.Index].Add(i);
        }

        public BrepStitchResult Run(double firstPass, double limit, bool preserveSourceData = false) =>
            Run(firstPass, limit, preserveSourceData, out _);

        public BrepStitchResult Run(double firstPass, double limit, bool preserveSourceData, out BrepVertexId[] vertexMap)
        {
            for (var tolerance = firstPass == 0 ? limit : firstPass;
                 tolerance > 0 && (_solid ? tolerance < limit : tolerance <= limit) && _edgeFaces.Any(faces => faces.Count == 1);)
            {
                if (!_solid)
                {
                    SqueezeShortBoundaries(tolerance);
                    SplitBoundaryEdges(tolerance);
                }
                GlueBoundaryVertices(tolerance);
                GlueBoundaryEdges(tolerance);
                if (!_solid && tolerance == limit)
                    break;
                tolerance = _solid ? 2 * tolerance : Math.Min(2 * tolerance, limit);
            }

            vertexMap = [];
            var body = _edited ? BuildBody(preserveSourceData, out _, out vertexMap) : _source;
            if (_solid && _edgeFaces.All(faces => faces.Count != 1))
                body = ClassifyVoids(body);
            return new(body, body.IsManifoldSolid, _joined.Count, _vertexGap, _edgeGap);
        }

        public BrepAdvancedStitchResult RunAdvanced(double tolerance)
        {
            var options = _advanced!;
            if (options.SqueezeSmallEdges)
                SqueezeShortBoundaries(tolerance);
            for (var pass = 0; pass < 10; pass++)
            {
                var edgeCount = _edges.Count;
                var stitchCount = _joined.Count;
                if (options.SplitEdgesAtVertices)
                    SplitBoundaryEdges(tolerance);
                GlueBoundaryVertices(tolerance);
                GlueBoundaryEdges(tolerance);
                if (edgeCount == _edges.Count && stitchCount == _joined.Count)
                    break;
            }
            return FinishAdvanced();
        }

        public BrepAdvancedStitchResult RunSelected(double tolerance)
        {
            GlueSelectedVertices(4 * tolerance, tolerance);
            SplitBoundaryEdges(4 * tolerance);
            GlueBoundaryEdges(8 * tolerance);
            return FinishAdvanced();
        }

        private BrepAdvancedStitchResult FinishAdvanced()
        {
            var body = _edited ? MergeAdvancedShellContacts(BuildBody()) : _source;
            return new(body, _joined.Count, _edgeFaces.Count(faces => faces.Count == 1), _vertexGap, _edgeGap);
        }

        public bool[] ReadInheritedSpines()
        {
            var result = new List<bool>(_edges.Count - _joined.Count - _squeezed.Count);
            for (var i = 0; i < _edges.Count; i++)
                if (!IsRemoved(new(i)))
                    result.Add(i < _source.Edges.Length && _source.GetRadialEdgeUses(new(i)).Length > 2);
            return [.. result];
        }

        public int[][] ReadEdgeOrigins() => [.._edgeOrigins!.Where((_, index) => !IsRemoved(new(index)))];

        public BrepStitchProvenanceStage ReadProvenanceStage()
        {
            // BuildBody assigns each root its compact index at the first encounter.
            var roots = new HashSet<int>();
            var vertexSources = new List<int>();
            for (var i = 0; i < _vertexParent.Length; i++)
            {
                var root = Root(new(i)).Index;
                if (roots.Add(root))
                    vertexSources.Add(root);
            }
            return new(_provenanceEdits!, [..Enumerable.Range(0, _edges.Count).Where(i => !IsRemoved(new(i)))],
                _vertexProvenanceEdits!, vertexSources.ToArray());
        }

        public Brep SplitImprintBoundaries(Dictionary<BrepEdgeId, List<(double Parameter, BrepVertexId Vertex)>> cuts, double tolerance,
            bool preserveMatchedTrimParameters, Dictionary<BrepEdgeId, List<BrepEdgeId>>? edgePieces = null)
        {
            foreach (var (id, edgeCuts) in cuts)
            {
                edgeCuts.Sort((a, b) => a.Parameter.CompareTo(b.Parameter));
                SplitBoundary(id, _edges[id.Index], edgeCuts.Select(cut => (cut.Parameter, cut.Vertex, tolerance)).ToList(),
                    preserveMatchedTrimParameters, edgePieces: edgePieces);
            }
            return new(_source.Vertices.ToArray(), _edges.ToArray(), _loops, _source.Faces.ToArray(),
                _source.Shells.ToArray(), _source.Regions.ToArray(), tolerance: _source.Tolerance);
        }

        private bool IsRemoved(BrepEdgeId id) => _joined.Contains(id) || _squeezed.Contains(id);

        private bool CanJoin(BrepEdgeId id)
        {
            if (IsRemoved(id))
                return false;
            var incident = _edgeFaces[id.Index].Count;
            return incident == 1 || !_manifoldOnly && incident > 1 || _advanced is not null && _wires.Contains(id);
        }

        private bool IsSelectedEdge(int index) =>
            _selectedFaces is not null && _edgeFaces[index].Any(face => _selectedFaces.Contains(new(face)));

        private HashSet<BrepVertexId>? SelectedVertices()
        {
            if (_selectedFaces is null)
                return null;
            var vertices = new HashSet<BrepVertexId>();
            for (var i = 0; i < _edges.Count; i++)
                if (IsSelectedEdge(i) && Endpoints(_edges[i]) is { } ends)
                {
                    vertices.Add(ends.A);
                    vertices.Add(ends.B);
                }
            return vertices;
        }

        private BrepVertexId Root(BrepVertexId id)
        {
            var root = id.Index;
            while (_vertexParent[root] != root)
                root = _vertexParent[root];
            return new(root);
        }

        private (BrepVertexId A, BrepVertexId B)? Endpoints(BrepEdge edge) =>
            edge.StartVertex is { } a && edge.EndVertex is { } b ? (Root(a), Root(b)) : null;

        private Point3d Position(BrepVertexId id) =>
            _vertexPositions.TryGetValue(id, out var point) ? point : _source.GetVertex(id).Point;

        private BrepVertexId[] BoundaryVertices()
        {
            var vertices = new HashSet<BrepVertexId>();
            var onFaces = new HashSet<BrepVertexId>();
            if (_advanced is not null && _manifoldOnly)
                for (var i = 0; i < _edges.Count; i++)
                    if (_edgeFaces[i].Count > 0 && Endpoints(_edges[i]) is { } endpoints)
                    {
                        onFaces.Add(endpoints.A);
                        onFaces.Add(endpoints.B);
                    }
            for (var i = 0; i < _edges.Count; i++)
                if (CanJoin(new(i)) && Endpoints(_edges[i]) is { } ends)
                {
                    if (!_manifoldOnly || _edgeFaces[i].Count == 1 || !onFaces.Contains(ends.A))
                        vertices.Add(ends.A);
                    if (!_manifoldOnly || _edgeFaces[i].Count == 1 || !onFaces.Contains(ends.B))
                        vertices.Add(ends.B);
                }
            return vertices.OrderBy(vertex =>
            {
                var point = Position(vertex);
                return point.X / 3 + point.Y / 3 + point.Z / 3;
            }).ThenBy(id => id.Index).ToArray();
        }

        private void GlueBoundaryVertices(double tolerance)
        {
            var vertices = BoundaryVertices();
            double largestZone = 0;
            if (!_strictTolerance && _vertexTolerances is { } tolerances)
                foreach (var vertex in vertices)
                    largestZone = Math.Max(largestZone, tolerances[vertex.Index]);

            for (var i = 0; i < vertices.Length; i++)
            {
                var first = vertices[i];
                if (Root(first) != first)
                    continue;
                var firstZone = _strictTolerance ? 0 : _vertexTolerances?[first.Index] ?? 0;
                // A farther vertex can have a larger tolerance than the next candidate.
                var searchDistance = Math.Max(tolerance, firstZone + largestZone);
                for (var j = i + 1; j < vertices.Length; j++)
                {
                    var second = vertices[j];
                    if (Root(second) != second)
                        continue;
                    var offset = Position(second).OffsetFrom(Position(first));
                    if (offset.X / 3 + offset.Y / 3 + offset.Z / 3 > searchDistance)
                        break;
                    var gap = offset.Length;
                    var zone = _strictTolerance ? tolerance : Math.Max(tolerance, firstZone + (_vertexTolerances?[second.Index] ?? 0));
                    if (gap > zone || _vertexTolerances is not null && zone > 0 && gap == zone)
                        continue;
                    _vertexGap = Math.Max(_vertexGap, gap);
                    if (_vertexTolerances is not null)
                        StitchCoincidentVertices(first, second, gap, _advanced!.SqueezeSmallEdges);
                    else if (!HaveCommonEdge(first, second))
                        JoinVertices(first, second);
                }
            }
        }

        private void GlueSelectedVertices(double tolerance, double midpointThreshold)
        {
            var selected = SelectedVertices()!;
            var candidates = BoundaryVertices().Where(id => !selected.Contains(id)).ToArray();
            var used = new HashSet<BrepVertexId>();
            foreach (var candidate in candidates)
            {
                if (used.Contains(candidate))
                    continue;
                var first = candidate;
                BrepVertexId? second = null;
                var gap = tolerance;
                foreach (var vertex in selected)
                {
                    var distance = Position(vertex).OffsetFrom(Position(first)).Length;
                    if (distance < gap && !HaveCommonEdge(first, vertex))
                    {
                        gap = distance;
                        second = vertex;
                    }
                }
                if (second is not { } matched)
                    continue;

                // Find the closest receiving vertex to the selected match before consuming either.
                foreach (var receiver in candidates)
                {
                    var distance = Position(receiver).OffsetFrom(Position(matched)).Length;
                    if (distance < gap && !used.Contains(receiver) && !HaveCommonEdge(receiver, matched))
                    {
                        gap = distance;
                        first = receiver;
                    }
                }
                if (gap > midpointThreshold)
                    _vertexPositions[first] = Position(first).Midpoint(Position(matched));
                JoinVertices(first, matched);
                _vertexGap = Math.Max(_vertexGap, gap);
                used.Add(first);
                selected.Remove(matched);
            }
        }

        private bool HaveCommonEdge(BrepVertexId first, BrepVertexId second) =>
            _edges.Any(edge => Endpoints(edge) is { } ends && (ends == (first, second) || ends == (second, first)));

        public void GlueVertexPairs(ReadOnlySpan<(BrepVertexId First, BrepVertexId Second)> pairs, double tolerance)
        {
            foreach (var pair in pairs)
            {
                var first = Root(pair.First);
                var second = Root(pair.Second);
                if (first == second)
                    continue;
                var gap = Position(second).OffsetFrom(Position(first)).Length;
                if (!(gap <= tolerance) || HaveCommonEdge(first, second))
                    throw new InvalidOperationException("A paired point cannot be glued without changing an incident edge.");
                _vertexGap = Math.Max(_vertexGap, gap);
                JoinVertices(first, second);
            }
        }

        private void JoinVertices(BrepVertexId first, BrepVertexId second)
        {
            TrackVertexClosure(first, second);
            if (!_solid)
                for (var edge = 0; edge < _edges.Count; edge++)
                    if (_edgeFaces[edge].Count > 0 && Endpoints(_edges[edge]) is { } ends &&
                        (ends.A == first || ends.A == second || ends.B == first || ends.B == second))
                        foreach (var face in _edgeFaces[edge])
                            _changedFaces.Add(new(face));
            _vertexProvenanceEdits?.Add(new(BrepProvenanceEditKind.Merge, second.Index, first.Index));
            _vertexParent[second.Index] = first.Index;
            _edited = true;
        }

        private void SplitBoundaryEdges(double tolerance, HashSet<BrepVertexId>? squeezeVertices = null,
            HashSet<BrepEdgeId>? squeezeEdges = null)
        {
            var vertices = squeezeVertices?.OrderBy(id => id.Index).ToArray() ?? BoundaryVertices();
            var selected = SelectedVertices();
            var edgeCount = _edges.Count;
            for (var i = 0; i < edgeCount; i++)
            {
                var edge = _edges[i];
                if (squeezeEdges is not null && !squeezeEdges.Contains(new(i)) ||
                    !CanJoin(new(i)) || Endpoints(edge) is not { } ends)
                    continue;
                var start = _vertexTolerances is null ? EdgePoint(edge, 0) : Position(ends.A);
                var end = _vertexTolerances is null ? EdgePoint(edge, 1) : Position(ends.B);
                var edgeSelected = IsSelectedEdge(i);
                var cuts = new List<(double Parameter, BrepVertexId Vertex, double Tolerance)>();
                Bounds3d? box = null;
                if (_vertexTolerances is not null &&
                    CurveGapQueries.TryEncloseCurve(edge.Curve, edge.Interval, out var bounds))
                    box = new(new(bounds.X.Low, bounds.Y.Low, bounds.Z.Low), new(bounds.X.High, bounds.Y.High, bounds.Z.High));
                foreach (var vertex in vertices)
                {
                    if (vertex == ends.A || vertex == ends.B)
                        continue;
                    if (selected is not null && edgeSelected == selected.Contains(vertex))
                        continue;
                    var point = Position(vertex);
                    if (box is { } broadPhase && !broadPhase.Contains(point, tolerance))
                        continue;
                    var zone = _strictTolerance || _vertexTolerances is null ? tolerance :
                        Math.Max(tolerance, _vertexTolerances[vertex.Index] + edge.Tolerance);
                    if (_vertexTolerances is null &&
                        (point.OffsetFrom(start).Length <= zone || point.OffsetFrom(end).Length <= zone))
                        continue;
                    if (Drop(edge, point, .5) is { } drop && drop.Distance <= zone &&
                        drop.Parameters.Min > edge.Interval.Min && drop.Parameters.Min < edge.Interval.Max &&
                        (_vertexTolerances is null || IsInteriorSplit(edge, drop, start, end, zone)))
                    {
                        cuts.Add((drop.Parameters.Min, vertex, zone));
                        if (selected is not null)
                            _vertexGap = Math.Max(_vertexGap, drop.Distance);
                    }
                }
                if (cuts.Count == 0)
                    continue;
                cuts.Sort((a, b) => a.Parameter.CompareTo(b.Parameter));
                // Portable records retain the original spatial curve and each piece's
                // interval. Keep that same window on matching UV curves, even on pieces
                // that remain open after a neighbouring piece has been joined.
                SplitBoundary(new(i), edge, cuts,
                    preserveMatchedTrimParameters: _closureTracking?.CoverJoinedFaces == true &&
                        (HasAffineLineParameter(edge.Curve) || edge.Curve is BSplineCurve { Degree: > 1 }),
                    placeSqueezeVertices: squeezeVertices is not null);
            }
        }

        private static bool IsInteriorSplit(BrepEdge edge, CurvePointSolution drop, Point3d start, Point3d end, double tolerance)
        {
            var parameter = drop.Parameters.Min;
            if (parameter - edge.Interval.Min <= 1e-12 || edge.Interval.Max - parameter <= 1e-12)
                return false;
            var jet = edge.Curve.EvaluateJet(parameter, SplineKnotSide.Right);
            var speed = jet.FirstDerivative.Length;
            var margin = 20 * (tolerance / speed);
            return speed > .1 && parameter - edge.Interval.Min > margin && edge.Interval.Max - parameter > margin ||
                jet.Position.OffsetFrom(start).Length > tolerance && jet.Position.OffsetFrom(end).Length > tolerance;
        }

        private void SqueezeShortBoundaries(double tolerance)
        {
            for (var i = 0; i < _edges.Count; i++)
            {
                var edge = _edges[i];
                var id = new BrepEdgeId(i);
                if (!CanJoin(id) || _manifoldOnly && _edgeFaces[i].Count != 1 || Endpoints(edge) is not { } ends || ends.A == ends.B)
                    continue;
                if (!(SampleLength(edge, tolerance) < tolerance))
                    continue;

                var incident = IncidentLoops(id);
                if (_advanced is null && incident.Any(loop => _loops[loop.Index].Edges.Length <= 3))
                    continue;
                if (incident.Length > 0 || _wires.Contains(id))
                    SqueezeBoundary(id, ends.A, ends.B, incident);
            }
        }

        private void SqueezeBoundary(BrepEdgeId id, BrepVertexId kept, BrepVertexId removed, BrepLoopId[] incident)
        {
            TrackShortEdgeClosure(id, kept, removed);
            foreach (var loopId in incident)
            {
                var loop = _loops[loopId.Index];
                var trims = new BrepTrim[loop.TrimCount];
                for (var j = 0; j < trims.Length; j++)
                {
                    var trim = loop.GetTrim(j);
                    // Retain the short UV span on its original support after collapsing the spatial edge.
                    trims[j] = trim.Edge == id ? trim with { Edge = null, SingularVertex = kept } : trim;
                }
                _loops[loopId.Index] = new(trims);
            }
            _vertexProvenanceEdits?.Add(new(BrepProvenanceEditKind.Merge, removed.Index, kept.Index));
            _vertexParent[removed.Index] = kept.Index;
            _squeezed.Add(id);
            foreach (var face in _edgeFaces[id.Index])
                _changedFaces.Add(new(face));
            _edgeFaces[id.Index].Clear();
            RemoveWire(id);
            _edited = true;
        }

        private BrepLoopId[] IncidentLoops(BrepEdgeId edge) => _edgeFaces[edge.Index].Distinct()
            .SelectMany(face => _source.Faces[face].Loops.ToArray())
            .Where(loop => _loops[loop.Index].Edges.ToArray().Any(use => use.Edge == edge)).Distinct().ToArray();

        private void SplitBoundary(BrepEdgeId first, BrepEdge edge,
            List<(double Parameter, BrepVertexId Vertex, double Tolerance)> cuts, bool preserveMatchedTrimParameters = false,
            bool placeSqueezeVertices = false, Dictionary<BrepEdgeId, List<BrepEdgeId>>? edgePieces = null)
        {
            var pieces = new List<BrepEdgeId> { first };
            var parameter = edge.Interval.Min;
            var start = Root(edge.StartVertex!.Value);
            foreach (var cut in cuts)
            {
                if (cut.Parameter <= parameter || Position(cut.Vertex).OffsetFrom(Position(start)).Length <= cut.Tolerance)
                    continue;
                if (placeSqueezeVertices)
                    _vertexPositions[cut.Vertex] = Position(cut.Vertex).Midpoint(edge.Curve.Evaluate(cut.Parameter));
                TrackSplitClosure(first, edge, cut.Vertex, cut.Parameter);
                AddPiece(new(parameter, cut.Parameter), start, cut.Vertex);
                parameter = cut.Parameter;
                start = cut.Vertex;
            }
            if (parameter == edge.Interval.Min)
                return;
            AddPiece(new(parameter, edge.Interval.Max), start, edge.EndVertex!.Value);
            edgePieces?.Add(first, pieces);
            foreach (var id in IncidentLoops(first))
            {
                var loop = _loops[id.Index];
                var trims = new List<BrepTrim>();
                for (var i = 0; i < loop.TrimCount; i++)
                {
                    var trim = loop.GetTrim(i);
                    if (trim.Edge != first)
                    {
                        trims.Add(trim);
                        continue;
                    }
                    Brep.AppendSplitTrims(trims, trim, pieces, _edges, edge.Interval, preserveMatchedTrimParameters);
                }
                _loops[id.Index] = new(trims.ToArray());
            }
            _edited = true;

            void AddPiece(ParameterInterval interval, BrepVertexId from, BrepVertexId to)
            {
                var piece = edge with { Interval = interval, StartVertex = from, EndVertex = to };
                if (interval.Min == edge.Interval.Min)
                {
                    _edges[first.Index] = piece;
                    return;
                }
                var id = new BrepEdgeId(_edges.Count);
                pieces.Add(id);
                _edges.Add(piece);
                if (_edgeOrigins is not null)
                    _edgeOrigins.Add(_edgeOrigins[first.Index]);
                _provenanceEdits?.Add(new(BrepProvenanceEditKind.Split, first.Index, id.Index));
                _edgeFaces.Add([.. _edgeFaces[first.Index]]);
                if (_wires.Contains(first))
                {
                    _wires.Add(id);
                    foreach (var wires in _shellWires)
                        if (wires.Contains(first))
                            wires.Add(id);
                }
            }
        }

        private void GlueBoundaryEdges(double tolerance, HashSet<BrepVertexId>? squeezeVertices = null)
        {
            var groups = new Dictionary<(int, int), List<BrepEdgeId>>();
            for (var i = 0; i < _edges.Count; i++)
                if (CanJoin(new(i)) && Endpoints(_edges[i]) is { } ends &&
                    (squeezeVertices is null || squeezeVertices.Contains(ends.A) || squeezeVertices.Contains(ends.B)))
                {
                    var pair = (Math.Min(ends.A.Index, ends.B.Index), Math.Max(ends.A.Index, ends.B.Index));
                    if (!groups.TryGetValue(pair, out var group))
                        groups.Add(pair, group = []);
                    group.Add(new(i));
                }

            foreach (var group in groups.Values)
            {
                var candidates = new List<(BrepEdgeId First, BrepEdgeId Second, EdgeJoin Join)>();
                for (var i = 0; i < group.Count; i++)
                    for (var j = i + 1; j < group.Count; j++)
                    {
                        var first = group[i];
                        var second = group[j];
                        var zone = EdgePairTolerance(first, second, tolerance, squeezeVertices is not null);
                        if (CanJoinPair(first, second) && TryCompareEdges(first, second, zone, out var join))
                            candidates.Add((first, second, join));
                    }
                foreach (var (first, second, join) in candidates.OrderBy(candidate => candidate.Join.Gap))
                {
                    if (!CanJoin(first) || !CanJoin(second))
                        continue;
                    if (!CanJoinPair(first, second) ||
                        WouldCrossLaminaPairs(first, second, group, tolerance, squeezeVertices is not null))
                        continue;
                    if (_closeAtSharedEdges && _edgeFaces[first.Index].Count == 1 && _edgeFaces[second.Index].Count > 1 ||
                        _wires.Contains(first) && !_wires.Contains(second) ||
                        _selectedFaces is not null && IsSelectedEdge(first.Index) && !_wires.Contains(second))
                        Join(second, first, join);
                    else
                        Join(first, second, join);
                }
            }

            bool CanJoinPair(BrepEdgeId first, BrepEdgeId second) =>
                (_selectedFaces is null || IsSelectedEdge(first.Index) != IsSelectedEdge(second.Index)) &&
                (!_closeAtSharedEdges || _edgeFaces[first.Index].Count == 1 || _edgeFaces[second.Index].Count == 1) &&
                !_edgeFaces[first.Index].Intersect(_edgeFaces[second.Index]).Any();
        }

        // A rational degree-one curve can have a nonuniform parameter along its line.
        private static bool HasAffineLineParameter(ICurve3d curve) => curve is LineSegment3d ||
            curve is BSplineCurve { Degree: 1, IsClamped: true } spline && spline.ControlPoints.Length == 2 &&
            (spline.Weights.IsEmpty || spline.Weights[0] == spline.Weights[1]);

        private void Join(BrepEdgeId kept, BrepEdgeId removed, EdgeJoin join,
            Func<ICurve3d, ICurve3d>? mapParameter = null)
        {
            TrackEdgeClosure(kept, removed, join);
            var target = _edges[kept.Index];
            var incoming = _edges[removed.Index];
            // A split line and its mate can run over different parameter intervals.
            // The incoming trim must follow the kept edge in its intrinsic direction.
            var align = _closureTracking?.CoverJoinedFaces == true && join.Affine &&
                (target.Interval != incoming.Interval || join.Reversed && target.Interval != new ParameterInterval(0, 1)) &&
                HasAffineLineParameter(target.Curve) && HasAffineLineParameter(incoming.Curve);
            foreach (var id in IncidentLoops(removed))
            {
                var loop = _loops[id.Index];
                var trims = new BrepTrim[loop.TrimCount];
                for (var i = 0; i < trims.Length; i++)
                {
                    var trim = loop.GetTrim(i);
                    if (trim.Edge != removed)
                    {
                        trims[i] = trim;
                        continue;
                    }
                    var curve = trim.ParameterCurve;
                    ICurve3d parameter;
                    if (mapParameter is not null)
                        parameter = mapParameter(curve);
                    else if (!join.Affine)
                        parameter = TryMapJoinedSplineTrim(target, removed, curve, join) ??
                            new StitchedParameterCurve(curve, target, incoming, join.Reversed);
                    else if (align && curve.DomainStart == incoming.Interval.Min && curve.DomainEnd == incoming.Interval.Max)
                        parameter = MapTouchingTrim(curve, target.Interval, join.Reversed);
                    else
                        parameter = join.Reversed ? new NormalizedCurveSpan(curve, 1, 0) : curve;
                    trims[i] = trim with { Edge = kept, ParameterCurve = parameter, IsReversed = trim.IsReversed ^ join.Reversed };
                }
                _loops[id.Index] = new(trims);
            }

            _edgeFaces[kept.Index].AddRange(_edgeFaces[removed.Index]);
            foreach (var face in _edgeFaces[kept.Index])
                _changedFaces.Add(new(face));
            _edgeFaces[removed.Index].Clear();
            RemoveWire(removed);
            _joined.Add(removed);
            if (_edgeOrigins is not null)
                _edgeOrigins[kept.Index] = [.._edgeOrigins[kept.Index].Concat(_edgeOrigins[removed.Index]).Distinct().Order()];
            _provenanceEdits?.Add(new(BrepProvenanceEditKind.Merge, removed.Index, kept.Index));
            _edgeGap = Math.Max(_edgeGap, join.Gap);
            _edited = true;
        }

        // solidcore-kernel/src/topology/brep/p7.rs::glue_edges_general_searching (#18294)
        // invalidates a transferred trim whose interval or orientation changed. The portable
        // record needs an explicit replacement. Certify its lift on the surviving interval
        // independently of the five samples used by heal/stitch/p2.rs::glue_edges_at_vertex.
        private ICurve3d? TryMapJoinedSplineTrim(BrepEdge kept, BrepEdgeId removed, ICurve3d trim, EdgeJoin join)
        {
            if (_closureTracking?.CoverJoinedFaces != true || _edgeFaces[removed.Index] is not [var owner] ||
                kept.Curve is not BSplineCurve || _edges[removed.Index].Curve is not BSplineCurve)
                return null;

            var face = _source.Faces[owner];
            var incoming = _edges[removed.Index].Interval;
            if (face.ProceduralSweep is not null || face.ProceduralBlend is not null || face.Plane is not null ||
                face.DraftedSurface is not null || face.OffsetDefinition is not null ||
                trim.DomainStart != incoming.Min || trim.DomainEnd != incoming.Max)
                return null;

            // A join can grow the stored edge tolerance to twice its measured gap. That
            // increase cannot authorize a correspondence outside the original pair limit.
            var limit = Math.Min(join.PairTolerance, kept.Tolerance == 0 ? _source.Tolerance : kept.Tolerance);
            if (!(limit > 0 && double.IsFinite(limit)))
                return null;
            try
            {
                var mapped = MapTouchingTrim(trim, kept.Interval, join.Reversed);
                var form = face.NurbsForm;
                return CurveGapQueries.TryBoundLiftGapInDomain(kept.Curve, mapped, form,
                    face.ModeledDomain ?? form.ActiveSurfaceBounds, kept.Interval, limit, default, out var gap,
                    usePolynomialPieces: true) && gap <= limit ? mapped : null;
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                return null;
            }
        }

        private void RemoveWire(BrepEdgeId edge)
        {
            if (_wires.Remove(edge))
                foreach (var wires in _shellWires)
                    wires.Remove(edge);
        }

        private static double SampleLength(BrepEdge edge, double limit, int segments = 5)
        {
            var length = 0d;
            var previous = EdgePoint(edge, 0);
            for (var i = 1; i <= segments && length < limit; i++)
            {
                var point = EdgePoint(edge, (double)i / segments);
                length += point.OffsetFrom(previous).Length;
                previous = point;
            }
            return length;
        }

        private bool TryCompareEdges(BrepEdgeId first, BrepEdgeId second, double tolerance, out EdgeJoin join)
        {
            var a = _edges[first.Index];
            var b = _edges[second.Index];
            var endpoints = Endpoints(a)!.Value;
            var reverse = endpoints != Endpoints(b)!.Value;
            if (!reverse && ReferenceEquals(a.Curve, b.Curve) && a.Interval == b.Interval)
            {
                join = new(false, true, 0);
                return true;
            }
            if (!reverse && _fastEdgeCompare && TryCompareAlignedSplineEdges(a, b, tolerance, out var controlGap))
            {
                join = new(false, true, controlGap);
                return true;
            }
            if (endpoints.A == endpoints.B)
            {
                var tangentA = a.Curve.EvaluateJet(a.Interval.Min, SplineKnotSide.Right).FirstDerivative;
                var tangentB = b.Curve.EvaluateJet(b.Interval.Min, SplineKnotSide.Right).FirstDerivative;
                reverse = tangentA.Dot(tangentB) < 0;
            }
            var gap = 0d;
            var straight = IsStraight(a.Curve) && IsStraight(b.Curve);
            // Quarter points can coincide even when the curves run at different parameter speeds.
            var affine = !_fastEdgeCompare || straight;
            ReadOnlySpan<double> sites = straight ? [0, .5, 1] :
                _fastEdgeCompare ? [0, .25, .5, .75, 1] : [0, .0625, .25, .4375, .5, .625, .75, .9375, 1];
            foreach (var fraction in sites)
            {
                var other = reverse ? 1 - fraction : fraction;
                var point = EdgePoint(a, fraction);
                var separation = EdgePoint(b, other).OffsetFrom(point).Length;
                if (!straight && separation > 1e-12 && fraction is not (0 or 1))
                {
                    if (Drop(b, point, other) is { } drop && drop.Distance < separation)
                    {
                        separation = drop.Distance;
                        affine &= Math.Abs(drop.Parameters.Min - b.Interval.Evaluate(other)) <= 1e-10 * b.Interval.Length;
                    }
                }
                if (!(separation <= tolerance))
                {
                    join = default;
                    return false;
                }
                gap = Math.Max(gap, separation);
            }
            if (_advanced is not null && !_fastEdgeCompare && !straight && !VerifyCurvedJoin(a, b, reverse, tolerance, ref gap))
            {
                // Independently imprinted sections can have different spline degrees or almost constant
                // weights. Certify their affine correspondence even if span tracing misses an endpoint.
                if (!TryCertifyAffineJoin(a, b, reverse, tolerance, out var affineGap))
                {
                    join = default;
                    return false;
                }
                affine = true;
                gap = Math.Max(gap, affineGap);
            }
            join = new(reverse, affine, straight ? 0 : gap, tolerance);
            return true;
        }

        private static bool TryCompareAlignedSplineEdges(BrepEdge first, BrepEdge second, double tolerance, out double gap)
        {
            gap = 0;
            return first.Interval == second.Interval &&
                CurveGapQueries.TryBoundAlignedSplineControls(first.Curve, second.Curve, out gap) && gap <= tolerance;
        }

        private static bool TryCertifyAffineJoin(BrepEdge first, BrepEdge second, bool reverse, double tolerance,
            out double gap)
        {
            if (first.Curve.TryBoundCorrespondenceGap(first.Interval, second.Curve, second.Interval, out gap, reverse) && gap <= tolerance)
                return true;
            try
            {
                if (BrepCurveGeometry.ReadExactAffineSpline(first.Curve, first.Interval) is not { IsClamped: true } a ||
                    BrepCurveGeometry.ReadExactAffineSpline(second.Curve, second.Interval) is not { IsClamped: true } b)
                    return false;

                var unit = new ParameterInterval(0, 1);
                var polynomialA = ReadPolynomial(a.Reparameterize(unit), out var errorA);
                var polynomialB = ReadPolynomial((reverse ? b.Reverse() : b).Reparameterize(unit), out var errorB);
                var weightError = Math.BitIncrement(errorA + errorB);
                if (!(weightError <= tolerance))
                    return false;
                gap = Math.BitIncrement(polynomialA.GetCertifiedDeviationBound(polynomialB) + weightError);
                return gap <= tolerance;
            }
            catch (Exception exception) when (exception is ArgumentException or ArithmeticException or NotSupportedException)
            {
                return false;
            }

            static BSplineCurve ReadPolynomial(BSplineCurve source, out double error)
            {
                error = 0;
                if (source.Weights.IsEmpty)
                    return source;
                var minimum = double.PositiveInfinity;
                var maximum = 0d;
                foreach (var weight in source.Weights)
                {
                    minimum = Math.Min(minimum, weight);
                    maximum = Math.Max(maximum, weight);
                }
                if (!(minimum > 0))
                    throw new ArgumentException("The affine edge certificate requires positive spline weights.");
                if (minimum != maximum)
                {
                    var controls = source.ControlPoints;
                    var radius = 0d;
                    foreach (var control in controls)
                    {
                        var distance = CertifiedGeometry.Distance(controls[0], control);
                        radius = Math.Max(radius, Math.BitIncrement(distance.Value + distance.ErrorBound));
                    }

                    // Removing weights changes the convex combination by at most the hull diameter
                    // times their relative spread. Twice the radius bounds the diameter.
                    var spread = Math.BitIncrement(Math.BitIncrement(maximum - minimum) / minimum);
                    error = Math.BitIncrement(2 * radius * spread);
                }
                return new(source.Degree, source.ControlPoints, source.Knots);
            }
        }

        private static bool VerifyCurvedJoin(BrepEdge first, BrepEdge second, bool reverse, double tolerance, ref double gap)
        {
            var fitTolerance = Math.Max(tolerance / 16, 1e-12);
            var a = BrepCurveGeometry.ToBoundedSpline(first, fitTolerance);
            var b = BrepCurveGeometry.ToBoundedSpline(second, fitTolerance);
            var firstRange = new ParameterInterval(a.DomainStart, a.DomainEnd);
            var secondRange = new ParameterInterval(b.DomainStart, b.DomainEnd);
            var overlaps = a.FindCoincidentSpans(b, firstRange, secondRange, tolerance)
                .Where(span => (span.SecondEndParameter < span.SecondStartParameter) == reverse).ToArray();
            if (!Covers(firstRange, overlaps.Select(span => span.FirstParameters).ToList()) ||
                !Covers(secondRange, overlaps.Select(span => new ParameterInterval(span.SecondStartParameter, span.SecondEndParameter)).ToList()))
                return false;
            gap = Math.Max(gap, overlaps.Max(span => span.Distance));
            return true;
        }

        private readonly record struct EdgeJoin(bool Reversed, bool Affine, double Gap, double PairTolerance = 0);

        private sealed class StitchedParameterCurve(ICurve3d trim, BrepEdge kept, BrepEdge old, bool reversed) : ICurve3d
        {
            public double DomainStart => 0;
            public double DomainEnd => 1;

            public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side)
            {
                var from = kept.Curve.EvaluateJet(kept.Interval.Evaluate(parameter), side);
                var seed = reversed ? 1 - parameter : parameter;
                var t = parameter is 0 or 1 ? old.Interval.Evaluate(seed) :
                    Drop(old, from.Position, seed)?.Parameters.Min ?? throw new ArithmeticException("The sewn edge has no matching parameter.");
                var otherSide = reversed ? side == SplineKnotSide.Left ? SplineKnotSide.Right : SplineKnotSide.Left : side;
                var to = old.Curve.EvaluateJet(t, otherSide);
                var v = from.FirstDerivative.Scale(kept.Interval.Length);
                var a = from.SecondDerivative.Scale(kept.Interval.Length).Scale(kept.Interval.Length);
                var offset = from.Position.OffsetFrom(to.Position);
                var speedSquared = to.FirstDerivative.LengthSquared - offset.Dot(to.SecondDerivative);
                if (!(speedSquared > 0 && double.IsFinite(speedSquared)))
                    throw new ArithmeticException("The sewn edge has a singular parameter correspondence.");
                var first = v.Dot(to.FirstDerivative) / speedSquared;
                var numerator = a.Dot(to.FirstDerivative) + 2 * v.Dot(to.SecondDerivative) * first -
                    3 * to.FirstDerivative.Dot(to.SecondDerivative) * first * first;
                if (to.ThirdDerivative is { } jerk)
                    numerator += offset.Dot(jerk) * first * first;
                var second = numerator / speedSquared;
                var scale = (trim.DomainEnd - trim.DomainStart) / old.Interval.Length;
                var uv = trim.EvaluateJet(double.Lerp(trim.DomainStart, trim.DomainEnd, (t - old.Interval.Min) / old.Interval.Length),
                    otherSide);
                return new(uv.Position, uv.FirstDerivative.Scale(first * scale),
                    uv.SecondDerivative.Scale(first * first * scale * scale).Add(uv.FirstDerivative.Scale(second * scale)));
            }
        }
    }
}
