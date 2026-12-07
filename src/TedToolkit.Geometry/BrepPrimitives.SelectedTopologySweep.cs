// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the selected-entity route of SmTopologySweep::DoSweep, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    private sealed partial class SelectedTopologySweep
    {
        private readonly Brep _source;
        private readonly Vector3d _step;
        private readonly double _tolerance;
        private readonly SolidBoundary _boundary;
        private readonly List<SweepShell> _shells;
        private readonly List<SweepRegion> _regions;
        private readonly BrepRegionId _exterior;
        private readonly Dictionary<BrepVertexId, BrepVertexId> _translatedVertices = [];
        private readonly Dictionary<BrepEdgeId, SweepEdgeImage> _translatedEdges = [];
        private readonly Dictionary<BrepEdgeId, BrepEdgeId> _nextEdgePiece = [];
        private readonly Dictionary<BrepVertexId, List<SweepRail>> _rails = [];
        private readonly Dictionary<BrepRegionId, SweepShell> _collapsedRegions = [];
        private readonly SweepRotation? _rotation;
        private readonly Transform3d _endTransform;

        public SelectedTopologySweep(Brep source, Vector3d step, double tolerance, SweepRotation? rotation = null)
        {
            _source = source;
            _step = step;
            _rotation = rotation;
            _endTransform = rotation?.Transform ?? Transform3d.Identity.Translate(step);
            _tolerance = tolerance;
            _boundary = new(source);
            _shells = source.Shells.ToArray().Select(shell =>
                new SweepShell(shell.Region, [.. shell.Faces], [.. shell.WireEdges]) { Vertex = shell.Vertex }).ToList();
            _regions = source.Regions.ToArray().Select(region =>
                new SweepRegion(region.IsExterior, region.IsVoid, [.. region.Shells])).ToList();
            var exterior = _regions.FindIndex(region => region.IsExterior);
            if (exterior < 0)
                throw new ArgumentException("The source B-rep requires an exterior region.", nameof(source));
            _exterior = new(exterior);
        }

        public Brep Build(BrepSweepSelection selection, BrepSweepJoin join, CancellationToken cancellationToken)
        {
            var stitch = join == BrepSweepJoin.Stitch;
            var edges = new HashSet<BrepEdgeId>(selection.Edges.ToArray());
            var singularVertices = new HashSet<BrepVertexId>();
            foreach (var id in selection.Faces)
                foreach (var loopId in _source.GetFace(id).Loops)
                {
                    var loop = _source.GetLoop(loopId);
                    if (loop.Vertex is { } point)
                        singularVertices.Add(point);
                    foreach (var use in loop.Edges)
                        edges.Add(use.Edge);
                    for (var i = 0; i < loop.TrimCount; i++)
                        if (loop.GetTrim(i).SingularVertex is { } vertex)
                            singularVertices.Add(vertex);
                }
            var verticesInWalls = new HashSet<BrepVertexId>();
            foreach (var id in edges)
            {
                var (first, last) = Endpoints(id);
                verticesInWalls.Add(first);
                verticesInWalls.Add(last);
            }

            var wireVertices = selection.Vertices.ToArray()
                .Where(vertex => !verticesInWalls.Contains(vertex) && !singularVertices.Contains(vertex)).ToArray();
            if (stitch)
            {
                var vertices = verticesInWalls.Concat(wireVertices);
                if (_rotation is null)
                {
                    _step.TryNormalizeDirection(out var unit);
                    // Traverse in motion order so an earlier rail stops before the end of any later collinear rail.
                    vertices = vertices.OrderBy(id => _source.GetVertex(id).Point.OffsetFrom(default).Dot(unit));
                }
                else
                    foreach (var vertex in vertices)
                        TranslateVertex(vertex);
                foreach (var vertex in vertices)
                    _rails.Add(vertex, _rotation is null ? StitchRail(vertex) : StitchOrbit(vertex));
                StitchSelection(selection, edges);
            }
            else
                AppendUnstitched(selection, edges, cancellationToken);

            foreach (var vertex in wireVertices)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var wires = stitch
                    ? _rails[vertex].Where(rail => !rail.Existing).Select(rail => rail.Edge).ToList()
                    : AddDetachedWire(vertex);
                if (wires.Count == 0)
                    continue;
                var owner = stitch ? FindExteriorShell(null, vertex) : null;
                if (owner is { } shell)
                {
                    shell.Wires.AddRange(wires);
                    shell.Vertex = null;
                }
                else
                    AddShell(_exterior, [], wires);
            }

            return join == BrepSweepJoin.Piecewise ? MergeContribution(cancellationToken) : BuildResult();
        }

        private Brep MergeContribution(CancellationToken cancellationToken)
        {
            // The native merge sweeps into a temporary exterior region before imprinting the source.
            var shells = _shells.Skip(_source.Shells.Length).Select(shell =>
                new BrepShell(new(0), [.. shell.Faces], [.. shell.Wires], shell.Vertex)).ToArray();
            if (shells.Length == 0)
                return _source;
            var exterior = new BrepRegion(true, Enumerable.Range(0, shells.Length).Select(i => new BrepShellId(i)).ToArray());
            var draft = _boundary.BuildWithShells(shells, [exterior]);
            var generatedFaces = Enumerable.Range(0, draft.Faces.Length).Select(i => i >= _source.Faces.Length).ToArray();
            var contribution = BrepStitcher.KeepFaces(draft, generatedFaces, keepRadialOrder: true);
            return Brep.MergePiecewise(_source, contribution, mergeAsSheets: true, _tolerance, cancellationToken).Result;
        }

        private void StitchSelection(BrepSweepSelection selection, HashSet<BrepEdgeId> edges)
        {
            var walls = new Dictionary<BrepEdgeId, SweptWall>();
            foreach (var edge in edges)
                if (AddWall(edge, stitch: true) is { } wall)
                    walls.Add(edge, new(wall, []));

            foreach (var id in selection.Faces)
            {
                var (exterior, original) = GetExteriorFaceUse(id);
                var contact = _rotation is null ? 1 : ClassifyRotation(id, original);
                if (_rotation is { } rotation && (rotation.Closed || contact <= 0))
                {
                    if (!rotation.Closed)
                        AddLamina(exterior.Faces, TranslateFace(id, TranslateEdge, TranslateVertex));
                    foreach (var loopId in _source.GetFace(id).Loops)
                        foreach (var use in _source.GetLoop(loopId).Edges)
                            if (walls.TryGetValue(use.Edge, out var wall))
                                wall.LaminaShell = exterior;
                    if (contact < 0)
                        foreach (var shell in _source.Shells)
                            if (shell.Region != _exterior && shell.Faces.Contains(new BrepFaceUse(id, !original.IsReversed)))
                                _collapsedRegions.TryAdd(shell.Region, exterior);
                    continue;
                }
                var end = TranslateFace(id, TranslateEdge, TranslateVertex);
                exterior.Faces.Remove(original);
                exterior.Faces.Add(new(end, original.IsReversed));
                var cell = new List<BrepFaceUse> { original, new(end, !original.IsReversed) };
                foreach (var loopId in _source.GetFace(id).Loops)
                    foreach (var edge in _source.GetLoop(loopId).Edges)
                    {
                        if (!walls.TryGetValue(edge.Edge, out var wall))
                            continue;
                        var reverse = edge.IsReversed ^ original.IsReversed;
                        wall.Cells.Add((exterior, reverse));
                        cell.Add(new(wall.Face, reverse));
                    }
                var region = new BrepRegionId(_regions.Count);
                _regions.Add(new(false, false, []));
                AddShell(region, cell, []);
            }

            foreach (var (id, wall) in walls)
                switch (wall.Cells.Count)
                {
                    case 0:
                    {
                        var owner = wall.LaminaShell ?? FindExteriorShell(id, null);
                        if (owner is null)
                            AddShell(_exterior, [new(wall.Face, false), new(wall.Face, true)], []);
                        else
                            AddLamina(owner.Faces, wall.Face);
                        break;
                    }
                    case 1:
                        var cell = wall.Cells[0];
                        cell.Exterior.Faces.Add(new(wall.Face, !cell.Reversed));
                        break;
                    case 2 when wall.Cells[0].Reversed != wall.Cells[1].Reversed:
                        break;
                    default:
                        throw new ArithmeticException("The selected faces give a swept wall incompatible region uses.");
                }
        }

        private Brep BuildResult()
        {
            if (_collapsedRegions.Count == 0)
                return _boundary.BuildWithShells(
                    _shells.Select(shell => new BrepShell(shell.Region, shell.Faces.ToArray(), shell.Wires.ToArray(), shell.Vertex)).ToArray(),
                    _regions.Select(region => new BrepRegion(region.IsExterior, region.Shells.ToArray(), region.IsVoid)).ToArray());

            foreach (var (region, exterior) in _collapsedRegions)
                foreach (var id in _regions[region.Index].Shells)
                {
                    var absorbed = _shells[id.Index];
                    if (absorbed.Vertex is { } point)
                    {
                        _regions[exterior.Region.Index].Shells.Add(new(_shells.Count));
                        _shells.Add(new(exterior.Region, [], []) { Vertex = point });
                        continue;
                    }
                    exterior.Faces.AddRange(absorbed.Faces);
                    exterior.Wires.AddRange(absorbed.Wires);
                }

            var shells = new List<BrepShell>();
            var regions = new List<BrepRegion>();
            for (var i = 0; i < _regions.Count; i++)
            {
                if (_collapsedRegions.ContainsKey(new(i)))
                    continue;
                var region = _regions[i];
                var ids = new BrepShellId[region.Shells.Count];
                for (var j = 0; j < ids.Length; j++)
                {
                    var shell = _shells[region.Shells[j].Index];
                    ids[j] = new(shells.Count);
                    shells.Add(new(new(regions.Count), shell.Faces.ToArray(), shell.Wires.ToArray(), shell.Vertex));
                }
                regions.Add(new(region.IsExterior, ids, region.IsVoid));
            }
            return _boundary.BuildWithShells(shells.ToArray(), regions.ToArray());
        }

        private void AppendUnstitched(BrepSweepSelection selection, HashSet<BrepEdgeId> edges, CancellationToken cancellationToken)
        {
            foreach (var face in selection.Faces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (_rotation?.Closed == true)
                    break;
                var vertices = new Dictionary<BrepVertexId, BrepVertexId>();
                var capEdges = new Dictionary<BrepEdgeId, SweepEdgeImage>();
                var end = TranslateFace(face, CapEdge, CapVertex);
                AddShell(_exterior, [new(end, false), new(end, true)], []);

                BrepVertexId CapVertex(BrepVertexId id)
                {
                    if (!vertices.TryGetValue(id, out var result))
                        vertices.Add(id, result = NewTranslatedVertex(id));
                    return result;
                }

                SweepEdgeImage CapEdge(BrepEdgeId id)
                {
                    if (!capEdges.TryGetValue(id, out var result))
                    {
                        var (first, last) = Endpoints(id);
                        capEdges.Add(id, result = new(NewTranslatedEdge(id, CapVertex(first), CapVertex(last)), false));
                    }
                    return result;
                }
            }
            foreach (var edge in edges)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (AddWall(edge, stitch: false) is { } wall)
                    AddShell(_exterior, [new(wall, false), new(wall, true)], []);
            }
        }

        private BrepFaceId? AddWall(BrepEdgeId id, bool stitch)
        {
            var original = _source.GetEdge(id);
            var curve = BrepCurveGeometry.ToBoundedSpline(original, _tolerance).Reparameterize(new(0, 1));
            if (_rotation is { } rotation && rotation.Fixed(curve, _tolerance))
                return null;
            if (_rotation is not null)
                ValidateRotatingProfile(curve);
            if (_rotation is null && curve.TryReadOffsetLine(_tolerance / 1000, out var chord) &&
                chord.TryNormalizeDirection(out var tangent) && tangent.Cross(_step).Length <= _step.Length * SolidEffectiveZero)
                throw new ArgumentException("An edge parallel to the sweep direction cannot generate a face.");
            var (first, last) = Endpoints(id);
            var a = stitch ? first : _boundary.AddVertex(_source.GetVertex(first).Point, allowCoincident: true);
            var d = stitch || first == last ? (stitch ? last : a) :
                _boundary.AddVertex(_source.GetVertex(last).Point, allowCoincident: true);
            var b = stitch ? TranslateVertex(first) : DetachedEndVertex(first, a);
            var c = first == last ? b : stitch ? TranslateVertex(last) : DetachedEndVertex(last, d);
            var firstRails = stitch ? _rails[first] : DetachedRails(first, a, b);
            var lastRails = first == last ? firstRails : stitch ? _rails[last] : DetachedRails(last, d, c);
            if (_rotation is { Closed: true } full && TryAddFullPlanarWall(full, curve, firstRails, lastRails, out var planar))
                return planar;
            var support = _rotation is null ? BSplineSurface.CreateExtrusion(curve, _step) :
                BSplineSurface.CreateRevolutionSector(curve, _rotation.Axis, new(0, _rotation.Degrees));
            var startEdge = stitch ? id : _boundary.AddEdge(original.Curve, original.Interval, a, d);
            var endEdge = _rotation?.Closed == true ? new(startEdge, false) :
                stitch ? TranslateEdge(id) : new SweepEdgeImage(NewTranslatedEdge(id, b, c), false);
            Point3d uvA = default, uvB = new(1, 0, 0), uvC = new(1, 1, 0), uvD = new(0, 1, 0);
            var normalized = original.Curve is BSplineCurve or Line3d or LineSegment3d;
            ICurve3d endTrim = normalized ? new LineSegment3d(uvB, uvC) : new SweepWallTrim(original, curve, 1, _tolerance);
            ICurve3d startTrim = normalized ? new LineSegment3d(uvA, uvD) : new SweepWallTrim(original, curve, 0, _tolerance);
            if (endEdge.Reversed)
                endTrim = new NormalizedCurveSpan(endTrim, 1, 0);
            var face = new BrepFaceId(_boundary.FaceCount);
            _boundary.AddTrimmedFace(support,
                [.. RailTrims(firstRails, 0, false, a), new(endEdge.Edge, null, endEdge.Reversed, endTrim),
                 .. RailTrims(lastRails, 1, true, d), .. StartTrims(startEdge, original.Interval, startTrim)]);
            return face;
        }

        private BrepTrim[] StartTrims(BrepEdgeId edge, ParameterInterval interval, ICurve3d parameterCurve)
        {
            if (!_nextEdgePiece.ContainsKey(edge))
                return [new(edge, null, true, parameterCurve)];

            var trims = new List<BrepTrim>();
            do
            {
                var part = _boundary.GetEdge(edge).Interval;
                var start = (part.Min - interval.Min) / interval.Length;
                var end = (part.Max - interval.Min) / interval.Length;
                trims.Add(new(edge, null, true, new NormalizedCurveSpan(parameterCurve, start, end)));
            }
            while (_nextEdgePiece.TryGetValue(edge, out edge));
            trims.Reverse();
            return trims.ToArray();
        }

        private static IEnumerable<BrepTrim> RailTrims(List<SweepRail> rails, double v, bool back, BrepVertexId vertex)
        {
            if (rails.Count == 0)
            {
                var line = new LineSegment3d(new(0, v, 0), new(1, v, 0));
                return [new(null, vertex, back, line)];
            }
            var order = back ? rails.AsEnumerable().Reverse() : rails;
            return order.Select(rail => rail.Trim(v, back));
        }

        private List<SweepRail> StitchRail(BrepVertexId origin)
        {
            var rails = new List<SweepRail>();
            var current = origin;
            var station = 0d;
            var distance = _step.Length;
            var unit = _step.Divide(distance);
            var from = _source.GetVertex(origin).Point;
            while (TryFollowStraightEdge(current, from, unit, station, distance, out var hit))
            {
                var (id, end, reversed, next) = hit;
                if (Math.Abs(next - 1) * distance <= _tolerance)
                {
                    _translatedVertices.Add(origin, end);
                    rails.Add(new(id, reversed, station, 1, Existing: true));
                    return rails;
                }
                if (next > 1)
                {
                    var fraction = (1 - station) / (next - station);
                    var second = SplitStraightEdge(id, TranslateVertex(origin), reversed ? 1 - fraction : fraction);
                    rails.Add(new(reversed ? second : id, reversed, station, 1, Existing: true));
                    return rails;
                }
                rails.Add(new(id, reversed, station, next, Existing: true));
                station = next;
                current = end;
            }
            rails.Add(LocalRail(current, TranslateVertex(origin), station));
            return rails;
        }

        private bool TryFollowStraightEdge(BrepVertexId current, Point3d origin, Vector3d unit, double station, double distance,
            out (BrepEdgeId Edge, BrepVertexId End, bool Reversed, double Station) hit)
        {
            for (var i = 0; i < _boundary.EdgeCount; i++)
            {
                var id = new BrepEdgeId(i);
                var edge = _boundary.GetEdge(id);
                if (edge.Curve is not (Line3d or LineSegment3d))
                    continue;
                var reversed = edge.EndVertex == current;
                if (!reversed && edge.StartVertex != current)
                    continue;
                if ((reversed ? edge.StartVertex : edge.EndVertex) is not { } end)
                    continue;
                var offset = _boundary.GetPoint(end).OffsetFrom(origin);
                var projection = offset.Dot(unit);
                var next = projection / distance;
                if (!(next > station && offset.Subtract(unit.Scale(projection)).Length <= _tolerance))
                    continue;
                hit = (id, end, reversed, next);
                return true;
            }
            hit = default;
            return false;
        }

        private SweepRail LocalRail(BrepVertexId start, BrepVertexId end, double station)
        {
            var line = _boundary.LineUse(start, end, default, new(1, 0, 0));
            return new(line.Edge, line.IsReversed, station, 1, Existing: false);
        }

        private BrepEdgeId SplitStraightEdge(BrepEdgeId edge, BrepVertexId at, double fraction)
        {
            var second = _boundary.SplitEdge(edge, at, fraction);
            if (_nextEdgePiece.TryGetValue(edge, out var following))
                _nextEdgePiece.Add(second, following);
            _nextEdgePiece[edge] = second;
            foreach (var shell in _shells)
                if (shell.Wires.Contains(edge))
                    shell.Wires.Add(second);
            return second;
        }

        private BrepFaceId TranslateFace(BrepFaceId id, Func<BrepEdgeId, SweepEdgeImage> mapEdge,
            Func<BrepVertexId, BrepVertexId> mapVertex)
        {
            var original = _source.GetFace(id);
            var loops = new BrepLoop[original.Loops.Length];
            for (var i = 0; i < loops.Length; i++)
            {
                var loop = _source.GetLoop(original.Loops[i]);
                var trims = new BrepTrim[loop.TrimCount];
                for (var j = 0; j < trims.Length; j++)
                {
                    var trim = loop.GetTrim(j);
                    if (trim.Edge is { } edge)
                    {
                        var image = mapEdge(edge);
                        trims[j] = trim with
                        {
                            Edge = image.Edge,
                            IsReversed = trim.IsReversed ^ image.Reversed,
                            ParameterCurve = image.Reversed ? new NormalizedCurveSpan(trim.ParameterCurve, 1, 0) : trim.ParameterCurve,
                        };
                    }
                    else
                        trims[j] = trim with { SingularVertex = mapVertex(trim.SingularVertex!.Value) };
                }
                loops[i] = new(trims, loop.Vertex is { } vertex ? mapVertex(vertex) : null);
            }
            var support = Brep.MapFace(original, _endTransform, reverse: false);
            if (support.MassAttribute is not null)
                support = support.WithMassAttribute(null);
            return _boundary.AddTrimmedFaceLoops(support, loops);
        }

        private BrepVertexId TranslateVertex(BrepVertexId id)
        {
            if (!_translatedVertices.TryGetValue(id, out var vertex))
                _translatedVertices.Add(id, vertex = _rotation is null ? NewTranslatedVertex(id) : FindEndVertex(id));
            return vertex;
        }

        private BrepVertexId NewTranslatedVertex(BrepVertexId id) =>
            _boundary.AddVertex(_endTransform.Transform(_source.GetVertex(id).Point), allowCoincident: true);

        private SweepEdgeImage TranslateEdge(BrepEdgeId id)
        {
            if (!_translatedEdges.TryGetValue(id, out var edge))
            {
                var (first, last) = Endpoints(id);
                var endFirst = TranslateVertex(first);
                var endLast = TranslateVertex(last);
                edge = _rotation is not null && TryReuseRotatedEdge(id, endFirst, endLast, out var image)
                    ? image : new(NewTranslatedEdge(id, endFirst, endLast), false);
                _translatedEdges.Add(id, edge);
            }
            return edge;
        }

        private BrepEdgeId NewTranslatedEdge(BrepEdgeId id, BrepVertexId first, BrepVertexId last)
        {
            var edge = _source.GetEdge(id);
            var curve = Brep.MapCurve(edge.Curve, _endTransform);
            var label = Brep.MapEdgeLabel(edge.CurveLabel, _endTransform);
            return _boundary.AddEdge(curve, edge.Interval, first, last, label);
        }

        private (BrepVertexId First, BrepVertexId Last) Endpoints(BrepEdgeId id)
        {
            var edge = _source.GetEdge(id);
            if (edge.StartVertex is not { } first || edge.EndVertex is not { } last)
                throw new ArgumentException("A selected edge requires topological endpoints.");
            return (first, last);
        }

        private (SweepShell Shell, BrepFaceUse Use) GetExteriorFaceUse(BrepFaceId id)
        {
            foreach (var shellId in _source.Regions[_exterior.Index].Shells)
            {
                var shell = _shells[shellId.Index];
                var uses = shell.Faces.Where(use => use.Face == id).ToArray();
                if (uses.Length == 1)
                    return (shell, uses[0]);
                if (uses.Length > 1)
                {
                    var surface = _source.GetFace(id).Surface;
                    var (u, v) = (surface.DomainU, surface.DomainV);
                    var (point, du, dv) = surface.EvaluateWithDerivatives(double.Lerp(u.Start, u.End, .5), double.Lerp(v.Start, v.End, .5));
                    var reverse = du.Cross(dv).Dot(_rotation?.Velocity(point) ?? _step) < 0;
                    return (shell, uses.First(use => use.IsReversed == reverse));
                }
            }
            throw new ArgumentException("A selected face requires a side in the exterior region.");
        }

        private SweepShell? FindExteriorShell(BrepEdgeId? edge, BrepVertexId? vertex)
        {
            foreach (var shellId in _source.Regions[_exterior.Index].Shells)
            {
                var sourceShell = _source.GetShell(shellId);
                if (vertex is not null && sourceShell.Vertex == vertex)
                    return _shells[shellId.Index];
                foreach (var wire in sourceShell.WireEdges)
                    if (Matches(wire))
                        return _shells[shellId.Index];
                foreach (var side in sourceShell.Faces)
                    foreach (var loopId in _source.GetFace(side.Face).Loops)
                    {
                        var loop = _source.GetLoop(loopId);
                        if (vertex is not null && loop.Vertex == vertex)
                            return _shells[shellId.Index];
                        for (var i = 0; i < loop.TrimCount; i++)
                        {
                            var trim = loop.GetTrim(i);
                            if ((vertex is not null && trim.SingularVertex == vertex) || (trim.Edge is { } id && Matches(id)))
                                return _shells[shellId.Index];
                        }
                    }
            }
            return null;

            bool Matches(BrepEdgeId id)
            {
                if (edge == id)
                    return true;
                var curve = _source.GetEdge(id);
                return vertex is not null && (curve.StartVertex == vertex || curve.EndVertex == vertex);
            }
        }

        private void AddShell(BrepRegionId region, List<BrepFaceUse> faces, List<BrepEdgeId> wires)
        {
            _regions[region.Index].Shells.Add(new(_shells.Count));
            _shells.Add(new(region, faces, wires));
        }

        private static void AddLamina(List<BrepFaceUse> faces, BrepFaceId id)
        {
            faces.Add(new(id, false));
            faces.Add(new(id, true));
        }

        private sealed record SweepShell(BrepRegionId Region, List<BrepFaceUse> Faces, List<BrepEdgeId> Wires)
        {
            public BrepVertexId? Vertex { get; set; }
        }
        private sealed record SweepRegion(bool IsExterior, bool IsVoid, List<BrepShellId> Shells);
        private sealed record SweptWall(BrepFaceId Face, List<(SweepShell Exterior, bool Reversed)> Cells)
        {
            public SweepShell? LaminaShell { get; set; }
        }

        private readonly record struct SweepEdgeImage(BrepEdgeId Edge, bool Reversed);

        private readonly record struct SweepRail(BrepEdgeId Edge, bool Reversed, double Start, double End, bool Existing)
        {
            public BrepTrim Trim(double v, bool back)
            {
                var start = new Point3d(Start, v, 0);
                var end = new Point3d(End, v, 0);
                return new(Edge, null, Reversed ^ back, Reversed ? new LineSegment3d(end, start) : new LineSegment3d(start, end));
            }
        }
    }

    private sealed class SweepWallTrim(BrepEdge source, BSplineCurve section, double station, double tolerance) : ICurve3d
    {
        public double DomainStart => 0;
        public double DomainEnd => 1;

        public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side)
        {
            var original = source.Curve.EvaluateJet(source.Interval.Evaluate(parameter), side);
            var v = parameter is 0 or 1 ? parameter : Project(original.Position, parameter);
            var guide = section.EvaluateJet(v, side);
            var direction = guide.FirstDerivative;
            var speedSquared = direction.LengthSquared;
            if (!(speedSquared > 0 && double.IsFinite(speedSquared)))
                throw new ArithmeticException("A swept trim is stationary or exceeds double precision.");
            var acceleration = guide.SecondDerivative;
            var scale = source.Interval.Length;
            var first = original.FirstDerivative.Scale(scale).Dot(direction) / speedSquared;
            var second = original.SecondDerivative.Scale(scale).Scale(scale).Subtract(acceleration.Scale(first * first))
                .Dot(direction) / speedSquared;
            Vector3d? third = null;
            if (original.ThirdDerivative is { } from && guide.ThirdDerivative is { } to)
            {
                var residual = from.Scale(scale).Scale(scale).Scale(scale)
                    .Subtract(to.Scale(first * first * first)).Subtract(acceleration.Scale(3 * first * second));
                third = new(0, residual.Dot(direction) / speedSquared, 0);
            }
            return new(new(station, v, 0), new(0, first, 0), new(0, second, 0), third);
        }

        private double Project(Point3d position, double parameter)
        {
            var drop = section.DropPoint(position, new(InitialParameter: parameter)).Solution;
            if (drop is not { } match || match.Distance > tolerance)
                throw new ArithmeticException("The edge position could not be mapped into the ruled chart.");
            return match.Parameters.Min;
        }
    }
}
