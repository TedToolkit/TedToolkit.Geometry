// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts shell orientation and region classification in SmStitch, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public static partial class BrepStitcher
{
    internal const string AmbiguousMaterialSides = "A selected Boolean face must separate material from void.";

    internal static Brep AssembleSelectedBoundary(Brep boundary, CancellationToken cancellationToken) =>
        TryAssembleSelectedBoundary(boundary, cancellationToken) ?? throw new InvalidOperationException(AmbiguousMaterialSides);

    // Null means a closed selection whose region classification did not assign
    // exactly one material side per face. Open or inconsistent shells still throw.
    internal static Brep? TryAssembleSelectedBoundary(Brep boundary, CancellationToken cancellationToken) =>
        new StitchState(boundary, solid: true, wellFormed: true).TryAssembleFromSelectedSides(cancellationToken);

    private sealed partial class StitchState
    {
        private readonly HashSet<BrepRegionId> _collapsedRegions = [];

        public Brep? TryAssembleFromSelectedSides(CancellationToken cancellationToken)
        {
            for (var i = 0; i < _source.Faces.Length; i++)
                _changedFaces.Add(new(i));
            var components = FindEditedComponents(_loops, _edges.Count, preserveMaterialSides: true, cancellationToken);
            if (components.Any(component => !component.Closed))
                throw new InvalidOperationException("A selected Boolean shell does not enclose a finite volume.");
            var (shells, regions) = AssembleShells(components, _loops, [], [], outerFirst: true, cancellationToken);
            var materialUses = new int[_source.Faces.Length];
            foreach (var shell in shells)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!regions[shell.Region.Index].IsVoid)
                    foreach (var use in shell.Faces)
                        materialUses[use.Face.Index]++;
            }
            if (materialUses.Any(count => count != 1))
                return null;
            return new(_source.Vertices.ToArray(), [.. _edges], _loops, _source.Faces.ToArray(), shells, regions,
                tolerance: _source.Tolerance);
        }

        private Brep BuildBody() => BuildBody(false, out _, out _);

        private Brep BuildBody(bool preserveSourceData, out BrepEdgeId[] edgeMap, out BrepVertexId[] vertexMap)
        {
            vertexMap = new BrepVertexId[_vertexParent.Length];
            var vertices = new List<BrepVertex>();
            var ids = new Dictionary<BrepVertexId, BrepVertexId>();
            for (var i = 0; i < vertexMap.Length; i++)
            {
                var representative = Root(new(i));
                if (!ids.TryGetValue(representative, out var id))
                {
                    ids.Add(representative, id = new(vertices.Count));
                    var vertex = preserveSourceData || _vertexTolerances is not null
                        ? _source.GetVertex(representative) with { Point = Position(representative) }
                        : new BrepVertex(Position(representative));
                    if (_vertexTolerances is { } tolerances)
                        vertex = vertex with { Tolerance = tolerances[representative.Index] };
                    vertices.Add(vertex);
                }
                vertexMap[i] = id;
                if (preserveSourceData)
                {
                    var original = _source.GetVertex(new(i));
                    var vertex = vertices[id.Index];
                    var zone = Math.Max(vertex.Tolerance, original.Tolerance + 2 * vertex.Point.OffsetFrom(original.Point).Length);
                    vertices[id.Index] = vertex with { Tolerance = zone };
                }
            }

            edgeMap = new BrepEdgeId[_edges.Count];
            var edges = new List<BrepEdge>();
            for (var i = 0; i < edgeMap.Length; i++)
            {
                if (IsRemoved(new(i)))
                    continue;
                var edge = _edges[i];
                edgeMap[i] = new(edges.Count);
                edges.Add(edge with
                {
                    StartVertex = edge.StartVertex is { } a ? vertexMap[a.Index] : null,
                    EndVertex = edge.EndVertex is { } b ? vertexMap[b.Index] : null,
                });
            }
            var loops = new BrepLoop[_loops.Length];
            for (var i = 0; i < loops.Length; i++)
            {
                var input = _loops[i];
                var trims = new BrepTrim[input.TrimCount];
                for (var j = 0; j < trims.Length; j++)
                {
                    var trim = input.GetTrim(j);
                    if (trim.Edge is not { } edge)
                    {
                        trims[j] = trim with { SingularVertex = vertexMap[trim.SingularVertex!.Value.Index] };
                        continue;
                    }
                    trims[j] = trim with { Edge = edgeMap[edge.Index] };
                }
                loops[i] = new(trims, input.Vertex is { } point ? vertexMap[point.Index] : null);
            }

            var components = FindEditedComponents(loops, edges.Count, cancellationToken: _preparedCancellationToken);
            if (!_solid && _advanced is null && components.Count > 1)
                components = MergeVertexContacts(components, loops, edges);
            var (shells, regions) = AssembleShells(components, loops, edgeMap, vertexMap);
            BrepEdgeUseReference[]?[]? radial = null;
            if (preserveSourceData)
                for (var i = 0; i < _source.Edges.Length; i++)
                {
                    if (IsRemoved(new(i)) || _source.GetAuthoredRadialUses(i) is not { } cycle ||
                        _edgeFaces[i].Count != cycle.Length || cycle.Any(use =>
                        {
                            var loop = _source.GetFace(use.Face).Loops[use.LoopIndex];
                            return !ReferenceEquals(_loops[loop.Index], _source.GetLoop(loop));
                        }))
                        continue;
                    radial ??= new BrepEdgeUseReference[]?[edges.Count];
                    radial[edgeMap[i].Index] = cycle;
                }
            return new(vertices.ToArray(), edges.ToArray(), loops, _source.Faces.ToArray(), shells, regions, radial,
                tolerance: _source.Tolerance);
        }

        public static Brep MergeAdvancedShellContacts(Brep body, HashSet<BrepVertexId>? joinedVertices = null, bool preserveRadialUses = false)
        {
            var parents = Enumerable.Range(0, body.Shells.Length).ToArray();
            var atVertex = new Dictionary<(BrepRegionId, BrepVertexId), int>();
            for (var i = 0; i < parents.Length; i++)
            {
                var shell = body.Shells[i];
                foreach (var side in shell.Faces)
                    foreach (var loop in body.GetFace(side.Face).Loops)
                    {
                        var boundary = body.GetLoop(loop);
                        Connect(boundary.Vertex, shell.Region, i);
                        for (var j = 0; j < boundary.TrimCount; j++)
                        {
                            var trim = boundary.GetTrim(j);
                            if (trim.Edge is { } edge)
                                ConnectEdge(edge, shell.Region, i);
                            else
                                Connect(trim.SingularVertex, shell.Region, i);
                        }
                    }
                foreach (var edge in shell.WireEdges)
                    ConnectEdge(edge, shell.Region, i);
            }

            var groups = Enumerable.Range(0, parents.Length).GroupBy(Find).ToArray();
            if (groups.Length == parents.Length)
                return body;
            var shells = new List<BrepShell>();
            var memberships = Enumerable.Range(0, body.Regions.Length).Select(_ => new List<BrepShellId>()).ToArray();
            foreach (var group in groups)
            {
                var region = body.GetShell(new(group.Key)).Region;
                var faces = new List<BrepFaceUse>();
                var wires = new List<BrepEdgeId>();
                BrepVertexId? vertex = null;
                foreach (var index in group)
                {
                    var shell = body.GetShell(new(index));
                    faces.AddRange(shell.Faces);
                    wires.AddRange(shell.WireEdges);
                    vertex ??= shell.Vertex;
                }
                memberships[region.Index].Add(new(shells.Count));
                shells.Add(new(region, faces.Distinct().ToArray(), wires.Distinct().ToArray(), vertex));
            }
            var regions = body.Regions.ToArray().Select((region, i) =>
                new BrepRegion(region.IsExterior, memberships[i].ToArray(), region.IsVoid)).ToArray();
            var radial = preserveRadialUses ? Enumerable.Range(0, body.Edges.Length).Select(body.GetAuthoredRadialUses).ToArray() : null;
            return new(body.Vertices.ToArray(), body.Edges.ToArray(), body.Loops.ToArray(), body.Faces.ToArray(), shells.ToArray(), regions, radial,
                tolerance: body.Tolerance);

            void ConnectEdge(BrepEdgeId edgeId, BrepRegionId region, int shell)
            {
                var edge = body.GetEdge(edgeId);
                Connect(edge.StartVertex, region, shell);
                Connect(edge.EndVertex, region, shell);
            }

            void Connect(BrepVertexId? vertex, BrepRegionId region, int shell)
            {
                if (vertex is { } id && (joinedVertices is null || joinedVertices.Contains(id)) &&
                    !atVertex.TryAdd((region, id), shell))
                    parents[Find(shell)] = Find(atVertex[(region, id)]);
            }

            int Find(int index)
            {
                while (parents[index] != index)
                    index = parents[index];
                return index;
            }
        }

        private List<StitchedComponent> MergeVertexContacts(List<StitchedComponent> components, BrepLoop[] loops, List<BrepEdge> edges)
        {
            var parents = Enumerable.Range(0, components.Count).ToArray();
            var owners = new Dictionary<BrepVertexId, int>();
            for (var i = 0; i < components.Count; i++)
                foreach (var face in components[i].Front)
                    foreach (var id in _source.GetFace(face.Face).Loops)
                        foreach (var use in loops[id.Index].Edges)
                        {
                            var edge = edges[use.Edge.Index];
                            Connect(edge.StartVertex, i);
                            Connect(edge.EndVertex, i);
                        }
            return components.Select((component, i) => (component, Index: i)).GroupBy(item => Find(item.Index))
                .Select(group => new StitchedComponent(group.SelectMany(item => item.component.Front).ToArray(),
                    false, group.SelectMany(item => item.component.Exterior).ToArray(), default, default)).ToList();

            void Connect(BrepVertexId? vertex, int component)
            {
                if (vertex is { } id && !owners.TryAdd(id, component))
                    parents[Find(component)] = Find(owners[id]);
            }

            int Find(int index)
            {
                while (parents[index] != index)
                    index = parents[index];
                return index;
            }
        }

        private List<StitchedComponent> FindEditedComponents(BrepLoop[] loops, int edgeCount, bool preserveMaterialSides = false,
            CancellationToken cancellationToken = default)
        {
            var uses = new List<(int Face, bool Reversed)>[edgeCount];
            var faceEdges = new BrepEdgeUse[_source.Faces.Length][];
            for (var i = 0; i < faceEdges.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var entries = new List<BrepEdgeUse>();
                foreach (var id in _source.Faces[i].Loops)
                    foreach (var use in loops[id.Index].Edges)
                    {
                        entries.Add(use);
                        (uses[use.Edge.Index] ??= []).Add((i, use.IsReversed));
                    }
                faceEdges[i] = entries.ToArray();
            }

            var originalIsReversed = new bool[faceEdges.Length];
            var exteriorUses = new BrepFaceUse[faceEdges.Length][];
            var sourceExterior = _source.Shells.ToArray().Where(shell => _source.GetRegion(shell.Region).IsExterior)
                .SelectMany(shell => shell.Faces.ToArray()).ToLookup(use => use.Face);
            var hasBoundedSide = new bool[faceEdges.Length];
            foreach (var shell in _source.Shells)
                if (!_source.GetRegion(shell.Region).IsExterior)
                    foreach (var side in shell.Faces)
                        hasBoundedSide[side.Face.Index] = true;
            for (var i = 0; i < faceEdges.Length; i++)
            {
                exteriorUses[i] = sourceExterior[new(i)].ToArray();
                originalIsReversed[i] = exteriorUses[i].Length > 0 && exteriorUses[i][0].IsReversed;
            }

            var result = new List<StitchedComponent>();
            var orientation = new bool?[faceEdges.Length];
            foreach (var seed in _changedFaces.OrderBy(id => id.Index))
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (orientation[seed.Index].HasValue)
                    continue;
                var connected = new List<int> { seed.Index };
                orientation[seed.Index] = originalIsReversed[seed.Index];
                var closed = true;
                var consistent = true;
                var inherited = false;
                for (var i = 0; i < connected.Count; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var face = connected[i];
                    inherited |= hasBoundedSide[face];
                    foreach (var use in faceEdges[face])
                    {
                        var neighbors = uses[use.Edge.Index];
                        if (neighbors.Count == 2)
                        {
                            var first = neighbors[0];
                            var mate = first == (face, use.IsReversed) ? neighbors[1] : first;
                            var reverse = orientation[face]!.Value ^ (use.IsReversed == mate.Reversed);
                            Visit(mate.Face, reverse, compare: true);
                        }
                        else
                        {
                            closed = false;
                            foreach (var neighbor in neighbors)
                                Visit(neighbor.Face, originalIsReversed[neighbor.Face], compare: false);
                        }
                    }
                }

                if (!consistent && _wellFormed)
                    throw new ArgumentException("The sewn face sides do not have a consistent orientation.", "sources");
                var front = connected.Select(face => new BrepFaceUse(new(face), orientation[face]!.Value)).ToArray();
                if (_retainedOutwardSenses is { } held)
                {
                    if (!closed || !consistent || inherited || connected.Count != faceEdges.Length)
                        throw new InvalidOperationException("The prepared opening must close a single connected shell.");

                    // Opening the stock merged its two regions. Its held charts still have a
                    // known material side, which anchors edge-based orientation of the fill.
                    var flip = orientation[0]!.Value != held[0];
                    for (var face = 0; face < held.Length; face++)
                        if ((orientation[face]!.Value ^ flip) != held[face])
                            throw new InvalidOperationException("The sewn orientation changes a held material side.");
                    if (flip)
                        front = front.Select(Flip).ToArray();
                    result.Add(new(front, true, front, default, default));
                    continue;
                }
                if (inherited)
                {
                    var sides = front.SelectMany(use => hasBoundedSide[use.Face.Index]
                        ? exteriorUses[use.Face.Index] : new[] { use, Flip(use) }).ToList();
                    if (_advanced is { ManifoldOnly: false })
                        AbsorbOpenedRegions(front, sides, hasBoundedSide, loops);
                    result.Add(new(front, false, sides.Distinct().ToArray(), default, default));
                    continue;
                }
                if ((!_solid && _advanced is null) || !closed || !consistent)
                {
                    result.Add(new(front, false, [.. front, .. front.Select(Flip)], default, default));
                    continue;
                }

                var bounds = Bounds3d.Empty;
                foreach (var side in front)
                    foreach (var point in _source.GetFace(side.Face).Surface.ControlPoints)
                        bounds = bounds.Include(point);
                var witness = PointOnBoundary(_source.GetFace(front[0].Face), loops);
                var volume = bounds.HasPositiveVolume ? Flux(front, loops, bounds.Midpoint, bounds.Size.Length, winding: false) : 0;
                if (volume < 0)
                    front = front.Select(Flip).ToArray();
                var enclosesRegion = volume != 0 && double.IsFinite(volume);
                result.Add(new(front, enclosesRegion, enclosesRegion ? front : [.. front, .. front.Select(Flip)], bounds, witness,
                    InteriorIsVoid: preserveMaterialSides && volume < 0));

                void Visit(int neighbor, bool reverse, bool compare)
                {
                    if (orientation[neighbor] is { } found)
                    {
                        if (compare && found != reverse)
                            consistent = false;
                        return;
                    }
                    orientation[neighbor] = reverse;
                    connected.Add(neighbor);
                }
            }
            return result;
        }

        private void AbsorbOpenedRegions(BrepFaceUse[] component, List<BrepFaceUse> shell, bool[] hasBoundedSide, BrepLoop[] loops)
        {
            var faces = component.Select(use => use.Face).ToHashSet();
            var newFaces = component.Where(use => !hasBoundedSide[use.Face.Index]).ToArray();
            if (newFaces.Length == 0)
                return;
            for (var i = 0; i < _source.Regions.Length; i++)
            {
                var region = _source.Regions[i];
                if (region.IsVoid)
                    continue;
                var sides = region.Shells.ToArray().SelectMany(id => _source.GetShell(id).Faces.ToArray()).ToArray();
                if (!sides.Any(use => faces.Contains(use.Face)))
                    continue;

                var bounds = Bounds3d.Empty;
                foreach (var side in sides)
                    foreach (var control in _source.GetFace(side.Face).Surface.ControlPoints)
                        bounds = bounds.Include(control);

                // A new sheet in the material sector can connect its shell side to the exterior at the sewn edge.
                var joinedFromInside = newFaces.Any(use =>
                {
                    return _source.TryGetFaceInteriorPoint(use.Face, out var interior) &&
                        StrictlyEncloses(bounds, new(interior.Point)) &&
                        Math.Abs(Flux(sides, loops, interior.Point, bounds.Size.Length, winding: true)) > Math.Tau;
                });
                if (joinedFromInside)
                {
                    _collapsedRegions.Add(new(i));
                    shell.AddRange(sides.Where(use => faces.Contains(use.Face)));
                }
            }
        }

        private (BrepShell[] Shells, BrepRegion[] Regions) AssembleShells(List<StitchedComponent> components,
            BrepLoop[] loops, BrepEdgeId[] edgeMap, BrepVertexId[] vertexMap, bool outerFirst = false,
            CancellationToken cancellationToken = default)
        {
            var rebuilt = components.SelectMany(component => component.Front).Select(side => side.Face).ToHashSet();
            var shells = new List<BrepShell>();
            var regions = new List<RegionShells>();
            var regionMap = new BrepRegionId[_source.Regions.Length];
            regions.Add(new(true, []));
            for (var i = 0; i < regionMap.Length; i++)
            {
                var region = _source.Regions[i];
                if (!region.IsExterior && !_collapsedRegions.Contains(new(i)))
                {
                    regionMap[i] = new(regions.Count);
                    regions.Add(new(region.IsVoid, []));
                }
            }
            for (var i = 0; i < _source.Shells.Length; i++)
            {
                var shell = _source.Shells[i];
                var region = regionMap[shell.Region.Index];
                var sides = region.Index == 0 ? shell.Faces.ToArray().Where(use => !rebuilt.Contains(use.Face)).ToArray() :
                    shell.Faces.ToArray();
                var wires = _shellWires[i].Select(id => edgeMap[id.Index]).ToArray();
                if (sides.Length > 0 || wires.Length > 0 || shell.Vertex.HasValue)
                    AddShell(region, sides, wires, shell.Vertex is { } point ? vertexMap[point.Index] : null);
            }

            var inside = new BrepRegionId[components.Count];
            for (var i = 0; i < components.Count; i++)
                if (components[i].Closed)
                {
                    inside[i] = new(regions.Count);
                    regions.Add(new(components[i].InteriorIsVoid, []));
                }
            var parents = FindNestedParents(components, loops, cancellationToken);
            for (var i = 0; i < components.Count; i++)
            {
                var component = components[i];
                var outside = parents[i] < 0 ? new BrepRegionId(0) : inside[parents[i]];
                AddShell(outside, component.Exterior, []);
                if (component.Closed)
                {
                    var region = inside[i];
                    AddShell(region, component.Front.Select(Flip).ToArray(), [], putFirst: outerFirst);
                }
            }
            var bodyRegions = regions.Select((region, i) => new BrepRegion(i == 0, region.Shells.ToArray(), region.Void)).ToArray();
            return (shells.ToArray(), bodyRegions);

            void AddShell(BrepRegionId region, BrepFaceUse[] sides, BrepEdgeId[] wires, BrepVertexId? vertex = null, bool putFirst = false)
            {
                var owned = regions[region.Index].Shells;
                if (putFirst)
                    owned.Insert(0, new(shells.Count));
                else
                    owned.Add(new(shells.Count));
                shells.Add(new(region, sides, wires, vertex));
            }
        }

        private int[] FindNestedParents(List<StitchedComponent> components, BrepLoop[] loops, CancellationToken cancellationToken)
        {
            var parents = Enumerable.Repeat(-1, components.Count).ToArray();
            for (var i = 0; i < components.Count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var child = components[i];
                if (!child.Closed)
                    continue;
                var enclosingSize = double.PositiveInfinity;
                for (var j = 0; j < components.Count; j++)
                {
                    var parent = components[j];
                    if (!parent.Closed || !StrictlyEncloses(parent.Bounds, child.Bounds))
                        continue;
                    var size = parent.Bounds.Size.Length;
                    if (size < enclosingSize && Math.Abs(Flux(parent.Front, loops, child.Witness, size, winding: true)) > Math.Tau)
                    {
                        parents[i] = j;
                        enclosingSize = size;
                    }
                }
            }
            return parents;
        }

        private static bool StrictlyEncloses(Bounds3d outer, Bounds3d inner) =>
            outer.Min.X < inner.Min.X && outer.Min.Y < inner.Min.Y && outer.Min.Z < inner.Min.Z &&
            outer.Max.X > inner.Max.X && outer.Max.Y > inner.Max.Y && outer.Max.Z > inner.Max.Z;

        private static Point3d PointOnBoundary(BrepFace face, BrepLoop[] loops)
        {
            var surface = face.Surface;
            var domain = surface.ActiveSurfaceBounds;
            // A represented trim can lie just beyond the held chart. Another trim on the same face can supply the witness.
            foreach (var id in face.Loops)
            {
                var loop = loops[id.Index];
                for (var i = 0; i < loop.TrimCount; i++)
                {
                    var uv = Midpoint(loop.GetTrim(i).ParameterCurve);
                    if (domain.U.Contains(uv.X) && domain.V.Contains(uv.Y))
                        return surface.Evaluate(uv.X, uv.Y);
                }
            }

            var first = Midpoint(loops[face.Loops[0].Index].GetTrim(0).ParameterCurve);
            return surface.Evaluate(first.X, first.Y);

            static Point3d Midpoint(ICurve3d trim) => trim.Evaluate(double.Lerp(trim.DomainStart, trim.DomainEnd, .5));
        }

        private double Flux(BrepFaceUse[] sides, BrepLoop[] loops, Point3d origin, double scale, bool winding)
        {
            var total = 0d;
            foreach (var side in sides)
            {
                var face = _source.GetFace(side.Face);
                var surface = face.Surface;
                var uKnots = surface.KnotsU.Slice(surface.DegreeU, surface.ControlPointCountU - surface.DegreeU + 1).ToArray();
                var sum = 0d;
                foreach (var loop in face.Loops)
                    for (var i = 0; i < loops[loop.Index].TrimCount; i++)
                    {
                        var trim = loops[loop.Index].GetTrim(i);
                        var curve = trim.ParameterCurve;
                        var direction = trim.IsReversed ? -1 : 1;
                        var knots = curve is BSplineCurve spline
                            ? spline.Knots.Slice(spline.Degree, spline.ControlPoints.Length - spline.Degree + 1).ToArray()
                            : [curve.DomainStart, curve.DomainEnd];
                        for (var span = 1; span < knots.Length; span++)
                        {
                            if (knots[span] <= knots[span - 1])
                                continue;
                            foreach (var outer in GaussLegendreRule.GetNodes(winding ? 24 : 16))
                            {
                                var sample = outer.MapTo(knots[span - 1], knots[span]);
                                var uv = curve.EvaluateJet(sample.Location, SplineKnotSide.Right);
                                if (uv.FirstDerivative.Y == 0)
                                    continue;
                                var u = Math.Clamp(uv.Position.X, uKnots[0], uKnots[^1]);
                                var v = Math.Clamp(uv.Position.Y, surface.DomainV.Start, surface.DomainV.End);
                                double strip = 0;
                                for (var k = 1; k < uKnots.Length && uKnots[k - 1] < u; k++)
                                {
                                    var end = Math.Min(uKnots[k], u);
                                    if (end <= uKnots[k - 1])
                                        continue;
                                    foreach (var inner in GaussLegendreRule.GetNodes(winding ? 24 : 12))
                                    {
                                        var mapped = inner.MapTo(uKnots[k - 1], end);
                                        var jet = surface.EvaluateJet(mapped.Location, v);
                                        var r = jet.Position.OffsetFrom(origin).Divide(scale);
                                        var normal = jet.DerivativeU.Divide(scale).Cross(jet.DerivativeV.Divide(scale));
                                        var value = r.Dot(normal);
                                        if (winding)
                                        {
                                            var distance = r.Length;
                                            value /= distance * distance * distance;
                                        }
                                        strip += mapped.Weight * value;
                                    }
                                }
                                sum += direction * sample.Weight * uv.FirstDerivative.Y * strip;
                            }
                        }
                    }
                total += side.IsReversed ? -sum : sum;
            }
            return total;
        }

        private static Brep ClassifyVoids(Brep body)
        {
            if (body.Regions.Length <= 1 || !body.Regions.ToArray().Any(region => !region.IsExterior && region.IsVoid))
                return body;

            var adjacent = Enumerable.Range(0, body.Regions.Length).Select(_ => new HashSet<int>()).ToArray();
            var faceRegions = new Dictionary<BrepFaceId, int>();
            foreach (var shell in body.Shells)
                foreach (var use in shell.Faces)
                {
                    var current = shell.Region.Index;
                    if (!faceRegions.TryAdd(use.Face, current) && faceRegions[use.Face] != current)
                    {
                        var mate = faceRegions[use.Face];
                        adjacent[current].Add(mate);
                        adjacent[mate].Add(current);
                    }
                }

            var distances = Enumerable.Repeat(-1, body.Regions.Length).ToArray();
            var exterior = Array.FindIndex(body.Regions.ToArray(), region => region.IsExterior);
            if (exterior < 0)
                return body;
            var queue = new Queue<int>();
            queue.Enqueue(exterior);
            distances[exterior] = 0;
            while (queue.TryDequeue(out var region))
                foreach (var next in adjacent[region])
                    if (distances[next] < 0)
                    {
                        distances[next] = distances[region] + 1;
                        queue.Enqueue(next);
                    }

            var regions = body.Regions.ToArray();
            var changed = false;
            for (var i = 0; i < regions.Length; i++)
            {
                var region = regions[i];
                if (region.IsExterior || !region.IsVoid || distances[i] % 2 != 1 || adjacent[i].Any(neighbor => !body.Regions[neighbor].IsVoid))
                    continue;
                regions[i] = new(false, region.Shells.ToArray());
                changed = true;
            }
            return changed ? new(body.Vertices.ToArray(), body.Edges.ToArray(), body.Loops.ToArray(),
                body.Faces.ToArray(), body.Shells.ToArray(), regions) : body;
        }

        private static BrepFaceUse Flip(BrepFaceUse side) => side with { IsReversed = !side.IsReversed };

        private sealed record RegionShells(bool Void, List<BrepShellId> Shells);
        private sealed record StitchedComponent(BrepFaceUse[] Front, bool Closed, BrepFaceUse[] Exterior, Bounds3d Bounds, Point3d Witness,
            bool InteriorIsVoid = false);
    }
}
