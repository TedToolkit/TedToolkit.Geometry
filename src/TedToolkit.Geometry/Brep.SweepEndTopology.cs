// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts same-dimension targets and SetSame in sweep/topology_sweep/engine.rs and topology_sweep.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Detached terminal topology and its same-dimension correspondence.</summary>
/// <param name="Source">The original snapshot that owns the map keys.</param>
/// <param name="Body">The detached snapshot that owns the map values.</param>
/// <param name="Vertices">The first copied vertex for each source vertex, including face and edge boundaries.</param>
/// <param name="Edges">The first copied edge for each source edge, including face boundaries.</param>
/// <param name="Faces">The copied face for each selected face.</param>
public sealed record BrepSweepEndCopy(Brep Source, Brep Body, ImmutableDictionary<BrepVertexId, BrepVertexId> Vertices,
    ImmutableDictionary<BrepEdgeId, BrepEdgeId> Edges, ImmutableDictionary<BrepFaceId, BrepFaceId> Faces);

public sealed partial class Brep
{
    /// <summary>Copies selected topology into a detached snapshot at the end of a translation.</summary>
    /// <param name="selection">Faces, edges and vertices belonging to this snapshot.</param>
    /// <param name="displacement">The finite model-space translation.</param>
    /// <returns>The copied sheets, wires and points, including their first correspondence to the source.</returns>
    /// <remarks>Each selected face forms a detached sheet with its trim chart. Explicit edges and vertices already
    /// copied as dependencies reuse their first images. An empty selection returns an empty B-rep.</remarks>
    /// <exception cref="ArgumentNullException">The selection is null.</exception>
    /// <exception cref="ArgumentException">The selection belongs to another snapshot or the translation is shorter than an entity requires.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The displacement is nonfinite.</exception>
    public BrepSweepEndCopy CopyTranslatedSweepEnd(BrepSweepSelection selection, Vector3d displacement)
    {
        ValidateSweepEndSelection(selection);
        return new SweepEndTopologyBuilder(this, ReadSweepTranslation(displacement), null, 0).Build(selection);
    }

    /// <summary>Copies selected topology into a detached snapshot at the end of a rotation.</summary>
    /// <param name="selection">Faces, edges and vertices belonging to this snapshot.</param>
    /// <param name="axis">A finite point and a nonzero direction defining the rotation axis.</param>
    /// <param name="angleRadians">The signed angle in radians with magnitude at most one turn.</param>
    /// <returns>The copied sheets, wires and points, including their first correspondence to the source.</returns>
    /// <remarks>Face charts and edge parameter units are retained. A complete turn can copy edges and vertices
    /// at their original positions. A stationary vertex can be retained as part of a copied face boundary.</remarks>
    /// <exception cref="ArgumentNullException">The selection is null.</exception>
    /// <exception cref="ArgumentException">The selection belongs to another snapshot or a selected entity has no terminal geometry.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The axis or angle is invalid.</exception>
    public BrepSweepEndCopy CopyRotatedSweepEnd(BrepSweepSelection selection, Line3d axis, double angleRadians)
    {
        ValidateSweepEndSelection(selection);
        var direction = SweepPathQueries.ReadRotationAxis(axis, angleRadians);
        var angle = Math.Abs(angleRadians);
        var motion = angle == Math.Tau ? Transform3d.Identity : Transform3d.Identity.Rotate(axis.Origin, direction, angle);
        return new SweepEndTopologyBuilder(this, motion, axis, angleRadians).Build(selection);
    }

    private void ValidateSweepEndSelection(BrepSweepSelection selection)
    {
        ArgumentNullException.ThrowIfNull(selection);
        if (!ReferenceEquals(this, selection.Source))
            throw new ArgumentException("The sweep selection belongs to a different B-rep snapshot.", nameof(selection));
    }

    private sealed class SweepEndTopologyBuilder(Brep source, Transform3d motion, Line3d? axis, double angle)
    {
        private readonly List<BrepVertex> _vertices = [];
        private readonly List<BrepEdge> _edges = [];
        private readonly List<BrepLoop> _loops = [];
        private readonly List<BrepFace> _faces = [];
        private readonly List<BrepVertexId[]> _faceVertices = [];
        private readonly List<BrepEdgeId> _wires = [];
        private readonly Dictionary<BrepVertexId, BrepVertexId> _vertexImages = [];
        private readonly Dictionary<BrepEdgeId, BrepEdgeId> _edgeImages = [];
        private readonly Dictionary<BrepFaceId, BrepFaceId> _faceImages = [];

        private Vector3d Displacement => motion.Origin.OffsetFrom(default);

        public BrepSweepEndCopy Build(BrepSweepSelection selection)
        {
            foreach (var id in selection.Faces)
                CopyFace(id);
            foreach (var id in selection.Edges)
                if (!_edgeImages.ContainsKey(id))
                    _wires.Add(CopyEdge(id, _edgeImages, _vertexImages, requireVertexMotion: true));
            foreach (var id in selection.Vertices)
                CopyVertex(id, _vertexImages, requireMotion: true);

            var shells = ReadShells();
            var region = new BrepRegion(true, Enumerable.Range(0, shells.Length).Select(index => new BrepShellId(index)).ToArray());
            var body = new Brep(_vertices.ToArray(), _edges.ToArray(), _loops.ToArray(), _faces.ToArray(), shells, [region], source.Tolerance);
            return new(source, body, _vertexImages.ToImmutableDictionary(), _edgeImages.ToImmutableDictionary(), _faceImages.ToImmutableDictionary());
        }

        private void CopyFace(BrepFaceId id)
        {
            if (axis.HasValue ? Math.Tau - Math.Abs(angle) < SweepFullTurnSlack : Displacement.Length < 2 * source.Tolerance)
                throw new ArgumentException("The sweep does not produce a terminal face.", "selection");
            var face = source.GetFace(id);
            var moved = MapFace(face, motion, reverse: false).WithMassAttribute(null);
            var vertices = new Dictionary<BrepVertexId, BrepVertexId>();
            var edges = new Dictionary<BrepEdgeId, BrepEdgeId>();
            var loops = new BrepLoopId[face.Loops.Length];
            for (var i = 0; i < loops.Length; i++)
            {
                var loop = source.GetLoop(face.Loops[i]);
                var trims = new BrepTrim[loop.TrimCount];
                for (var j = 0; j < trims.Length; j++)
                {
                    var trim = loop.GetTrim(j);
                    trims[j] = trim.Edge is { } edge
                        ? trim with { Edge = CopyEdge(edge, edges, vertices, requireVertexMotion: false) }
                        : trim with { SingularVertex = CopyVertex(trim.SingularVertex!.Value, vertices, requireMotion: false) };
                }
                var vertex = loop.Vertex is { } point ? CopyVertex(point, vertices, requireMotion: false) : (BrepVertexId?)null;
                loops[i] = new(_loops.Count);
                _loops.Add(new(trims, vertex));
            }
            _faceImages.Add(id, new(_faces.Count));
            _faces.Add(moved.WithLoops(loops, firstSideIsReversed: false));
            _faceVertices.Add([.. vertices.Values]);
        }

        private BrepEdgeId CopyEdge(BrepEdgeId id, Dictionary<BrepEdgeId, BrepEdgeId> images,
            Dictionary<BrepVertexId, BrepVertexId> vertices, bool requireVertexMotion)
        {
            if (images.TryGetValue(id, out var copy))
                return copy;
            var original = source.GetEdge(id);
            var ok = axis is { } line ? source.TryRotateEdge(id, line, angle, out var moved) :
                source.TryTranslateEdge(id, Displacement, out moved);
            if (!ok || moved is null || original.StartVertex is not { } first || original.EndVertex is not { } last)
                throw new ArgumentException("The sweep does not produce a terminal edge with endpoints.", "selection");

            var start = CopyVertex(first, vertices, requireVertexMotion);
            var end = CopyVertex(last, vertices, requireVertexMotion);
            copy = new(_edges.Count);
            _edges.Add(new(moved.Curve, moved.Interval, start, end)
            {
                CurveLabel = MapEdgeLabel(original.CurveLabel, motion),
                Tolerance = moved.Tolerance,
            });
            images.Add(id, copy);
            _edgeImages.TryAdd(id, copy);
            return copy;
        }

        private BrepVertexId CopyVertex(BrepVertexId id, Dictionary<BrepVertexId, BrepVertexId> images, bool requireMotion)
        {
            if (images.TryGetValue(id, out var copy))
                return copy;
            var original = source.GetVertex(id);
            BrepVertex moved;
            if (requireMotion)
            {
                var ok = axis is { } line ? source.TryRotateVertex(id, line, angle, out moved) :
                    source.TryTranslateVertex(id, Displacement, out moved);
                if (!ok)
                    throw new ArgumentException("The sweep does not produce a terminal vertex.", "selection");
            }
            else
            {
                var point = motion.Transform(original.Point);
                if (!point.IsFinite)
                    throw new ArithmeticException("The copied face boundary exceeds the finite coordinate range.");
                moved = original with { Point = point };
            }
            copy = new(_vertices.Count);
            _vertices.Add(moved with { MassAttribute = null });
            images.Add(id, copy);
            _vertexImages.TryAdd(id, copy);
            return copy;
        }

        private BrepShell[] ReadShells()
        {
            var vertexCount = _vertices.Count;
            var parents = Enumerable.Range(0, vertexCount + _faces.Count).ToArray();
            for (var i = 0; i < _faces.Count; i++)
                foreach (var vertex in _faceVertices[i])
                    parents[Root(vertex.Index)] = Root(vertexCount + i);
            foreach (var wire in _wires)
            {
                var edge = _edges[wire.Index];
                parents[Root(edge.StartVertex!.Value.Index)] = Root(edge.EndVertex!.Value.Index);
            }

            var components = new Dictionary<int, SweepEndComponent>();
            for (var i = 0; i < _faces.Count; i++)
                Component(vertexCount + i).Faces.AddRange([new(new(i), false), new(new(i), true)]);
            foreach (var wire in _wires)
                Component(_edges[wire.Index].StartVertex!.Value.Index).Wires.Add(wire);
            for (var i = 0; i < vertexCount; i++)
                if (!components.ContainsKey(Root(i)))
                    components.Add(i, new() { Vertex = new(i) });
            return components.Values.Select(component => new BrepShell(new(0), [.. component.Faces], [.. component.Wires], component.Vertex)).ToArray();

            int Root(int i)
            {
                while (parents[i] != i)
                {
                    parents[i] = parents[parents[i]];
                    i = parents[i];
                }
                return i;
            }

            SweepEndComponent Component(int i)
            {
                i = Root(i);
                if (!components.TryGetValue(i, out var component))
                    components.Add(i, component = new());
                return component;
            }
        }

        private sealed class SweepEndComponent
        {
            public List<BrepFaceUse> Faces { get; } = [];
            public List<BrepEdgeId> Wires { get; } = [];
            public BrepVertexId? Vertex { get; init; }
        }
    }
}
