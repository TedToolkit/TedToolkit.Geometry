// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology mapping from step-export/src/map.rs and solidcore-record/src/step/model.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record.Step;

public sealed partial class StepGeometryRecordReader
{
    private const int TopologyReferenceDepth = 64;

    /// <summary>Reads a topological vertex and the ID of its Cartesian point.</summary>
    /// <exception cref="StepGeometryDataException">The vertex or its point reference is invalid.</exception>
    public StepTopologyVertex ReadTopologyVertex(ulong id)
    {
        var vertex = TopologyEntity(id, "VERTEX_POINT");
        var point = ReferenceAt(vertex, 1, "vertex point");
        _ = Entity(point, "CARTESIAN_POINT");
        return new(id, point);
    }

    /// <summary>Reads an edge's authored endpoints, curve reference, and sense.</summary>
    /// <exception cref="StepGeometryDataException">The edge, its references, or its sense flag is invalid.</exception>
    public StepTopologyEdge ReadTopologyEdge(ulong id)
    {
        var edge = TopologyEntity(id, "EDGE_CURVE");
        return new(id, ReferenceAt(edge, 1, "edge start"), ReferenceAt(edge, 2, "edge end"),
            ReferencedGeometry(edge, 3, "edge curve"), ReadSense(edge, 4));
    }

    /// <summary>Reads an edge occurrence and combines the sense of its oriented wrappers, including SEAM_EDGE.</summary>
    /// <exception cref="StepGeometryDataException">The edge occurrence is invalid or exceeds the reference depth limit.</exception>
    public StepTopologyEdgeUse ReadTopologyEdgeUse(ulong id) => ReadTopologyEdgeUse(id, TopologyReferenceDepth);

    internal StepTopologyEdgeUse ReadTopologyEdgeUse(ulong id, int maxDepth)
    {
        // SEAM_EDGE inherits the edge element and orientation fields from ORIENTED_EDGE.
        var (edge, forward) = UnwrapTopology(id, "ORIENTED_EDGE", 3, 4, maxDepth, alternateWrapper: "SEAM_EDGE");
        if (edge.Name != "EDGE_CURVE")
            throw new StepGeometryDataException(edge.Id, "Expected an EDGE_CURVE.");
        return new(id, edge.Id, forward);
    }

    internal (ulong FaceId, bool IsForward) ResolveTopologyFace(ulong id, int maxDepth)
    {
        var (face, forward) = UnwrapTopology(id, "ORIENTED_FACE", 2, 3, maxDepth);
        return (face.Id, forward);
    }

    /// <summary>Reads the authored bounds of a face and any nested oriented face wrappers.</summary>
    /// <exception cref="StepGeometryDataException">A face, bound, loop, or applicable reference is invalid.</exception>
    /// <exception cref="NotSupportedException">The entity is outside the supported face and loop types.</exception>
    public StepTopologyFace ReadTopologyFace(ulong id)
    {
        var (face, forward) = UnwrapTopology(id, "ORIENTED_FACE", 2, 3, TopologyReferenceDepth);
        if (!IsTopologyFace(face.Name))
            throw Unsupported(face, "topology face");
        var members = TopologyReferences(face, 1, "face bound");
        var bounds = ImmutableArray.CreateBuilder<StepTopologyBound>(members.Length);
        foreach (var bound in members)
            bounds.Add(ReadTopologyBound(bound));
        var faceted = face.Name == "FACE";
        return new(id, face.Id, forward, faceted ? null : ReferencedGeometry(face, 2, "face support"),
            faceted || ReadSense(face, 3), bounds.MoveToImmutable());
    }

    private StepTopologyBound ReadTopologyBound(ulong id)
    {
        var bound = TopologyEntity(id);
        if (bound.Name is not ("FACE_BOUND" or "FACE_OUTER_BOUND"))
            throw Unsupported(bound, "face bound");
        var loop = TopologyEntity(ReferenceAt(bound, 1, "bound loop"));
        StepTopologyLoop definition = loop.Name switch
        {
            "EDGE_LOOP" => new StepTopologyLoop.Edges(loop.Id, ReadTopologyEdgeLoop(loop)),
            "VERTEX_LOOP" => new StepTopologyLoop.Vertex(loop.Id, ReferenceAt(loop, 1, "loop vertex")),
            "POLY_LOOP" => new StepTopologyLoop.Polygon(loop.Id, TopologyReferences(loop, 1, "polygon point")),
            _ => throw Unsupported(loop, "topology loop"),
        };
        return new(id, bound.Name == "FACE_OUTER_BOUND", ReadSense(bound, 2), definition);
    }

    private ImmutableArray<StepTopologyEdgeUse> ReadTopologyEdgeLoop(StepEntity loop)
    {
        var uses = TopologyReferences(loop, 1, "edge use");
        if (uses.IsEmpty)
            throw new StepGeometryDataException(loop.Id, "The edge loop is empty.");
        var records = ImmutableArray.CreateBuilder<StepTopologyEdgeUse>(uses.Length);
        foreach (var use in uses)
            records.Add(ReadTopologyEdgeUse(use));
        return records.MoveToImmutable();
    }

    /// <summary>Reads a shell's face references and combined wrapper orientation.</summary>
    /// <exception cref="StepGeometryDataException">A shell wrapper or face reference list is invalid.</exception>
    /// <exception cref="NotSupportedException">The entity is outside the supported shell types.</exception>
    public StepTopologyShell ReadTopologyShell(ulong id)
    {
        var shell = TopologyEntity(id);
        var forward = true;
        for (var depth = 0; depth <= TopologyReferenceDepth; depth++)
        {
            if (shell.Name is "CLOSED_SHELL" or "OPEN_SHELL")
                return new(id, shell.Id, shell.Name == "CLOSED_SHELL", forward, TopologyReferences(shell, 1, "shell face"));
            if (shell.Name is not ("ORIENTED_CLOSED_SHELL" or "ORIENTED_OPEN_SHELL"))
                throw Unsupported(shell, "topology shell");
            forward = forward == ReadSense(shell, 3);
            shell = TopologyEntity(ReferenceAt(shell, 2, "shell element"));
        }
        throw TopologyDepthError(id);
    }

    /// <summary>Reads the authored topology of one solid, surface model, or standalone face.</summary>
    /// <remarks>Edges and supports keep their STEP references. The reader preserves polygon points before generating edges.</remarks>
    /// <exception cref="StepGeometryDataException">A topology reference, list, or flag is invalid.</exception>
    /// <exception cref="NotSupportedException">The body or part of its topology uses an unsupported entity kind.</exception>
    public StepTopologyBody ReadTopologyBody(ulong id)
    {
        var entity = TopologyEntity(id);
        StepTopologyBodyKind kind;
        ImmutableArray<StepTopologyShell> shells;
        if (TryGetTopologyBodyKind(entity.Name, out kind))
        {
            var shellIds = kind switch
            {
                StepTopologyBodyKind.ShellModel => TopologyReferences(entity, 1, "surface model shell"),
                StepTopologyBodyKind.SolidWithVoids => [ReferenceAt(entity, 1, "solid outer shell"), .. TopologyReferences(entity, 2, "void shell")],
                _ => [ReferenceAt(entity, 1, "solid outer shell")],
            };
            shells = shellIds.Select(ReadTopologyShell).ToImmutableArray();
        }
        else if (IsTopologyFace(entity.Name) || entity.Name == "ORIENTED_FACE")
        {
            kind = StepTopologyBodyKind.ShellModel;
            shells = [new(null, null, false, true, [id])];
        }
        else
            throw Unsupported(entity, "topology body");

        var faces = ImmutableArray.CreateBuilder<StepTopologyFace>();
        var edges = ImmutableArray.CreateBuilder<StepTopologyEdge>();
        var vertices = ImmutableArray.CreateBuilder<StepTopologyVertex>();
        var seenFaces = new HashSet<ulong>();
        var seenEdges = new HashSet<ulong>();
        var seenVertices = new HashSet<ulong>();
        foreach (var shell in shells)
            foreach (var faceId in shell.FaceIds)
            {
                if (!seenFaces.Add(faceId))
                    continue;
                var face = ReadTopologyFace(faceId);
                faces.Add(face);
                foreach (var bound in face.Bounds)
                    switch (bound.Loop)
                    {
                        case StepTopologyLoop.Edges loop:
                            foreach (var use in loop.Uses)
                            {
                                if (!seenEdges.Add(use.EdgeId))
                                    continue;
                                var edge = ReadTopologyEdge(use.EdgeId);
                                AddVertex(edge.StartVertexId);
                                AddVertex(edge.EndVertexId);
                                edges.Add(edge);
                            }
                            break;
                        case StepTopologyLoop.Vertex loop:
                            AddVertex(loop.VertexId);
                            break;
                        case StepTopologyLoop.Polygon loop:
                            foreach (var point in loop.PointIds)
                                if (seenVertices.Add(point))
                                    vertices.Add(new(point, Entity(point, "CARTESIAN_POINT").Id));
                            break;
                    }
            }
        var name = (entity.Parameters.ElementAtOrDefault(0) as StepParameter.Text)?.Value;
        return new(id, string.IsNullOrEmpty(name) ? null : name, kind, shells, faces.ToImmutable(),
            edges.ToImmutable(), vertices.ToImmutable());

        void AddVertex(ulong vertexId)
        {
            if (seenVertices.Add(vertexId))
                vertices.Add(ReadTopologyVertex(vertexId));
        }
    }

    private (StepEntity Entity, bool Forward) UnwrapTopology(ulong id, string wrapper, int referenceIndex, int senseIndex,
        int maxDepth, string? alternateWrapper = null)
    {
        var current = id;
        var forward = true;
        for (var depth = 0; depth <= maxDepth; depth++)
        {
            var entity = TopologyEntity(current);
            if (entity.Name != wrapper && entity.Name != alternateWrapper)
                return (entity, forward);
            forward = forward == ReadSense(entity, senseIndex);
            current = ReferenceAt(entity, referenceIndex, "oriented topology element");
        }
        throw TopologyDepthError(id);
    }

    private StepEntity TopologyEntity(ulong id, string? expected = null)
    {
        var entity = Entity(id, expected);
        return entity.Records.Length == 1 ? entity : throw Unsupported(entity, "complex topology");
    }

    private static StepGeometryDataException TopologyDepthError(ulong id) =>
        new(id, "The topology references are nested too deeply.");

    private static ImmutableArray<ulong> TopologyReferences(StepEntity entity, int index, string role)
    {
        var values = ReadList(entity.Id, entity.Parameters.ElementAtOrDefault(index), role);
        var ids = ImmutableArray.CreateBuilder<ulong>(values.Length);
        foreach (var value in values)
            ids.Add(Reference(entity.Id, value, role));
        return ids.MoveToImmutable();
    }

    private static bool IsTopologyFace(string name) => name is "ADVANCED_FACE" or "FACE_SURFACE" or "FACE";

    internal static bool TryGetTopologyBodyKind(string name, out StepTopologyBodyKind kind)
    {
        switch (name)
        {
            case "MANIFOLD_SOLID_BREP":
                kind = StepTopologyBodyKind.ManifoldSolid;
                return true;
            case "BREP_WITH_VOIDS":
                kind = StepTopologyBodyKind.SolidWithVoids;
                return true;
            case "FACETED_BREP":
                kind = StepTopologyBodyKind.Faceted;
                return true;
            case "SHELL_BASED_SURFACE_MODEL":
                kind = StepTopologyBodyKind.ShellModel;
                return true;
        }
        kind = default;
        return false;
    }
}
