// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the STEP model topology in solidcore-record/src/step/model.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record.Step;

/// <summary>The STEP representation item that supplies a local body.</summary>
public enum StepTopologyBodyKind { ManifoldSolid, SolidWithVoids, Faceted, ShellModel }

/// <summary>A topological vertex and the STEP instance supplying its point.</summary>
public readonly record struct StepTopologyVertex(ulong Id, ulong PointId);

/// <summary>One shared edge with the original endpoint order, curve reference, and sense.</summary>
public readonly record struct StepTopologyEdge(ulong Id, ulong StartVertexId, ulong EndVertexId, ulong CurveId, bool SameSense);

/// <summary>A boundary occurrence of an edge with the combined orientation of its wrappers.</summary>
public readonly record struct StepTopologyEdgeUse(ulong Id, ulong EdgeId, bool IsForward);

/// <summary>An authored loop before geometric repair or synthesis of polygon edges.</summary>
public abstract record StepTopologyLoop
{
    private StepTopologyLoop() { }

    /// <summary>The STEP loop instance.</summary>
    public abstract ulong Id { get; }

    /// <summary>An EDGE_LOOP with uses in authored order.</summary>
    public sealed record Edges(ulong LoopId, ImmutableArray<StepTopologyEdgeUse> Uses) : StepTopologyLoop
    {
        /// <inheritdoc />
        public override ulong Id => LoopId;
    }

    /// <summary>A VERTEX_LOOP with a single topological vertex.</summary>
    public sealed record Vertex(ulong LoopId, ulong VertexId) : StepTopologyLoop
    {
        /// <inheritdoc />
        public override ulong Id => LoopId;
    }

    /// <summary>A POLY_LOOP with its Cartesian point references in authored order.</summary>
    public sealed record Polygon(ulong LoopId, ImmutableArray<ulong> PointIds) : StepTopologyLoop
    {
        /// <inheritdoc />
        public override ulong Id => LoopId;
    }
}

/// <summary>A face bound, the loop it references, and its independent orientation.</summary>
public sealed record StepTopologyBound(ulong Id, bool IsOuter, bool IsForward, StepTopologyLoop Loop);

/// <summary>A face definition with its authored support and bound references.</summary>
/// <param name="Id">The referenced face or outermost oriented wrapper.</param>
/// <param name="BasisId">The unwrapped face instance.</param>
/// <param name="IsForward">The combined sense of the oriented face wrappers.</param>
/// <param name="SurfaceId">The surface instance, or null when a faceted face requires a plane inferred from its bounds.</param>
/// <param name="SameSense">True when the unwrapped face normal agrees with its support.</param>
/// <param name="Bounds">The face bounds in file order.</param>
public sealed record StepTopologyFace(ulong Id, ulong BasisId, bool IsForward, ulong? SurfaceId, bool SameSense,
    ImmutableArray<StepTopologyBound> Bounds);

/// <summary>A shell with its original face references, closure, and wrapper orientation.</summary>
/// <param name="Id">The shell instance, or null for a synthetic shell around a standalone face.</param>
/// <param name="BasisId">The unwrapped shell instance, or null for a synthetic shell.</param>
/// <param name="IsClosed">The authored closure of the shell.</param>
/// <param name="IsForward">The combined orientation through oriented shell wrappers.</param>
/// <param name="FaceIds">The face instance IDs in the order listed by the shell.</param>
public sealed record StepTopologyShell(ulong? Id, ulong? BasisId, bool IsClosed, bool IsForward, ImmutableArray<ulong> FaceIds);

/// <summary>One authored body with its incidence expressed in STEP instance IDs.</summary>
/// <param name="Id">The representation item or standalone face instance.</param>
/// <param name="Name">The name on the source entity, or null when absent or empty.</param>
/// <param name="Kind">The body kind. A standalone face is a shell model.</param>
/// <param name="Shells">Shells in authored order, with the outer shell first for a solid.</param>
/// <param name="Faces">Shared face definitions in first-use order, including oriented occurrences.</param>
/// <param name="Edges">Shared explicit edges in first-use order.</param>
/// <param name="Vertices">Shared topological vertices or polygon points in first-use order.</param>
public sealed record StepTopologyBody(ulong Id, string? Name, StepTopologyBodyKind Kind, ImmutableArray<StepTopologyShell> Shells,
    ImmutableArray<StepTopologyFace> Faces, ImmutableArray<StepTopologyEdge> Edges, ImmutableArray<StepTopologyVertex> Vertices);

/// <summary>A root whose authored topology could not be read.</summary>
public sealed record StepTopologyFailure(ulong Id, string EntityType, string Reason);

/// <summary>The authored local topology from a STEP file, with unresolved geometry IDs.</summary>
/// <param name="Header">The original Part 21 metadata and schema names.</param>
/// <param name="Bodies">Body and standalone face definitions in source ID order.</param>
/// <param name="Failures">Root failures in discovery order.</param>
/// <param name="RepresentationContexts">Explicit context instance IDs by representation item.</param>
/// <param name="DanglingReferences">Distinct pairs of referencing and missing instances.</param>
/// <param name="AssemblyInstanceCount">The number of assembly instances. The model remains in local coordinates.</param>
public sealed record StepTopologyFile(StepHeader Header, ImmutableArray<StepTopologyBody> Bodies, ImmutableArray<StepTopologyFailure> Failures,
    ImmutableSortedDictionary<ulong, ulong> RepresentationContexts, ImmutableArray<StepDanglingReference> DanglingReferences,
    int AssemblyInstanceCount)
{
    /// <summary>The units for bodies without an explicit representation context.</summary>
    public StepFileUnits FallbackUnits { get; init; } = new();

    /// <summary>The effective representation units of each successfully read body.</summary>
    public ImmutableSortedDictionary<ulong, StepFileUnits> BodyUnits { get; init; } = ImmutableSortedDictionary<ulong, StepFileUnits>.Empty;

    /// <summary>File-wide and per-body unit fallback diagnostics.</summary>
    public ImmutableArray<StepFileDiagnostic> UnitDiagnostics { get; init; } = [];

    /// <summary>The file's authored parameter curves and supporting face charts.</summary>
    public StepFileParameterCurveIndex ParameterCurves { get; init; } = StepFileParameterCurveIndex.Empty;
}
