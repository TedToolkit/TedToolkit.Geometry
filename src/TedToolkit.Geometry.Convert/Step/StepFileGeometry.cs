// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the file geometry model and incidence in solidcore-record/src/step/model.rs and step-export/src/map.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Convert.Step;

/// <summary>An explicit STEP edge mapped to its spatial basis and endpoint parameters.</summary>
/// <param name="Source">The authored topological edge.</param>
/// <param name="Curve">The untrimmed basis curve in its original parameterization.</param>
/// <param name="SameSense">The source sense combined with the sense of surrounding curve trims.</param>
/// <param name="StartParameter">The parameter of the source start vertex.</param>
/// <param name="EndParameter">The parameter of the source end vertex.</param>
public sealed record StepMappedFileEdge(StepTopologyEdge Source, ICurve3d Curve, bool SameSense, double StartParameter, double EndParameter);

/// <summary>A segment derived from a POLY_LOOP and oriented by increasing source point IDs.</summary>
public sealed record StepMappedPolygonEdge(ulong StartPointId, ulong EndPointId, Line3d Curve);

/// <summary>One body with authored incidence and resolved local geometry.</summary>
/// <param name="Topology">The authored incidence in STEP instance IDs.</param>
/// <param name="Units">The selected representation units.</param>
/// <param name="Vertices">Vertex positions in millimeters by source ID.</param>
/// <param name="Edges">Basis curves and endpoint parameters by explicit edge ID.</param>
/// <param name="PolygonEdges">The shared derived polygon segments in first-use order. Their parameters span zero to one.</param>
/// <param name="FaceSurfaces">The support of each face, including its inferred plane for a faceted face.</param>
public sealed record StepMappedFileBody(StepTopologyBody Topology, StepFileUnits Units,
    ImmutableSortedDictionary<ulong, Point3d> Vertices, ImmutableSortedDictionary<ulong, StepMappedFileEdge> Edges,
    ImmutableArray<StepMappedPolygonEdge> PolygonEdges, ImmutableSortedDictionary<ulong, ISurface3d> FaceSurfaces);

/// <summary>A STEP file's authored topology and the bodies whose spatial geometry was resolved.</summary>
/// <param name="Source">The authored file topology, units, and parameter-curve index.</param>
/// <param name="Bodies">Successfully mapped bodies in source ID order.</param>
/// <param name="Failures">Topology and geometry failures scoped to their source body.</param>
public sealed record StepMappedFile(StepTopologyFile Source, ImmutableArray<StepMappedFileBody> Bodies,
    ImmutableArray<StepTopologyFailure> Failures)
{
    /// <summary>The parameter-curve index of the successfully mapped bodies, using their local units.</summary>
    public StepFileParameterCurveIndex ParameterCurves { get; init; } = StepFileParameterCurveIndex.Empty;
}
