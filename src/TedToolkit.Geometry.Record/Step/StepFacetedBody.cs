// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the faceted geometry consumed by step-export/src/lib.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record.Step;

/// <summary>An oriented polygon loop on a faceted face.</summary>
/// <param name="Vertices">Indices into the body's position table in polygon order.</param>
/// <param name="IsOuter">Whether this is the outer bound.</param>
/// <param name="IsForward">Whether the face uses the polygon in its supplied direction.</param>
public sealed record StepFacetedBound(ImmutableArray<int> Vertices, bool IsOuter = true, bool IsForward = true);

/// <summary>A polygonal face with an outer bound and optional hole bounds.</summary>
public sealed record StepFacetedFace(ImmutableArray<StepFacetedBound> Bounds);

/// <summary>Polygonal faces in shell order and their declared closure.</summary>
public sealed record StepFacetedShell(ImmutableArray<StepFacetedFace> Faces, bool IsClosed);

/// <summary>Indexed polygonal geometry in millimeters for STEP faceted export.</summary>
public sealed record StepFacetedBody(ImmutableArray<Coordinate3> Vertices, ImmutableArray<StepFacetedShell> Shells, string Name = "")
{
    /// <summary>Builds faceted bodies from the vertex order of a prepared STEP B-rep model.</summary>
    /// <param name="model">The prepared material bodies and oriented shell boundaries.</param>
    /// <param name="name">The name to use on each output body.</param>
    /// <returns>One faceted body per prepared body, in model order.</returns>
    /// <remarks>Each loop uses the directed edge endpoints. For curved boundaries, use a tessellated mesh if chords must be sampled.</remarks>
    /// <exception cref="ArgumentNullException">The model or name is null.</exception>
    /// <exception cref="NotSupportedException">A bound has a single vertex or an edge without an endpoint.</exception>
    public static ImmutableArray<StepFacetedBody> FromBrep(StepBrepExportModel model, string name = "")
    {
        ArgumentNullException.ThrowIfNull(model);
        ArgumentNullException.ThrowIfNull(name);
        var geometry = model.Geometry;
        ImmutableArray<Coordinate3> vertices = [..geometry.Vertices.Select(vertex => vertex.Point)];
        return [..model.Bodies.Select(body => new StepFacetedBody(vertices, [..body.Shells.Select(MapShell)], name))];

        StepFacetedShell MapShell(StepBrepExportShell shell)
        {
            var faces = shell.IsClosed ? shell.Faces : shell.Faces.DistinctBy(face => face.FaceIndex);
            return new([..faces.Select(face => new StepFacetedFace([..face.Bounds.Select(MapBound)]))], shell.IsClosed);
        }

        StepFacetedBound MapBound(StepBrepExportBound bound)
        {
            if (bound.VertexIndex.HasValue)
                throw new NotSupportedException("A faceted face requires polygonal bounds.");
            return new([..bound.Edges.Select(use =>
            {
                var edge = geometry.Edges[use.EdgeIndex];
                return (use.IsForward ? edge.StartVertex : edge.EndVertex) ??
                    throw new NotSupportedException("A faceted bound requires an endpoint for every edge.");
            })], bound.IsOuter);
        }
    }
}
