// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the record-coordinate entries in SolidCore's solidcore-ops/src/form_subdivision.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Ops;

/// <summary>Evaluates subdivision geometry from portable control coordinates.</summary>
public static class SubdivisionOperations
{
    /// <summary>Evaluates a Catmull–Clark step with caller-supplied incidence and reduction order.</summary>
    /// <param name="controls">The portable control positions.</param>
    /// <param name="faces">The oriented index cycles of the control faces.</param>
    /// <param name="edges">The ordered edge entries with face ownership.</param>
    /// <param name="incidentEdges">The ordered edge indices of each control.</param>
    /// <param name="cornerSharpness">One corner sharpness per control.</param>
    /// <param name="refined">The portable output coordinates in vertex, edge, and face order.</param>
    public static bool TryEvaluateStep(ReadOnlySpan<Coordinate3> controls, ReadOnlySpan<ImmutableArray<int>> faces,
        ReadOnlySpan<SubdivisionEdge> edges, ReadOnlySpan<ImmutableArray<int>> incidentEdges, ReadOnlySpan<double> cornerSharpness,
        out ImmutableArray<Coordinate3> refined)
    {
        refined = [];
        if ((long)controls.Length + edges.Length + faces.Length > CatmullClarkSubdivision3d.MaximumStepControls ||
            faces.Length > CatmullClarkSubdivision3d.MaximumStepFaces)
            return false;
        var points = new Point3d[controls.Length];
        for (var i = 0; i < points.Length; i++)
            points[i] = Read(controls[i]);
        if (!CatmullClarkSubdivision3d.TryEvaluateStep(points, faces, edges, incidentEdges, cornerSharpness, out var result))
            return false;
        refined = Write(result);
        return true;
    }

    /// <summary>Evaluates the limit position of each portable cage control in its original index order.</summary>
    /// <param name="cage">The portable control cage.</param>
    /// <param name="limits">The limit positions on success.</param>
    /// <param name="creases">Optional sharpnesses for existing edges.</param>
    /// <param name="cornerSharpness">An optional sharpness for each original control.</param>
    /// <exception cref="ArgumentException">The cage record is invalid.</exception>
    public static bool TryEvaluateLimitVertices(FormCageRecord cage, out ImmutableArray<Coordinate3> limits,
        ReadOnlySpan<SubdivisionCrease> creases = default, ReadOnlySpan<double> cornerSharpness = default)
    {
        limits = [];
        if (!CatmullClarkSubdivision3d.TryEvaluateLimitVertices(FormCageConverter.ToKernel(cage), out var result, creases, cornerSharpness))
            return false;
        limits = Write(result);
        return true;
    }
}
