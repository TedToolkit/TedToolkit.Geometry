// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-tess/src/plan.rs and the CPU evaluator in solidcore/src/eval/plan.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    /// <summary>Prepares shared edge samples, face parameters, and triangle connectivity for repeated evaluation.</summary>
    /// <param name="record">The portable body.</param>
    /// <param name="options">The edge sampling, face refinement, and corner normal settings.</param>
    /// <param name="includeOpenGeometry">Includes sheet faces, wires, and standalone vertices when true.</param>
    /// <returns>The immutable evaluation plan.</returns>
    /// <exception cref="ArgumentNullException">The record or options are null.</exception>
    /// <exception cref="ArgumentException">The record cannot be reconstructed.</exception>
    /// <exception cref="NotSupportedException">A selected face cannot be triangulated.</exception>
    public static BrepTessellationPlan Prepare(BrepRecord record, BrepTessellationOptions options, bool includeOpenGeometry = false)
    {
        ArgumentNullException.ThrowIfNull(record);
        ArgumentNullException.ThrowIfNull(options);
        return new Plan(BrepConverter.ToKernel(record), options: options, keepTriangleParameters: true).Capture(includeOpenGeometry);
    }

    /// <summary>Prepares reusable evaluation data for the available faces and edges.</summary>
    /// <param name="record">The portable body with coherent topology references.</param>
    /// <param name="options">The edge sampling, face refinement, and corner normal settings.</param>
    /// <returns>The plan. Evaluation preserves the indexed refusals of unavailable geometry.</returns>
    /// <seealso cref="TessellateAvailable"/>
    /// <exception cref="ArgumentNullException">The record or options are null.</exception>
    /// <exception cref="ArgumentException">The record cannot be reconstructed.</exception>
    /// <exception cref="NotSupportedException">The body has faces and none can be triangulated.</exception>
    public static BrepTessellationPlan PrepareAvailable(BrepRecord record, BrepTessellationOptions options)
    {
        ArgumentNullException.ThrowIfNull(record);
        ArgumentNullException.ThrowIfNull(options);
        return CreateAvailablePlan(record, options, keepTriangleParameters: true, checkAuthoredTrimRanges: true)
            .Capture(includeOpenGeometry: true);
    }

    private static int[] ReadMeshOrientations(Brep body)
    {
        var orientations = new int[body.Faces.Length];
        foreach (var shell in body.Shells)
        {
            if (body.GetRegion(shell.Region).IsVoid)
                continue;
            foreach (var face in shell.Faces)
                orientations[face.Face.Index] += face.IsReversed ? 1 : -1;
        }
        return orientations;
    }

    private sealed partial class Plan
    {
        internal BrepTessellationPlan Capture(bool includeOpenGeometry)
        {
            var mesh = Build(includeOpenGeometry, evaluateNormals: false);
            var held = new bool[mesh.Vertices.Length];
            foreach (var edge in mesh.EdgeVertices)
                foreach (var index in edge.AsSpan())
                    held[index] = true;
            foreach (var index in mesh.TopologicalVertices.AsSpan())
                if (index.HasValue)
                    held[index.Value] = true;

            var vertices = mesh.Vertices.Select(point => new BrepTessellationPlan.PlanVertex(null, default, point)).ToArray();
            for (var first = 0; first < mesh.Triangles.Length;)
            {
                var faceIndex = mesh.Triangles[first].Face;
                var face = body.GetFace(new(faceIndex));
                var domain = face.Surface.ActiveSurfaceBounds;
                var period = face.Plane is null ? PeriodicFaceChart.FromSurface(face.Surface) : default;
                do
                {
                    var triangle = mesh.Triangles[first];
                    var uv = _triangleParameters![first];
                    Assign(triangle.A, uv.A);
                    Assign(triangle.B, uv.B);
                    Assign(triangle.C, uv.C);
                    first++;
                }
                while (first < mesh.Triangles.Length && mesh.Triangles[first].Face == faceIndex);

                void Assign(int index, Point2d parameters)
                {
                    if (held[index])
                        return;
                    held[index] = true;
                    var modeled = period.Wrap(parameters, domain);
                    // Constrained points can have a spatial witness other than their chart lift.
                    // Keep that witness so evaluation preserves the original welded snapshot exactly.
                    if (domain.Contains(modeled) && BrepTessellationPlan.EvaluateSurface(face, modeled) == mesh.Vertices[index])
                        vertices[index] = new(faceIndex, modeled, default);
                }
            }
            return new(body, mesh with { Vertices = [] }, ImmutableArray.Create(vertices), [.. _triangleParameters!],
                ReadMeshOrientations(body), options is { IncludeCornerNormals: true } ? options.ChordTolerance : null, Transform3d.Identity);
        }
    }
}
