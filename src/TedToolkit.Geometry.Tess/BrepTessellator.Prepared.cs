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
    /// <remarks>After meshing, eligible interior stations on an affine planar boundary side may use their authored shared edge parameter in the returned corner UVs.</remarks>
    /// <seealso cref="TessellateAvailable"/>
    /// <exception cref="ArgumentNullException">The record or options are null.</exception>
    /// <exception cref="ArgumentException">The record cannot be reconstructed.</exception>
    /// <exception cref="NotSupportedException">The body has faces and none can be triangulated.</exception>
    public static BrepTessellationPlan PrepareAvailable(BrepRecord record, BrepTessellationOptions options)
    {
        ArgumentNullException.ThrowIfNull(record);
        ArgumentNullException.ThrowIfNull(options);
        return CreateAvailablePlan(record, options, keepTriangleParameters: true, checkAuthoredTrimRanges: true,
                useMeshRecovery: options.RecoverCrossingFaces)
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
        internal BrepTessellationPlan Capture(bool includeOpenGeometry) =>
            Capture(Build(includeOpenGeometry, evaluateNormals: false));

        internal BrepTessellationPlan Capture(BrepMesh mesh)
        {
            var held = new bool[mesh.Vertices.Length];
            foreach (var edge in mesh.EdgeVertices)
                foreach (var index in edge.AsSpan())
                    held[index] = true;
            foreach (var index in mesh.TopologicalVertices.AsSpan())
                if (index.HasValue)
                    held[index.Value] = true;

            var vertices = mesh.Vertices.Select(point => new BrepTessellationPlan.PlanVertex(null, default, point)).ToArray();
            var published = ImmutableArray.CreateBuilder<TriangleParameters>(mesh.Triangles.Length);
            var canReadAuthoredClocks = CheckAuthoredTrimRanges && _coincident.Count == 0 && _snapPositions.Count == 0;
            for (var first = 0; first < mesh.Triangles.Length;)
            {
                var faceIndex = mesh.Triangles[first].Face;
                var faceId = new BrepFaceId(faceIndex);
                var face = body.GetFace(faceId);
                var domain = face.Surface.ActiveSurfaceBounds;
                var period = face.Plane is null ? PeriodicFaceChart.FromSurface(face.Surface) : default;
                var authored = canReadAuthoredClocks && refusals?.CrossingFaces.ContainsKey(faceIndex) != true &&
                    face.Plane is { } plane && SurfaceMeshSizing.TryNormal(plane.AxisU, plane.AxisV, out _)
                    ? ReadPublishedBoundaryStations(faceId, face, domain) : null;
                do
                {
                    var triangle = mesh.Triangles[first];
                    var uv = _triangleParameters![first];
                    Assign(triangle.A, uv.A);
                    Assign(triangle.B, uv.B);
                    Assign(triangle.C, uv.C);
                    published.Add(authored is null ? uv : new(
                        authored.GetValueOrDefault((triangle.A, uv.A), uv.A),
                        authored.GetValueOrDefault((triangle.B, uv.B), uv.B),
                        authored.GetValueOrDefault((triangle.C, uv.C), uv.C)));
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
            return new(body, mesh with { Vertices = [] }, ImmutableArray.Create(vertices), published.MoveToImmutable(),
                ReadMeshOrientations(body), options is { IncludeCornerNormals: true } ? options.ChordTolerance : null, Transform3d.Identity);
        }
    }
}
