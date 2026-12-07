// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's solidcore-ops/src/surface_cvs.rs::tied_points.

namespace TedToolkit.Geometry;

/// <summary>Reports the tie between the two spline faces of a shared edge.</summary>
public readonly record struct BrepControlSeam(BrepEdgeId Edge, BrepFaceId FirstFace, BrepFaceId SecondFace, SurfaceControlSeam Match);

/// <summary>Reports the incompatible edge that prevented a control-point edit.</summary>
public sealed class BrepControlSeamMismatchException : InvalidOperationException
{
    internal BrepControlSeamMismatchException(BrepEdgeId edge, SurfaceControlSeamMismatch mismatch)
        : base($"The control rows at edge {edge.Index} cannot move together ({mismatch.Kind}).")
    {
        Edge = edge;
        Mismatch = mismatch;
    }

    /// <summary>Gets the incompatible edge in the input snapshot.</summary>
    public BrepEdgeId Edge { get; }

    /// <summary>Gets the incompatibility between the two boundary rows.</summary>
    public SurfaceControlSeamMismatch Mismatch { get; }
}

public sealed partial class Brep
{
    /// <summary>Finds control point correspondences across edges used by two distinct whole-box spline faces.</summary>
    /// <returns>The shared edges in ID order. The two faces follow their order in each edge's radial uses.</returns>
    /// <remarks>Each edge reports its pairs or its incompatibility. The point comparison uses the larger of
    /// the edge and body tolerances. Seams and poles within one face are available on its spline surface.</remarks>
    public BrepControlSeam[] GetControlSeams() =>
        [.. ReadControlSeams(ReadControlFaces()).Select(seam => seam.Result)];

    private ControlNetFace?[] ReadControlFaces()
    {
        var faces = new ControlNetFace?[_faces.Length];
        for (var i = 0; i < _faces.Length; i++)
        {
            var face = _faces[i];
            try
            {
                faces[i] = new(face.NurbsForm, ReadSplineFaceSides(face));
            }
            catch (NotSupportedException)
            {
                // A trimmed or non-spline face does not supply a boundary control row.
            }
        }
        return faces;
    }

    private IEnumerable<ControlSeamEdge> ReadControlSeams(ControlNetFace?[] faces)
    {
        for (var i = 0; i < _edges.Length; i++)
        {
            var edge = new BrepEdgeId(i);
            if (ReadControlSeam(edge, faces) is { } seam)
                yield return seam;
        }
    }

    private ControlSeamEdge? ReadControlSeam(BrepEdgeId edge, ControlNetFace?[] faces)
    {
        var uses = GetRadialEdgeUses(edge);
        if (uses is not [var first, var second] || first.Face == second.Face ||
            faces[first.Face.Index] is not { } a || faces[second.Face.Index] is not { } b)
            return null;
        var sideA = a.Sides[first.TrimIndex].Side;
        var sideB = b.Sides[second.TrimIndex].Side;
        var match = a.Surface.MatchBoundaryControlPoints(sideA, b.Surface, sideB, Math.Max(Tolerance, GetEdge(edge).Tolerance));
        return new(new(edge, first.Face, second.Face, match), sideA, sideB);
    }

    private sealed record ControlNetFace(BSplineSurface Surface, SplineSheetSide[] Sides, Brep? EditableSheet = null, bool ChangesChart = false);

    private readonly record struct ControlSeamEdge(BrepControlSeam Result, SurfaceBoundarySides FirstSide, SurfaceBoundarySides SecondSide);
}
