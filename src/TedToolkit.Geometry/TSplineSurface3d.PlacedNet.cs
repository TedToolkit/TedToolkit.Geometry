// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts engine/src/cmd/surface_tspline.rs::{create,net}, doc/src/tspline_surface.rs
// and doc/src/assembly.rs::apply_point.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A snapshot of the visible cage graph, all its controls and its surface picks in world coordinates.</summary>
/// <param name="DegreeU">Degree along rows.</param>
/// <param name="DegreeV">Degree along columns.</param>
/// <param name="Points">Placed Cartesian controls including the hidden frame, in local vertex order.</param>
/// <param name="Frame">Indices of the hidden controls in ascending order.</param>
/// <param name="Lines">Visible control pairs in vertex order, horizontal before vertical.</param>
/// <param name="Cells">World surface points with the authored parameter picks and control indices.</param>
public sealed record TSplineControlNet(int DegreeU, int DegreeV, ImmutableArray<Point3d> Points,
    ImmutableArray<int> Frame, ImmutableArray<(int From, int To)> Lines, ImmutableArray<TSplineCell> Cells);

public sealed partial class TSplineSurface3d
{
    /// <summary>Creates a local grid and its placement on a resolved construction plane.</summary>
    /// <param name="plane">The construction plane in the component that owns the feature.</param>
    /// <param name="width">Width along the first axis in model units.</param>
    /// <param name="height">Height along the second axis in model units.</param>
    /// <param name="placement">Rigid transform mapping the authored grid's corner into its component.</param>
    /// <param name="spansU">One through 64 visible columns.</param>
    /// <param name="spansV">One through 64 visible rows.</param>
    /// <param name="degree">One or three along both directions.</param>
    /// <param name="centred">Use the plane origin as the centre, or as the lower left corner when false.</param>
    /// <returns>The same local grid for either choice of origin.</returns>
    /// <exception cref="ArgumentException">An input dimension, degree, span count or resulting frame is invalid.</exception>
    /// <exception cref="NotSupportedException">A local control exceeds the editing bounds.</exception>
    public static TSplineSurface3d CreateFlatOnPlane(Frame3d plane, double width, double height, out Transform3d placement,
        int spansU = 4, int spansV = 4, int degree = 3, bool centred = true)
    {
        var cage = CreateFlat(width, height, spansU, spansV, degree);
        var corner = centred ? plane.EvaluatePlane(new(-width / 2, -height / 2)) : plane.Origin;
        var frame = new Transform3d(corner, plane.XAxis, plane.YAxis, plane.ZAxis);
        RequireFeaturePlacement(frame);
        placement = frame;
        return cage;
    }

    /// <summary>Reads all model-space controls and surface picks without baking either transform into the saved cage.</summary>
    /// <param name="placement">The feature's local-to-component frame.</param>
    /// <param name="componentToWorld">The enclosing component's affine map. Defaults to identity.</param>
    /// <returns>The control net and the limit point of each cell at its parameter midpoint.</returns>
    /// <remarks>The two placements are applied in order. Cell midpoints are evaluated on the placed rational cage.
    /// Visible and hidden control positions follow the authored Cartesian values.</remarks>
    /// <exception cref="ArgumentException">The frame, map or a resulting position is invalid.</exception>
    /// <exception cref="NotSupportedException">The local net exceeds the editing limits.</exception>
    /// <exception cref="ArithmeticException">A midpoint or surface value cannot be represented.</exception>
    public TSplineControlNet GetPlacedControlNet(Transform3d placement, Transform3d componentToWorld = default)
    {
        var placed = PlaceCage(placement);
        Span<double> matrix = stackalloc double[16];
        componentToWorld.CopyRowVectorMatrixTo(matrix);
        if (!(Math.Abs(matrix[3]) < 1e-9 && Math.Abs(matrix[7]) < 1e-9 &&
            Math.Abs(matrix[11]) < 1e-9 && Math.Abs(matrix[15] - 1) < 1e-9))
            throw new ArgumentException("The component transform must be affine.", nameof(componentToWorld));

        var points = ImmutableArray.CreateBuilder<Point3d>(_points.Length);
        foreach (var point in _points)
            points.Add(World(placement.Transform(point)));
        var frame = ImmutableArray.CreateBuilder<int>();
        var hidden = GetFrameVertices();
        for (var i = 0; i < hidden.Length; i++)
            if (hidden[i])
                frame.Add(i);
        var cells = placed.GetCells();
        for (var i = 0; i < cells.Length; i++)
            cells[i] = cells[i] with { Point = World(cells[i].Point) };
        return new(DegreeU, DegreeV, points.MoveToImmutable(), frame.ToImmutable(), [.. GetCageLines()], [.. cells]);

        Point3d World(Point3d point)
        {
            // The document applies the linear part before adding the occurrence origin.
            var result = componentToWorld.Transform(point.OffsetFrom(default))
                .Add(componentToWorld.Origin.OffsetFrom(default)).AsPoint();
            return result.IsFinite ? result : throw new ArgumentException("A world position is nonfinite.", nameof(componentToWorld));
        }
    }
}
