// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts mesher/division.rs and the structured layouts in solidcore-tess/src/mesher/mod.rs.

namespace TedToolkit.Geometry.Tess;

/// <summary>Shares one face's unanchored divisions across its candidate layouts.</summary>
internal sealed class FaceGridDivision
{
    // Even a full opposite direction cannot exceed the point budget at this many lines.
    // The native planner permits one extra line. The managed bound includes both endpoints.
    private const int NeverThinned = StructuredFaceGrid.MaximumGridPoints / (SurfaceGridSubdivision.DefaultMaximumLines + 1);

    private readonly ISurface3d _surface;
    private readonly Bounds2d _domain;
    private readonly MeshTolerance _tolerance;
    private readonly double? _maximumLength;
    private double[]? _u;
    private double[]? _v;
    private bool _limited;

    internal FaceGridDivision(ISurface3d surface, Bounds2d domain, MeshTolerance tolerance, double? maximumLength,
        IReadOnlyList<Point2d> boundary)
    {
        _surface = surface;
        _domain = domain;
        _tolerance = tolerance;
        _maximumLength = maximumLength;

        // Name the grid cap even if the eventual layout takes both directions from the boundary.
        if (Lines(Coarser(boundary)) is { Length: > NeverThinned } &&
            Lines(SurfaceParameterAxis.U) is { } u && Lines(SurfaceParameterAxis.V) is { } v)
        {
            Thinning = NurbsMeshGrid.ThinFaceGrid(ref u, ref v);
            _u = u;
            _v = v;
        }
    }

    internal BrepFaceGridThinning? Thinning { get; }

    internal double[]? Lines(SurfaceParameterAxis axis)
    {
        if (_limited)
            return null;
        ref var lines = ref (axis == SurfaceParameterAxis.U ? ref _u : ref _v);
        if (lines is null)
        {
            lines = Divide(axis, []);
            _limited = lines is null;
        }
        return lines;
    }

    internal FaceChartGrid? CreateRectangularGrid(StructuredFaceGrid grid, int budget)
    {
        if (_limited || LayoutLines(SurfaceParameterAxis.U) is not { } u ||
            LayoutLines(SurfaceParameterAxis.V) is not { } v)
            return null;
        var alongU = u.Length > 2 && v.Length == 2;
        var alongV = v.Length > 2 && u.Length == 2;
        if ((alongU || alongV) && grid.Strip(alongU) is { } strip)
            return new([], strip);
        if ((long)Math.Max(1, u.Length - 2) * Math.Max(1, v.Length - 2) > budget)
            return null;
        return grid.Triangulate(StructuredFaceGrid.InteriorLines(u, _domain.U),
            StructuredFaceGrid.InteriorLines(v, _domain.V));

        // Aligned lines need only the anchored refinement. An unused full division cannot
        // limit this layout. An anchored refusal still permits a different layout to try.
        double[]? LayoutLines(SurfaceParameterAxis axis) =>
            grid.AlignedLines(axis == SurfaceParameterAxis.U) is { } anchors ? Divide(axis, anchors) : Lines(axis);
    }

    private double[]? Divide(SurfaceParameterAxis axis, ReadOnlySpan<double> anchors)
    {
        if (anchors.Length > SurfaceGridSubdivision.DefaultMaximumLines - 2)
            return null;
        var lines = SurfaceGridSubdivision.Divide(_surface, axis, _domain, _tolerance, _maximumLength, anchors: anchors);
        return lines.ReachedLimit ? null : lines.Parameters.ToArray();
    }

    private SurfaceParameterAxis Coarser(IReadOnlyList<Point2d> boundary)
    {
        // The native windows(2) counts consecutive pairs only. Break segment ties toward V.
        var alongU = 0;
        var alongV = 0;
        for (var i = 1; i < boundary.Count; i++)
        {
            var a = boundary[i - 1];
            var b = boundary[i];
            if (Math.Abs(b.X - a.X) * _domain.Height > Math.Abs(b.Y - a.Y) * _domain.Width)
                alongU++;
            else
                alongV++;
        }
        return alongV < alongU ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;
    }
}
