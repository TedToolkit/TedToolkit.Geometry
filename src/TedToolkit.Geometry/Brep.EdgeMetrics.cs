// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SmApiEdgeBoundingBox and SmApiEdgeComputeLength in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Selects the geometry used to construct an axis-aligned B-rep bound.</summary>
public enum BrepBoundsMode
{
    /// <summary>Uses the inexpensive support enclosure.</summary>
    Loose,
    /// <summary>Uses topology points, coordinate extrema, and the native spline knot candidates.</summary>
    Tight,
}

public sealed partial class Brep
{
    /// <summary>Gets an axis-aligned box for an edge in model coordinates.</summary>
    /// <param name="edge">The edge ID in this snapshot.</param>
    /// <param name="mode">The support-enclosure or extremum-based calculation.</param>
    /// <returns>The bounds of the selected edge.</returns>
    /// <remarks>When the vertices alone do not enclose a spline edge, the native tight calculation
    /// also includes the final support knot and low-continuity knots, even beyond the edge interval.
    /// Other parameterized traces can require a bounded spline approximation.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID or mode is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry or its bounds exceed the available precision.</exception>
    public Bounds3d GetEdgeBounds(BrepEdgeId edge, BrepBoundsMode mode = BrepBoundsMode.Loose)
    {
        var entity = RequireEdgeForQuery(edge);
        if (mode is not (BrepBoundsMode.Loose or BrepBoundsMode.Tight))
            throw new ArgumentOutOfRangeException(nameof(mode));

        var vertices = Bounds3d.Empty;
        if (mode == BrepBoundsMode.Tight)
        {
            if (entity.StartVertex is { } start)
                vertices = vertices.Include(GetVertex(start).Point);
            if (entity.EndVertex is { } end)
                vertices = vertices.Include(GetVertex(end).Point);
        }
        return BrepCurveGeometry.GetBounds(entity, mode == BrepBoundsMode.Tight, vertices);
    }

    /// <summary>Measures the spatial arc length of the edge over its trimmed interval.</summary>
    /// <param name="edge">The edge ID in this snapshot.</param>
    /// <param name="accuracy">The positive finite absolute integration tolerance in model units.</param>
    /// <returns>The length of the included smooth spans. A zero-width interval has length zero.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID or accuracy is invalid.</exception>
    /// <exception cref="ArithmeticException">The length cannot be resolved to the requested accuracy.</exception>
    public double GetEdgeLength(BrepEdgeId edge, double accuracy = 1e-6)
    {
        var entity = RequireEdgeForQuery(edge);
        if (!(accuracy > 0 && double.IsFinite(accuracy)))
            throw new ArgumentOutOfRangeException(nameof(accuracy));
        return BrepCurveGeometry.GetLength(entity, accuracy);
    }
}
