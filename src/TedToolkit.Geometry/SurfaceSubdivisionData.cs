// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from the SmBezierAux2d topology and classification fields, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Specifies the parameter coordinate split by a subdivision node.</summary>
public enum SurfaceSplitAxis
{
    /// <summary>The node has no recorded split direction.</summary>
    None,

    /// <summary>The first child is to the left of the second in U.</summary>
    U,

    /// <summary>The first child is below the second in V.</summary>
    V,
}

/// <summary>Identifies one side of a subdivision node in the surface parameter domain.</summary>
public enum SurfaceSubdivisionSide
{
    /// <summary>The minimum U side.</summary>
    Left,

    /// <summary>The maximum U side.</summary>
    Right,

    /// <summary>The minimum V side.</summary>
    Bottom,

    /// <summary>The maximum V side.</summary>
    Top,
}

/// <summary>Represents the stored relationship of a subdivision node to the trim boundary.</summary>
public enum SurfaceNodeClassification
{
    /// <summary>The node has yet to be classified.</summary>
    Unknown,

    /// <summary>The node is classified as inside the trim.</summary>
    Inside,

    /// <summary>The node is classified as outside the trim.</summary>
    Outside,

    /// <summary>The node is classified as being on the trim boundary.</summary>
    Boundary,
}

/// <summary>Represents the UV subdivision path and trim state stored at a spatial tree node.</summary>
/// <remarks>The split and domain belong to this node. Use an independent data object for each node.</remarks>
public class SurfaceSubdivisionData
{
    /// <summary>Creates subdivision data for a finite parameter box.</summary>
    /// <param name="parameterBounds">The ordered U and V intervals of the node.</param>
    /// <param name="splitAxis">The split direction for its children, if present.</param>
    /// <exception cref="ArgumentException">The parameter bounds have reversed or nonfinite endpoints.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The split direction is undefined.</exception>
    public SurfaceSubdivisionData(Bounds2d parameterBounds, SurfaceSplitAxis splitAxis = SurfaceSplitAxis.None)
    {
        if (!parameterBounds.IsValid || !double.IsFinite(parameterBounds.U.Length) || !double.IsFinite(parameterBounds.V.Length))
            throw new ArgumentException("Surface parameter bounds must be finite and ordered.", nameof(parameterBounds));
        if (splitAxis is < SurfaceSplitAxis.None or > SurfaceSplitAxis.V)
            throw new ArgumentOutOfRangeException(nameof(splitAxis));

        ParameterBounds = parameterBounds;
        SplitAxis = splitAxis;
    }

    /// <summary>Gets the node's U and V bounds.</summary>
    public Bounds2d ParameterBounds { get; }

    /// <summary>Gets the split direction that orders the node's two children.</summary>
    public SurfaceSplitAxis SplitAxis { get; }

    /// <summary>Gets or sets the node's traversal mark.</summary>
    public bool IsMarked { get; set; }

    /// <summary>Gets or sets the node's trim classification.</summary>
    public SurfaceNodeClassification Classification { get; set; }

    /// <summary>Gets or sets the optional face associated with an inside classification.</summary>
    public object? Face { get; set; }
}
