// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SurfaceGridElement::from_leaf_data and Grid::expand_hierarchy_with in geom/grid.rs.

namespace TedToolkit.Geometry;

/// <summary>The geometric enclosures associated with a Bézier patch node of a surface subdivision.</summary>
public sealed class BezierSurfaceSubdivisionData : SurfaceSubdivisionData
{
    /// <summary>Creates the geometric data for a patch in the original surface parameters.</summary>
    /// <param name="parameterBounds">The finite ordered UV rectangle.</param>
    /// <param name="orientedBounds">The oriented enclosure of the patch.</param>
    /// <param name="normalDirections">The enclosure of its normal directions.</param>
    /// <param name="splitAxis">The split axis for child nodes, if present.</param>
    public BezierSurfaceSubdivisionData(Bounds2d parameterBounds, PseudoBox3d orientedBounds, PolarBox3d normalDirections,
        SurfaceSplitAxis splitAxis = SurfaceSplitAxis.None) : base(parameterBounds, splitAxis)
    {
        OrientedBounds = orientedBounds;
        NormalDirections = normalDirections;
    }

    /// <summary>Gets the oriented enclosure of the patch.</summary>
    public PseudoBox3d OrientedBounds { get; }

    /// <summary>Gets the enclosure of the patch's normal directions.</summary>
    public PolarBox3d NormalDirections { get; }
}

/// <summary>A prepared spline patch that can be registered in a voxel grid.</summary>
/// <typeparam name="T">The caller's surface identity.</typeparam>
/// <param name="Owner">The identity of the surface in the caller's model.</param>
/// <param name="Surface">The source spline in its original parameterization.</param>
/// <param name="ParameterBounds">The UV rectangle of the patch.</param>
/// <param name="Bounds">The unexpanded spatial bounds from the subdivision node.</param>
/// <param name="OrientedBounds">The oriented enclosure of the patch.</param>
/// <param name="NormalDirections">The enclosure of the patch's normal directions.</param>
/// <param name="Midpoint">The point evaluated at the center of the UV rectangle.</param>
/// <param name="MidpointDerivativeU">The first U partial at the center.</param>
/// <param name="MidpointDerivativeV">The first V partial at the center.</param>
/// <param name="MidpointNormal">The oriented normal at the center, or the raw cross product if recovery is unavailable.</param>
public readonly record struct SurfaceGridPatch<T>(T Owner, BSplineSurface Surface, Bounds2d ParameterBounds,
    Bounds3d Bounds, PseudoBox3d OrientedBounds, PolarBox3d NormalDirections, Point3d Midpoint,
    Vector3d MidpointDerivativeU, Vector3d MidpointDerivativeV, Vector3d MidpointNormal)
{
    /// <summary>Evaluates the cached midpoint data for a patch with known enclosures.</summary>
    /// <param name="owner">The identity of the surface in the caller's model.</param>
    /// <param name="surface">The source spline.</param>
    /// <param name="parameterBounds">A positive-area rectangle contained in the spline domain.</param>
    /// <param name="bounds">The finite, unexpanded spatial enclosure.</param>
    /// <param name="orientedBounds">The oriented enclosure.</param>
    /// <param name="normalDirections">The angular enclosure of the normal directions.</param>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentException">The source bounds are invalid or unbounded.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The UV rectangle is outside the support or has zero area.</exception>
    /// <exception cref="ArithmeticException">The midpoint or its derivatives are outside the finite numeric range.</exception>
    public static SurfaceGridPatch<T> FromLeafData(T owner, BSplineSurface surface, Bounds2d parameterBounds,
        Bounds3d bounds, PseudoBox3d orientedBounds, PolarBox3d normalDirections)
    {
        ArgumentNullException.ThrowIfNull(surface);
        var domain = surface.ValidateActiveDomain(parameterBounds, nameof(parameterBounds));
        if (!(domain.Width > 0 && domain.Height > 0 && double.IsFinite(domain.Width) && double.IsFinite(domain.Height)))
            throw new ArgumentOutOfRangeException(nameof(parameterBounds));
        if (!(bounds.IsValid && bounds.IsBounded && bounds.Min.IsFinite && bounds.Max.IsFinite))
            throw new ArgumentException("A finite spatial enclosure is required.", nameof(bounds));

        var um = double.Lerp(domain.Min.X, domain.Max.X, .5);
        var vm = double.Lerp(domain.Min.Y, domain.Max.Y, .5);
        const SplineKnotSide left = SplineKnotSide.Left;
        var (point, du, dv) = surface.EvaluateWithDerivatives(um, vm, left, left);
        var normal = du.Cross(dv);
        if (normal.Length > 1e-6 && normal.TryNormalizeDirection(out var unit))
            normal = unit;
        else if (surface.TryEvaluateNormal(um, vm, out var recovered, left, left))
            normal = recovered;
        if (!normal.IsFinite)
            throw new ArithmeticException("The patch normal exceeds double precision.");
        return new(owner, surface, domain, bounds, orientedBounds, normalDirections, point, du, dv, normal);
    }

    /// <summary>Prepares the lowest Bézier patches in a subdivision for registration in a voxel grid.</summary>
    /// <typeparam name="TNode">The type of the tree's subdivision data.</typeparam>
    /// <param name="owner">The identity of the surface in the caller's model.</param>
    /// <param name="surface">The source spline of the subdivision.</param>
    /// <param name="tree">A prepared tree with <see cref="BezierSurfaceSubdivisionData"/> at each patch node.</param>
    /// <param name="padding">The finite nonnegative expansion on each side of the registered world bounds.</param>
    /// <returns>The registered bounds and prepared patch payloads in tree registration order.</returns>
    /// <remarks>Nodes classified outside the trim are skipped. Patch data retains the original
    /// bounds, and voxel registration uses the expanded bounds.</remarks>
    /// <exception cref="ArgumentNullException">The surface or tree is null.</exception>
    /// <exception cref="ArgumentException">The tree is owned by a different spline or a node has invalid bounds.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The padding or a patch's UV rectangle is invalid.</exception>
    /// <exception cref="ArithmeticException">The midpoint data or padded bounds exceed double precision.</exception>
    public static VoxelGridElement<SurfaceGridPatch<T>>[] ExpandHierarchy<TNode>(T owner, BSplineSurface surface,
        SpatialTree<TNode> tree, double padding = 0) where TNode : SurfaceSubdivisionData
    {
        ArgumentNullException.ThrowIfNull(surface);
        ArgumentNullException.ThrowIfNull(tree);
        if (!(padding >= 0 && double.IsFinite(padding)))
            throw new ArgumentOutOfRangeException(nameof(padding));
        if (tree.Owner is BSplineSurface source && !ReferenceEquals(source, surface))
            throw new ArgumentException("The subdivision belongs to another surface.", nameof(tree));

        var patches = new List<VoxelGridElement<SurfaceGridPatch<T>>>();
        foreach (var node in tree.Nodes)
        {
            if (node.Data is not BezierSurfaceSubdivisionData data || node.FirstChild?.Data is BezierSurfaceSubdivisionData ||
                data.Classification == SurfaceNodeClassification.Outside)
                continue;
            var leaf = FromLeafData(owner, surface, data.ParameterBounds, node.Bounds, data.OrientedBounds, data.NormalDirections);
            var padded = node.Bounds.Expand(padding);
            if (!padded.Min.IsFinite || !padded.Max.IsFinite)
                throw new ArithmeticException("The padded patch bounds exceed double precision.");
            patches.Add(new(padded, leaf));
        }
        return patches.ToArray();
    }
}
