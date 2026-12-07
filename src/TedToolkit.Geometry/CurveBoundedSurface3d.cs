// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/curve_bounded_surface.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A surface with ordered spatial and parameter-space boundary curves.</summary>
/// <remarks>Evaluation follows the basis surface. The boundaries describe the trimmed region for topology consumers.</remarks>
public sealed class CurveBoundedSurface3d : ISurface3d
{
    /// <summary>Stores the basis and copies both boundary lists in their supplied order.</summary>
    /// <param name="basisSurface">The parameterized surface to evaluate.</param>
    /// <param name="spatialBoundaries">The model-space boundary curves.</param>
    /// <param name="parameterBoundaries">The curves in the UV chart of the basis.</param>
    /// <param name="implicitOuterBoundary">Whether the outer boundary comes from the basis surface.</param>
    /// <exception cref="ArgumentNullException">An argument or boundary curve is null.</exception>
    /// <exception cref="ArgumentException">A retained surface or boundary would exceed the supported geometry nesting depth.</exception>
    public CurveBoundedSurface3d(ISurface3d basisSurface, IEnumerable<ICurve3d> spatialBoundaries,
        IEnumerable<ICurve2d> parameterBoundaries, bool implicitOuterBoundary)
    {
        ArgumentNullException.ThrowIfNull(basisSurface);
        ArgumentNullException.ThrowIfNull(spatialBoundaries);
        ArgumentNullException.ThrowIfNull(parameterBoundaries);
        BasisSurface = basisSurface;
        SpatialBoundaries = CopyCurves(spatialBoundaries);
        ParameterBoundaries = CopyCurves(parameterBoundaries);
        GeometryDepth = GeometryNesting.Include(basisSurface, nameof(basisSurface));
        foreach (var curve in SpatialBoundaries)
            GeometryDepth = Math.Max(GeometryDepth, GeometryNesting.Include(curve, nameof(spatialBoundaries)));
        foreach (var curve in ParameterBoundaries)
            GeometryDepth = Math.Max(GeometryDepth, GeometryNesting.Include(curve, nameof(parameterBoundaries)));
        ImplicitOuterBoundary = implicitOuterBoundary;
    }

    /// <summary>Gets the basis surface.</summary>
    public ISurface3d BasisSurface { get; }

    /// <summary>Gets the model-space boundaries in authored order.</summary>
    public IReadOnlyList<ICurve3d> SpatialBoundaries { get; }

    /// <summary>Gets the parameter-space boundaries in authored order.</summary>
    public IReadOnlyList<ICurve2d> ParameterBoundaries { get; }

    /// <summary>Gets whether the basis surface supplies the outer boundary.</summary>
    public bool ImplicitOuterBoundary { get; }

    internal int GeometryDepth { get; }

    /// <inheritdoc/>
    public Point3d Evaluate(double u, double v) => BasisSurface.Evaluate(u, v);

    /// <inheritdoc/>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v) =>
        BasisSurface.EvaluateWithDerivatives(u, v);

    private static IReadOnlyList<T> CopyCurves<T>(IEnumerable<T> curves)
    {
        var copy = curves.ToArray();
        foreach (var curve in copy)
            ArgumentNullException.ThrowIfNull(curve);
        return Array.AsReadOnly(copy);
    }
}
