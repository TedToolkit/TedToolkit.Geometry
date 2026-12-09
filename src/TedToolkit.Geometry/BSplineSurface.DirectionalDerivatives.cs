// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts evaluate_directional_derivs in solidcore/src/surface/surface/p1.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Evaluates the surface position and derivatives along a straight direction in its parameter domain.</summary>
    /// <param name="u">A finite parameter in the active U domain.</param>
    /// <param name="v">A finite parameter in the active V domain.</param>
    /// <param name="direction">The UV direction, normalized in parameter space when its length is at least 1e-12.</param>
    /// <param name="maximumOrder">The maximum differentiation order, from zero through three.</param>
    /// <param name="sideU">The side of an interior U knot. Endpoints use the in-domain side.</param>
    /// <param name="sideV">The side of an interior V knot. Endpoints use the in-domain side.</param>
    /// <returns>The position and derivatives through the requested order. A zero direction gives zero derivatives.</returns>
    /// <remarks>The calculation uses the actual partials of the selected spans, including on a singular boundary.
    /// Order zero evaluates the position alone.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A parameter, differentiation order, or knot side is invalid, or the direction has a nonfinite component when derivatives are requested.</exception>
    /// <exception cref="ArithmeticException">An evaluated partial or directional derivative is nonfinite.</exception>
    public DirectionalDerivatives3d EvaluateDirectionalDerivatives(double u, double v, Vector2d direction, int maximumOrder,
        SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right)
    {
        if (maximumOrder is < 0 or > 3)
            throw new ArgumentOutOfRangeException(nameof(maximumOrder));
        if (maximumOrder > 0 && (!double.IsFinite(direction.X) || !double.IsFinite(direction.Y)))
            throw new ArgumentOutOfRangeException(nameof(direction));

        var width = maximumOrder + 1;
        Span<Vector3d> partials = stackalloc Vector3d[9];
        var position = EvaluateDerivatives(u, v, maximumOrder, partials[..(width * (width + 1) / 2 - 1)], sideU, sideV);

        Span<Vector3d> evaluations = stackalloc Vector3d[16];
        var grid = evaluations[..(width * width)];
        grid[0] = new(position.X, position.Y, position.Z);
        var index = 0;
        for (var orderU = 0; orderU <= maximumOrder; orderU++)
            for (var orderV = orderU == 0 ? 1 : 0; orderV <= maximumOrder - orderU; orderV++)
                grid[orderU * width + orderV] = partials[index++];
        // SolidCore keeps the supplied direction when unitization refuses its small norm.
        var normalizeDirection = !direction.IsNearZero();
        if (!ParametricDirectionalDerivatives.TryEvaluateSurface(grid, maximumOrder, maximumOrder, direction, normalizeDirection,
            out var result))
            throw new ArithmeticException("A surface directional derivative exceeds the finite range.");
        return result;
    }
}
