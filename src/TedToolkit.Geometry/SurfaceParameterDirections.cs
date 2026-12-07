// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts compute_param_direction in surface/surface/p1.rs and vec_lin_comb_two_vectors in geom/geom_utility/p1.rs.

namespace TedToolkit.Geometry;

/// <summary>Resolves spatial directions in a parametric surface's tangent basis.</summary>
public static class SurfaceParameterDirections
{
    /// <summary>Expresses the tangent-plane projection of a spatial direction in the original U and V units.</summary>
    /// <param name="surface">The support defining the tangent basis.</param>
    /// <param name="parameters">The location on the support.</param>
    /// <param name="direction">The finite model-space direction, including any component normal to the support.</param>
    /// <param name="parameterDirection">The unnormalized coefficients of the U and V partials on success.</param>
    /// <returns>True when the partials span a plane and the projected coefficients are within the kernel's usable range.</returns>
    /// <remarks>The support's ordinary first-derivative evaluation determines the basis, including the knot side.</remarks>
    /// <exception cref="ArgumentNullException">The support is null.</exception>
    /// <exception cref="ArgumentException">The direction is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The parameters are outside the support domain.</exception>
    /// <exception cref="ArithmeticException">The partial derivatives exceed the available precision.</exception>
    public static bool TryGetParameterDirection(this ISurface3d surface, Point2d parameters, Vector3d direction,
        out Vector2d parameterDirection)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (!direction.IsFinite)
            throw new ArgumentException("The direction must be finite.", nameof(direction));

        var (_, du, dv) = surface.EvaluateWithDerivatives(parameters.X, parameters.Y);
        return TryResolveParameterDirection(du, dv, direction, out parameterDirection);
    }

    internal static bool TryResolveParameterDirection(Vector3d du, Vector3d dv, Vector3d direction, out Vector2d parameterDirection)
    {
        parameterDirection = default;
        if (!du.IsFinite || !dv.IsFinite || !direction.IsFinite || du == default || dv == default)
            return false;

        var uScale = du.MaximumMagnitude;
        var vScale = dv.MaximumMagnitude;
        var u = du.Divide(uScale);
        var v = dv.Divide(vScale);
        if (!u.Cross(v).TryGetLengthAndDirection(out var area, out var normal))
            return false;
        if (direction == default)
            return true;

        // The dual tangent basis avoids subtracting nearly equal products of Gram matrix entries.
        var x = Coefficient(v.Cross(normal), uScale);
        var y = Coefficient(normal.Cross(u), vScale);
        const double maximumCoefficient = 1e12;
        if (!(Math.Abs(x) <= maximumCoefficient && Math.Abs(y) <= maximumCoefficient))
            return false;
        parameterDirection = new(x, y);
        return true;

        double Coefficient(Vector3d axis, double basisScale) => ScaledNumber.From(direction.X).Multiply(ScaledNumber.From(axis.X))
            .Add(ScaledNumber.From(direction.Y).Multiply(ScaledNumber.From(axis.Y)))
            .Add(ScaledNumber.From(direction.Z).Multiply(ScaledNumber.From(axis.Z)))
            .Divide(ScaledNumber.From(area)).Divide(ScaledNumber.From(basisScale)).ToDouble();
    }
}
