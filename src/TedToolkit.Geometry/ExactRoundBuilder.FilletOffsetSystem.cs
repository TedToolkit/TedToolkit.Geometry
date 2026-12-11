// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts GeometrySolver in blend/fillet_solver/surfaces.rs and the four-parameter
// constant_radius_load_jacobian in blend/fillet_standard_solver/p1.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>The installed offsets for a fillet solver or one of its blend geometries, in rail order.</summary>
public readonly record struct FilletOffsetSurfaces(OffsetSurface3d? First, OffsetSurface3d? Second);

/// <summary>The first offset point minus the second, its derivatives with respect to
/// (u1, v1, u2, v2), and whether all three components meet the convergence tolerance.</summary>
public sealed record FilletOffsetSystem(Vector3d Residual, DenseMatrix Jacobian, bool Converged);

public static partial class ExactRoundBuilder
{
    /// <summary>Loads the three constant-radius contact equations for two independent UV pairs.</summary>
    /// <remarks>On each rail, the selected geometry's installed surface takes precedence. If absent,
    /// the solver supplies the offset. Each signed radius is installed on its owner before evaluation,
    /// including when the equations subsequently fail. Prepared spline extensions stay with their bases.</remarks>
    /// <returns>True when the residual and Jacobian could be evaluated, including an unconverged iterate.</returns>
    public static bool TryEvaluateFilletOffsetSystem(ref FilletOffsetSurfaces solverSurfaces,
        ref FilletOffsetSurfaces geometrySurfaces, (double First, double Second) signedRadii,
        Point2d firstParameters, Point2d secondParameters, [NotNullWhen(true)] out FilletOffsetSystem? result,
        double convergenceTolerance = 1e-9)
    {
        if (!double.IsFinite(signedRadii.First) || !double.IsFinite(signedRadii.Second))
            throw new ArgumentOutOfRangeException(nameof(signedRadii));
        if (!double.IsFinite(firstParameters.X) || !double.IsFinite(firstParameters.Y))
            throw new ArgumentOutOfRangeException(nameof(firstParameters));
        if (!double.IsFinite(secondParameters.X) || !double.IsFinite(secondParameters.Y))
            throw new ArgumentOutOfRangeException(nameof(secondParameters));
        if (!(convergenceTolerance > 0 && double.IsFinite(convergenceTolerance)))
            throw new ArgumentOutOfRangeException(nameof(convergenceTolerance));
        result = null;
        ref var firstOwner = ref (geometrySurfaces.First is null ? ref solverSurfaces : ref geometrySurfaces);
        if (firstOwner.First is not { } first)
            return false;
        first = WithDistance(first, signedRadii.First);
        firstOwner = firstOwner with { First = first };
        ref var secondOwner = ref (geometrySurfaces.Second is null ? ref solverSurfaces : ref geometrySurfaces);
        if (secondOwner.Second is not { } second)
            return false;
        second = WithDistance(second, signedRadii.Second);
        secondOwner = secondOwner with { Second = second };

        try
        {
            var a = first.EvaluateWithDerivatives(firstParameters.X, firstParameters.Y);
            var b = second.EvaluateWithDerivatives(secondParameters.X, secondParameters.Y);
            var residual = a.Point.OffsetFrom(b.Point);
            if (!residual.IsFinite || TooSmall(a.DerivativeU) || TooSmall(a.DerivativeV) ||
                TooSmall(b.DerivativeU) || TooSmall(b.DerivativeV))
                return false;
            var matrix = new DenseMatrix(3, 4, [
                a.DerivativeU.X, a.DerivativeV.X, -b.DerivativeU.X, -b.DerivativeV.X,
                a.DerivativeU.Y, a.DerivativeV.Y, -b.DerivativeU.Y, -b.DerivativeV.Y,
                a.DerivativeU.Z, a.DerivativeV.Z, -b.DerivativeU.Z, -b.DerivativeV.Z]);
            var scaled = convergenceTolerance * (1 + Math.Max(Math.Abs(a.Point.X),
                Math.Max(Math.Abs(a.Point.Y), Math.Abs(a.Point.Z))));
            result = new(residual, matrix, Math.Abs(residual.X) < scaled && Math.Abs(residual.Y) < scaled &&
                Math.Abs(residual.Z) < scaled);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
        catch (NotSupportedException)
        {
            return false;
        }

        static bool TooSmall(Vector3d tangent) => !tangent.IsFinite || tangent.LengthSquared < 1e-24;

        static OffsetSurface3d WithDistance(OffsetSurface3d surface, double distance) =>
            distance == surface.Distance ? surface : surface.BasisExtension is { } extension
                ? new(surface.Basis, distance, extension) : new(surface.Basis, distance);
    }
}
