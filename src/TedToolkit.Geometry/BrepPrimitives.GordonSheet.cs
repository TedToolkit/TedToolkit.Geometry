// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/network.rs.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Creates a one-face sheet from a certified Gordon network.</summary>
    /// <param name="curvesAlongU">Two to 64 bounded curves running in U, in increasing V order.</param>
    /// <param name="curvesAlongV">Two to 64 bounded curves running in V, in increasing U order.</param>
    /// <param name="modelTolerance">The finite positive model-space distance limit.</param>
    /// <param name="cancellationToken">Cancels preparation, certification, and sheet construction.</param>
    /// <returns>The sheet and the certified distance bound for the original curves.</returns>
    /// <inheritdoc cref="BSplineSurface.CreateCertifiedGordonSurface" path="/exception"/>
    public static (Brep Sheet, double DeviationBound) CreateGordonSheet(ReadOnlySpan<ICurve3d> curvesAlongU,
        ReadOnlySpan<ICurve3d> curvesAlongV, double modelTolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default)
    {
        ValidateBoundarySheetTolerance(modelTolerance);
        var u = ReadFamily(curvesAlongU, nameof(curvesAlongU));
        var v = ReadFamily(curvesAlongV, nameof(curvesAlongV));
        var result = BSplineSurface.CreateCertifiedGordonSurface(u, v, modelTolerance, cancellationToken);
        return (BuildNaturalSurfaceSheet(result.Surface, [result.Surface], modelTolerance, cancellationToken), result.DeviationBound);

        BSplineCurve[] ReadFamily(ReadOnlySpan<ICurve3d> curves, string name)
        {
            if (curves.Length is < 2 or > 64)
                throw new ArgumentException("A Gordon family requires two to 64 curves.", name);
            var family = new BSplineCurve[curves.Length];
            for (var i = 0; i < family.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                family[i] = ReadBoundedSheetSpline(curves[i], modelTolerance, name);
            }
            return family;
        }
    }
}
