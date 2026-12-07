// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_CrossBoundaryDerivsVectorField and N_CreateSkinSrfBoundaryDerivs in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Builds a linear surface strip from a boundary spline and transverse control vectors.</summary>
    /// <param name="boundary">The curve to place on the specified side of the strip.</param>
    /// <param name="vectorField">A curve in the same basis whose Cartesian controls supply displacement vectors.</param>
    /// <param name="side">The single parameter side where the boundary curve is placed.</param>
    /// <returns>A strip with unit transverse domain, the boundary's varying knots, and its weights on both rows.</returns>
    /// <remarks>
    /// The first partial in the increasing transverse direction is the spline with the supplied control
    /// vectors and the boundary's weights. The vector field's own weights are used only to express its
    /// Cartesian controls. The same vector signs apply on minimum and maximum sides.
    /// </remarks>
    /// <exception cref="ArgumentException">The boundary and field degrees or expanded knot vectors differ.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The value does not specify a single boundary side.</exception>
    /// <exception cref="ArithmeticException">An offset control point exceeds the finite coordinate range.</exception>
    public static BSplineSurface CreateCrossBoundaryDerivativeStrip(BSplineCurve boundary, BSplineCurve vectorField,
        SurfaceBoundarySides side)
    {
        ArgumentNullException.ThrowIfNull(boundary);
        ArgumentNullException.ThrowIfNull(vectorField);
        if (boundary.Degree != vectorField.Degree || !boundary.Knots.SequenceEqual(vectorField.Knots))
            throw new ArgumentException("The boundary and field must share the same degree and expanded knots.", nameof(vectorField));
        return BuildCrossBoundaryDerivativeStrip(boundary, vectorField.ControlPoints, default, side);
    }

    /// <summary>Builds a linear surface strip with a constant transverse partial.</summary>
    /// <param name="boundary">The curve to place on the specified side of the strip.</param>
    /// <param name="derivative">The finite nonzero vector in the increasing transverse direction.</param>
    /// <param name="side">The single parameter side where the boundary curve is placed.</param>
    /// <returns>A strip with unit transverse domain and the boundary's varying knots and weights.</returns>
    /// <exception cref="ArgumentException">The derivative is zero or nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The value does not specify a single boundary side.</exception>
    /// <exception cref="ArithmeticException">An offset control point exceeds the finite coordinate range.</exception>
    public static BSplineSurface CreateCrossBoundaryDerivativeStrip(BSplineCurve boundary, Vector3d derivative,
        SurfaceBoundarySides side)
    {
        ArgumentNullException.ThrowIfNull(boundary);
        if (derivative == default || !derivative.IsFinite)
            throw new ArgumentException("The constant strip derivative must be finite and nonzero.", nameof(derivative));
        return BuildCrossBoundaryDerivativeStrip(boundary, [], derivative, side);
    }

    private static BSplineSurface BuildCrossBoundaryDerivativeStrip(BSplineCurve boundary, ReadOnlySpan<Point3d> field,
        Vector3d constant, SurfaceBoundarySides side)
    {
        var (crossU, atStart) = side switch
        {
            SurfaceBoundarySides.MinimumU => (true, true),
            SurfaceBoundarySides.MaximumU => (true, false),
            SurfaceBoundarySides.MinimumV => (false, true),
            SurfaceBoundarySides.MaximumV => (false, false),
            _ => throw new ArgumentOutOfRangeException(nameof(side)),
        };
        var count = boundary.ControlPoints.Length;
        if (2L * count > Array.MaxLength)
            throw new ArgumentException("The strip control grid exceeds the supported array size.", nameof(boundary));

        var points = new Point3d[2 * count];
        var weights = boundary.Weights.IsEmpty ? [] : new double[points.Length];
        var crossStride = crossU ? count : 1;
        var varyingStride = crossU ? 1 : 2;
        var sign = atStart ? 1d : -1d;
        for (var i = 0; i < count; i++)
        {
            var index = i * varyingStride;
            var point = boundary.ControlPoints[i];
            var offset = DisplaceOffsetPoint(point, field.IsEmpty ? constant : field[i].OffsetFrom(default), sign);
            points[atStart ? index : index + crossStride] = point;
            points[atStart ? index + crossStride : index] = offset;
            if (weights.Length != 0)
                weights[index] = weights[index + crossStride] = boundary.Weights[i];
        }

        ReadOnlySpan<double> transverse = [0, 0, 1, 1];
        return crossU
            ? CreateUnclamped(1, boundary.Degree, points, transverse, boundary.Knots, weights)
            : CreateUnclamped(boundary.Degree, 1, points, boundary.Knots, transverse, weights);
    }
}
