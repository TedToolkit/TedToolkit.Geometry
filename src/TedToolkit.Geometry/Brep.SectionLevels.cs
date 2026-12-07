// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Body::levels_along and math.rs::Transform::into_plane_frame in SolidCore.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Measures the signed extremes of this body along the normal of an oriented plane.</summary>
    /// <param name="origin">The finite reference point on the plane.</param>
    /// <param name="axisU">The first finite plane axis.</param>
    /// <param name="axisV">The second finite plane axis, independent of the first.</param>
    /// <returns>The minimum and maximum levels along the unit cross product of the axes.</returns>
    /// <remarks>The transformed body's tight bounds supply the levels in plane coordinates.</remarks>
    /// <exception cref="ArgumentException">The point or axes do not define a finite plane.</exception>
    /// <exception cref="ArithmeticException">The model-space levels cannot be evaluated.</exception>
    public ParameterInterval GetLevelsAlong(Point3d origin, Vector3d axisU, Vector3d axisV)
    {
        if (!origin.IsFinite || !axisU.IsFinite || !axisV.IsFinite || !axisU.TryUnitize(out var x) ||
            !x.Cross(axisV).TryUnitize(out var normal) ||
            !Frame3d.TryReadOrthonormalAxes(origin, x, normal.Cross(x), out var plane))
            throw new ArgumentException("Finite independent plane axes and a finite origin are required.");
        var bounds = Transform(Transform3d.FromFrame(plane.Inverse()), preserveTolerances: true).GetBounds(BrepBoundsMode.Tight);
        if (!bounds.IsValid || !double.IsFinite(bounds.Min.Z) || !double.IsFinite(bounds.Max.Z))
            throw new ArithmeticException("The body has no usable level interval.");
        return new(bounds.Min.Z, bounds.Max.Z);
    }

    /// <summary>Measures how far this body extends past a plane in a given direction.</summary>
    /// <param name="end">The finite point defining the reference plane.</param>
    /// <param name="direction">The forward direction, normalized for the measurement.</param>
    /// <returns>The forwardmost level, clamped to zero.</returns>
    /// <exception cref="ArgumentException">The end or direction is invalid.</exception>
    /// <exception cref="ArithmeticException">The body has no usable level interval.</exception>
    public double GetReachPast(Point3d end, Vector3d direction)
    {
        var (x, y) = SectionQueries.GetSquareAxes(direction);
        return Math.Max(0, GetLevelsAlong(end, x, y).Max);
    }
}
