// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/step_matrix.rs.

namespace TedToolkit.Geometry;

public readonly partial record struct Transform3d
{
    /// <summary>Creates the affine mapping of a three-dimensional STEP axis placement.</summary>
    /// <param name="origin">The placement origin in model units.</param>
    /// <param name="transform">The placement mapping on success.</param>
    /// <param name="axis">The Z direction. The default is global Z.</param>
    /// <param name="referenceDirection">The direction projected perpendicular to Z to form X. The default chooses a global axis.</param>
    /// <returns>True when the origin is finite and the supplied directions define a frame.</returns>
    public static bool TryCreateStepPlacement(Point3d origin, out Transform3d transform,
        Vector3d? axis = null, Vector3d? referenceDirection = null)
    {
        transform = Identity;
        if (!origin.IsFinite || !(axis ?? UnitZRow.Vector).TryUnitize(out var z))
            return false;
        var reference = referenceDirection ?? (Math.Abs(z.X) < .9 ? UnitXRow.Vector : UnitYRow.Vector);
        if (!reference.Subtract(z.Scale(reference.Dot(z))).TryUnitize(out var x))
            return false;
        transform = new(origin, x, z.Cross(x), z);
        return true;
    }

    /// <summary>Creates the affine mapping of a three-dimensional STEP Cartesian operator.</summary>
    /// <param name="origin">The image of the origin in model units.</param>
    /// <param name="transform">The operator mapping on success.</param>
    /// <param name="xAxis">The first direction. The default is global X.</param>
    /// <param name="yAxis">The second direction. The default is global Y.</param>
    /// <param name="zAxis">The third direction. The default is global Z.</param>
    /// <param name="scale">The scale for X and the default scale for Y and Z. The default is one.</param>
    /// <param name="scaleY">An independent scale for Y.</param>
    /// <param name="scaleZ">An independent scale for Z.</param>
    /// <returns>True when all directions can be normalized and the origin and nonzero scales are finite.</returns>
    /// <remarks>Directions are normalized independently and scales may be negative. Use <see cref="TryInvertAffine"/> to test invertibility.</remarks>
    public static bool TryCreateStepOperator(Point3d origin, out Transform3d transform, Vector3d? xAxis = null,
        Vector3d? yAxis = null, Vector3d? zAxis = null, double? scale = null, double? scaleY = null, double? scaleZ = null)
    {
        transform = Identity;
        var sx = scale ?? 1;
        var sy = scaleY ?? sx;
        var sz = scaleZ ?? sx;
        if (!origin.IsFinite || !IsScale(sx) || !IsScale(sy) || !IsScale(sz) ||
            !(xAxis ?? UnitXRow.Vector).TryUnitize(out var x) ||
            !(yAxis ?? UnitYRow.Vector).TryUnitize(out var y) ||
            !(zAxis ?? UnitZRow.Vector).TryUnitize(out var z))
            return false;
        var a = x.Scale(sx);
        var b = y.Scale(sy);
        var c = z.Scale(sz);
        if (!a.IsFinite || !b.IsFinite || !c.IsFinite)
            return false;
        transform = new(origin, a, b, c);
        return true;

        static bool IsScale(double value) => double.IsFinite(value) && value != 0;
    }

    /// <summary>Inverts an affine matrix using its linear determinant and translation.</summary>
    /// <param name="inverse">The inverse on success.</param>
    /// <returns>True when the homogeneous extension is affine, the determinant is finite and nonzero, and all inverse coefficients are finite.</returns>
    public bool TryInvertAffine(out Transform3d inverse)
    {
        inverse = Identity;
        if (XRow.W != 0 || YRow.W != 0 || ZRow.W != 0 || WRow.W != 1)
            return false;
        var x = YAxis.Cross(ZAxis);
        var y = ZAxis.Cross(XAxis);
        var z = XAxis.Cross(YAxis);
        var determinant = XAxis.Dot(x);
        if (!double.IsFinite(determinant) || determinant == 0)
            return false;
        var a = new Vector3d(x.X / determinant, y.X / determinant, z.X / determinant);
        var b = new Vector3d(x.Y / determinant, y.Y / determinant, z.Y / determinant);
        var c = new Vector3d(x.Z / determinant, y.Z / determinant, z.Z / determinant);
        var offset = a.Scale(Origin.X).Add(b.Scale(Origin.Y)).Add(c.Scale(Origin.Z)).Scale(-1);
        if (!a.IsFinite || !b.IsFinite || !c.IsFinite || !offset.IsFinite)
            return false;
        inverse = new(offset.AsPoint(), a, b, c);
        return true;
    }
}
