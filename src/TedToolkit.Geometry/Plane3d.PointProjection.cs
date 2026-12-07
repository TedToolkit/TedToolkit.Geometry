// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts plane projection and implicit planes in SolidCore's nurbs/geom.rs. See NOTICE.

namespace TedToolkit.Geometry;

public readonly partial record struct Plane3d
{
    /// <summary>Projects a point orthogonally to this plane.</summary>
    /// <param name="point">The finite point to project.</param>
    /// <exception cref="ArgumentException">The point or plane is nonfinite, or the plane normal is zero.</exception>
    /// <exception cref="ArithmeticException">The projected point exceeds the finite range.</exception>
    public Point3d ProjectPoint(Point3d point)
    {
        if (!point.IsFinite)
            throw new ArgumentException("The projected point must be finite.", nameof(point));
        var normal = ReadUnitNormal();
        var position = ScaledVector3d.From(point.OffsetFrom(default));
        var origin = ScaledVector3d.From(Origin.OffsetFrom(default));
        return Line3d.ReadSpatialPoint(position.Subtract(normal.Scale(position.Subtract(origin).Dot(normal))));
    }

    /// <summary>Measures the signed distance from the plane, positive in the direction of its normal.</summary>
    /// <param name="point">A finite point.</param>
    /// <exception cref="ArgumentException">The point or plane is nonfinite, or the plane normal is zero.</exception>
    /// <exception cref="ArithmeticException">The signed distance exceeds the finite range.</exception>
    public double GetSignedDistanceTo(Point3d point)
    {
        if (!point.IsFinite)
            throw new ArgumentException("The point must be finite.", nameof(point));
        var normal = ReadUnitNormal();
        var offset = ScaledVector3d.From(point.OffsetFrom(default)).Subtract(ScaledVector3d.From(Origin.OffsetFrom(default)));
        return ReadPlaneCoefficient(offset.Dot(normal));
    }

    /// <summary>Returns the normalized normal and constant in the implicit plane equation.</summary>
    /// <returns>The unit normal and the offset <c>d</c> in <c>normal · point + d = 0</c>.</returns>
    /// <exception cref="ArgumentException">The plane is nonfinite or has a zero normal.</exception>
    /// <exception cref="ArithmeticException">The implicit offset exceeds the finite range.</exception>
    public (Vector3d Normal, double Offset) GetImplicitCoefficients()
    {
        var normal = ReadUnitNormal();
        var distance = ReadPlaneCoefficient(ScaledVector3d.From(Origin.OffsetFrom(default)).Dot(normal));
        return (normal.ToVector(), -distance);
    }

    internal ScaledVector3d ReadUnitNormal()
    {
        if (!Origin.IsFinite || !Normal.TryNormalizeDirection(out var unit))
            throw new ArgumentException("The plane requires a finite origin and nonzero finite normal.");
        return ScaledVector3d.From(unit);
    }

    private static double ReadPlaneCoefficient(ScaledNumber coefficient)
    {
        var value = coefficient.ToDouble();
        return double.IsFinite(value) ? value : throw new ArithmeticException("The plane coefficient exceeds the finite range.");
    }
}
