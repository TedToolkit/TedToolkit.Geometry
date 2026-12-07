// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts triangle_area_squared and triangle_decomposition in geom/geom_utility/p1.rs.

namespace TedToolkit.Geometry;

public static partial class PlanarGeometry
{
    /// <summary>Returns the squared area of the triangle through three spatial points.</summary>
    /// <returns>Zero for a collinear triangle, or positive infinity if the squared area exceeds the finite range.</returns>
    /// <exception cref="ArgumentException">A point is nonfinite.</exception>
    public static double TriangleAreaSquared(Point3d first, Point3d second, Point3d third)
    {
        if (!first.IsFinite || !second.IsFinite || !third.IsFinite)
            throw new ArgumentException("Triangle points must be finite.");
        var origin = ScaledVector3d.From(first.OffsetFrom(default));
        var left = ScaledVector3d.From(second.OffsetFrom(default)).Subtract(origin);
        var right = ScaledVector3d.From(third.OffsetFrom(default)).Subtract(origin);
        var cross = left.Cross(right);
        return cross.Dot(cross).Multiply(ScaledNumber.From(.25)).ToDouble();
    }

    /// <summary>Finds the apex of a triangle from its base and two leg lengths.</summary>
    /// <param name="baseLength">The finite base length, greater than the geometric zero tolerance.</param>
    /// <param name="leftLegLength">The finite positive distance from the left base endpoint to the apex.</param>
    /// <param name="rightLegLength">The finite positive distance from the right base endpoint to the apex.</param>
    /// <param name="apex">The foot measured from the left base endpoint and the nonnegative height on success.</param>
    /// <returns>False for invalid lengths, an insufficient combined leg length, or an unrepresentable result.</returns>
    public static bool TryGetTriangleApex(double baseLength, double leftLegLength, double rightLegLength, out Point2d apex)
    {
        apex = default;
        if (!(baseLength > EffectiveZero && double.IsFinite(baseLength) &&
                leftLegLength > 0 && double.IsFinite(leftLegLength) && rightLegLength > 0 && double.IsFinite(rightLegLength)))
            return false;
        var b = ScaledNumber.From(baseLength);
        var left = ScaledNumber.From(leftLegLength);
        var right = ScaledNumber.From(rightLegLength);
        var minimum = b.Add(ScaledNumber.From(EffectiveZero * (1 + baseLength)));
        if (left.Add(right).Subtract(minimum).Significand < 0)
            return false;

        var rightProjection = ScaledNumber.DifferenceOfProducts(right, right, left, left)
            .Add(b.Multiply(b)).Divide(b.Multiply(ScaledNumber.From(2)));
        if (!rightProjection.MagnitudeWithin(right))
            return false;
        var height = ScaledNumber.DifferenceOfProducts(right, right, rightProjection, rightProjection).SquareRoot().ToDouble();
        var along = b.Subtract(rightProjection).ToDouble();
        if (!(double.IsFinite(height) && double.IsFinite(along)))
            return false;
        apex = new(along, height);
        return true;
    }
}
