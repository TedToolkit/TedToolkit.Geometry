namespace TedToolkit.Geometry;

/// <summary>A spatial control point written as a weighted numerator and a homogeneous weight.</summary>
/// <param name="Numerator">The three homogeneous coordinates, before division by the weight.</param>
/// <param name="Weight">The homogeneous weight. A zero weight may carry a nonzero numerator.</param>
public readonly record struct HomogeneousPoint3d(Vector3d Numerator, double Weight)
{
    /// <summary>Creates a control from a Cartesian point and a finite weight.</summary>
    /// <remarks>A zero weight produces the all-zero homogeneous control.</remarks>
    /// <exception cref="ArgumentException">A coordinate or the weight is nonfinite.</exception>
    /// <exception cref="ArithmeticException">A weighted coordinate exceeds the finite range or underflows to zero.</exception>
    public static HomogeneousPoint3d FromCartesian(Point3d point, double weight = 1)
    {
        if (!point.IsFinite)
            throw new ArgumentException("The point must be finite.", nameof(point));
        if (!double.IsFinite(weight))
            throw new ArgumentException("The weight must be finite.", nameof(weight));
        var numerator = point.OffsetFrom(default).Scale(weight);
        if (!numerator.IsFinite || (weight != 0 &&
            ((numerator.X == 0 && point.X != 0) || (numerator.Y == 0 && point.Y != 0) || (numerator.Z == 0 && point.Z != 0))))
            throw new ArithmeticException("The weighted coordinates exceed the available precision.");
        return new(numerator, weight);
    }

    /// <summary>Divides the numerator by the weight and returns the finite Cartesian point when one exists.</summary>
    /// <returns>False for a zero weight, nonfinite input, or a projection outside the finite range.</returns>
    public bool TryGetCartesianPoint(out Point3d point)
    {
        point = default;
        if (Weight == 0 || !double.IsFinite(Weight))
            return false;
        var projected = Numerator.Divide(Weight).AsPoint();
        if (!projected.IsFinite)
            return false;
        point = projected;
        return true;
    }
}
