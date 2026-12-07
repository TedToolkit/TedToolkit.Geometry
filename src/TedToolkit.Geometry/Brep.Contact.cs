namespace TedToolkit.Geometry;

/// <summary>The result of comparing two boundary representations at a model-space tolerance.</summary>
public enum BrepContactKind
{
    /// <summary>The distance search or material classification could not resolve the comparison.</summary>
    Undetermined,
    /// <summary>The boundaries are farther apart than the tolerance and neither body contains the other.</summary>
    Separated,
    /// <summary>The boundaries come within the tolerance or the bodies share material.</summary>
    Meets,
}

/// <summary>A point on a modeled face with the coordinates that locate it.</summary>
/// <param name="Face">The face ID in the associated snapshot.</param>
/// <param name="Parameters">The point's coordinates on the original face chart.</param>
/// <param name="Point">The evaluated position in model space.</param>
/// <remarks>On a trim, the coordinates represent a rounded point in the trim's certified parameter enclosure.
/// The distance upper bound includes the image of that enclosure on the original surface.</remarks>
public readonly record struct BrepBoundaryPoint(BrepFaceId Face, Point2d Parameters, Point3d Point);

/// <summary>A pair of points on the boundaries in operand order.</summary>
public readonly record struct BrepBoundaryWitness(BrepBoundaryPoint First, BrepBoundaryPoint Second);

/// <summary>Conservative bounds for the closest distance between the modeled face boundaries.</summary>
/// <param name="LowerBound">A nonnegative lower bound in model units.</param>
/// <param name="UpperBound">The outward-rounded witness distance, or positive infinity until a witness is found.</param>
/// <param name="Witness">The pair of face points that supplies the upper bound, when available.</param>
public readonly record struct BrepBoundaryDistance(double LowerBound, double UpperBound, BrepBoundaryWitness? Witness)
{
    /// <summary>Checks whether the interval has a finite witness and the requested width.</summary>
    /// <param name="accuracy">The positive finite relative width, interpreted as an absolute width below one model unit.</param>
    /// <exception cref="ArgumentOutOfRangeException">The requested accuracy is invalid.</exception>
    public bool IsAccurate(double accuracy)
    {
        if (!(accuracy > 0 && double.IsFinite(accuracy)))
            throw new ArgumentOutOfRangeException(nameof(accuracy));
        return MeetsWidth(accuracy);
    }

    internal bool MeetsWidth(double accuracy) => Witness.HasValue && double.IsFinite(UpperBound) &&
        0 <= LowerBound && LowerBound <= UpperBound &&
        ((RoundedInterval)UpperBound - LowerBound).High <= ((RoundedInterval)accuracy * Math.Max(1, UpperBound)).Low;
}

/// <summary>A material or boundary contact classification and its boundary distance evidence.</summary>
public readonly record struct BrepContactResult(BrepContactKind Kind, BrepBoundaryDistance BoundaryDistance);

public sealed partial class Brep
{
    /// <summary>Prepares this snapshot's face domains and trim enclosures for repeated comparisons.</summary>
    /// <exception cref="InvalidOperationException">This snapshot has no faces.</exception>
    public PreparedBrepContact PrepareContact() => new(this);

    /// <summary>Bounds the closest distance between the trimmed faces of two snapshots.</summary>
    /// <param name="other">The second snapshot.</param>
    /// <param name="accuracy">The positive finite width to try to prove, relative to the upper bound above one model unit.</param>
    /// <returns>The distance interval with any boundary witness found before the search limit.</returns>
    /// <exception cref="ArgumentNullException">The second snapshot is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The requested accuracy is invalid.</exception>
    /// <exception cref="InvalidOperationException">A snapshot has no faces.</exception>
    /// <exception cref="ArithmeticException">A required hull exceeds the available precision.</exception>
    public BrepBoundaryDistance GetBoundaryDistance(Brep other, double accuracy = 1e-6) =>
        PrepareContact().GetBoundaryDistance(other, accuracy);

    /// <summary>Classifies boundary proximity or shared material between two snapshots.</summary>
    /// <param name="other">The second snapshot.</param>
    /// <param name="tolerance">The positive finite model-space proximity threshold.</param>
    /// <returns>The classification and the boundary distance interval available at that threshold.</returns>
    /// <exception cref="ArgumentNullException">The second snapshot is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="InvalidOperationException">A snapshot has no faces.</exception>
    /// <exception cref="ArithmeticException">A required hull exceeds the available precision.</exception>
    public BrepContactResult ClassifyContact(Brep other, double tolerance) =>
        PrepareContact().ClassifyContact(other, tolerance);
}
