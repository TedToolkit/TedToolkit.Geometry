using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Intersects the trimmed faces of two portable B-reps.</summary>
    /// <param name="first">The first snapshot.</param>
    /// <param name="second">The second snapshot, which can reference the first for a self query.</param>
    /// <param name="tolerance">The positive model-space tolerance. Defaults to the first body's tolerance.</param>
    /// <param name="cancellationToken">Cancels conversion or intersection.</param>
    /// <returns>The section curves and isolated point contacts with both face witnesses.</returns>
    public static BrepBoundaryIntersection IntersectBoundary(BrepRecord first, BrepRecord second, double? tolerance = null,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var a = BrepConverter.ToKernel(first, validateTopology: true);
        var b = ReferenceEquals(first, second) ? a : BrepConverter.ToKernel(second, validateTopology: true);
        return a.IntersectBoundary(b, tolerance, cancellationToken);
    }

    /// <summary>Intersects two selected trimmed faces in portable B-reps.</summary>
    /// <param name="first">The snapshot owning <paramref name="firstFace"/>.</param>
    /// <param name="firstFace">The face in the first snapshot.</param>
    /// <param name="second">The snapshot owning <paramref name="secondFace"/>.</param>
    /// <param name="secondFace">The face in the second snapshot.</param>
    /// <param name="tolerance">The positive model-space tolerance. Defaults to the first body's tolerance.</param>
    /// <param name="cancellationToken">Cancels conversion or intersection.</param>
    /// <returns>The trimmed section curves and isolated point contacts with both face witnesses.</returns>
    public static BrepBoundaryIntersection IntersectBoundary(BrepRecord first, BrepFaceId firstFace, BrepRecord second, BrepFaceId secondFace,
        double? tolerance = null, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var a = BrepConverter.ToKernel(first, validateTopology: true);
        var b = ReferenceEquals(first, second) ? a : BrepConverter.ToKernel(second, validateTopology: true);
        return a.IntersectBoundary(firstFace, b, secondFace, tolerance, cancellationToken);
    }

    /// <summary>Intersects a portable spatial curve with the trimmed faces of a B-rep.</summary>
    /// <param name="body">The input snapshot.</param>
    /// <param name="curve">The spatial curve record.</param>
    /// <param name="tolerance">The nonnegative finite model-space tolerance for finding and grouping contacts.</param>
    /// <param name="curveDomain">The closed range to search, or the curve's finite active range.</param>
    /// <param name="trimTolerance">The nonnegative finite model-space tolerance for trim membership.</param>
    /// <returns>Spatial point and overlap groups, and certified line tolerance-contact ranges with their source face IDs.</returns>
    /// <inheritdoc cref="Brep.IntersectCurve(ICurve3d, double, ParameterInterval?, double)" path="/exception"/>
    public static BrepCurveIntersectionResult IntersectCurve(BrepRecord body, CurveRecord curve, double tolerance = .001,
        ParameterInterval? curveDomain = null, double trimTolerance = 1e-5) =>
        BrepConverter.ToKernel(body, validateTopology: true).IntersectCurve(CurveConverter.ToKernel(curve), tolerance, curveDomain, trimTolerance);

    /// <summary>Intersects a portable spatial curve with a selected trimmed face.</summary>
    /// <param name="body">The input snapshot.</param>
    /// <param name="face">The selected face ID in the snapshot.</param>
    /// <param name="curve">The spatial curve record.</param>
    /// <param name="tolerance">The nonnegative finite model-space intersection tolerance.</param>
    /// <param name="curveDomain">The closed range to search, or the curve's finite active range.</param>
    /// <param name="trimTolerance">The nonnegative finite model-space tolerance for trim membership.</param>
    /// <returns>Isolated face contacts, overlaps, and certified line tolerance-contact ranges clipped to the face trims.</returns>
    /// <inheritdoc cref="Brep.IntersectCurve(BrepFaceId, ICurve3d, double, ParameterInterval?, double)" path="/exception"/>
    public static CurveSurfaceIntersectionResult IntersectCurve(BrepRecord body, BrepFaceId face, CurveRecord curve, double tolerance = .001,
        ParameterInterval? curveDomain = null, double trimTolerance = 1e-5) =>
        BrepConverter.ToKernel(body, validateTopology: true).IntersectCurve(face, CurveConverter.ToKernel(curve), tolerance, curveDomain, trimTolerance);
}
