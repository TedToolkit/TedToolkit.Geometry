using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Projects a portable curve along a direction and clips the results to the receiving faces.</summary>
    /// <param name="body">The input B-rep record.</param>
    /// <param name="curve">The bounded source curve record.</param>
    /// <param name="direction">The finite projection direction, normalized internally.</param>
    /// <param name="distance">The optional signed projection distance. An omitted distance searches in both directions.</param>
    /// <param name="faces">The receiving face IDs. An empty selection visits all faces.</param>
    /// <param name="tolerance">The positive finite model-space tolerance.</param>
    /// <param name="cancellationToken">Cancels conversion and projection.</param>
    /// <returns>The projected curves with their face and source projection traces.</returns>
    /// <inheritdoc cref="Brep.ProjectCurve" path="/exception"/>
    public static BrepProjectedCurve[] ProjectCurve(BrepRecord body, CurveRecord curve, Vector3d direction, double? distance = null,
        ReadOnlySpan<BrepFaceId> faces = default, double? tolerance = null, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var source = BrepConverter.ToKernel(body, validateTopology: true);
        return source.ProjectCurve(CurveConverter.ToKernel(curve), direction, distance, faces, tolerance, cancellationToken);
    }

    /// <summary>Projects a portable curve, partitions the receiving faces, and optionally removes one side.</summary>
    /// <param name="body">The input B-rep record.</param>
    /// <param name="curve">The bounded source curve record.</param>
    /// <param name="direction">The finite projection direction.</param>
    /// <param name="reference">The finite reference point, ignored when splitting.</param>
    /// <param name="mode">Chooses which side to retain.</param>
    /// <param name="tolerance">The optional model-space tolerance.</param>
    /// <param name="cancellationToken">Cancels conversion and trimming.</param>
    /// <returns>The projected trim result as a portable record.</returns>
    /// <inheritdoc cref="Brep.ProjectAndTrim" path="/exception"/>
    public static BrepRecord ProjectAndTrim(BrepRecord body, CurveRecord curve, Vector3d direction, Point3d reference,
        ProjectedTrimMode mode = ProjectedTrimMode.KeepReferenceSide, double? tolerance = null,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var source = BrepConverter.ToKernel(body, validateTopology: true);
        var result = source.ProjectAndTrim(CurveConverter.ToKernel(curve), direction, reference, mode, tolerance, cancellationToken);
        return ReferenceEquals(result, source) ? body : BrepConverter.ToRecordWithRadialUses(result);
    }
}
