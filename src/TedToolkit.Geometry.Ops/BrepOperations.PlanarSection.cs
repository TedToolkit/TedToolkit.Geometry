using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Represents a portable section curve and the corresponding UV trace on its contributing face.</summary>
/// <param name="Face">The face ID in the input record.</param>
/// <param name="Curve">The bounded spatial section.</param>
/// <param name="FaceParameters">The UV trace in the contributing face chart, stored in XY.</param>
/// <param name="Kind">The geometric relationship of the two supports along the section.</param>
public sealed record BrepPlaneSectionRecord(BrepFaceId Face, CurveRecord Curve, CurveRecord FaceParameters, SplineSectionKind Kind);

public static partial class BrepOperations
{
    /// <summary>Returns the trimmed curves formed by intersecting a portable B-rep with an infinite plane.</summary>
    /// <param name="body">The input record.</param>
    /// <param name="plane">The section plane.</param>
    /// <param name="tolerance">The positive model-space tolerance. Defaults to the body tolerance.</param>
    /// <param name="cancellationToken">Cancels conversion and face traversal.</param>
    /// <returns>Portable section curves and paired face traces.</returns>
    /// <inheritdoc cref="Brep.IntersectPlane" path="/exception"/>
    public static BrepPlaneSectionRecord[] IntersectPlane(BrepRecord body, Plane3d plane, double? tolerance = null,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var kernel = BrepConverter.ToKernel(body, validateTopology: true);
        return Array.ConvertAll(kernel.IntersectPlane(plane, tolerance, cancellationToken), section => new BrepPlaneSectionRecord(
            section.Face, CurveConverter.ToRecord(section.Curve), CurveConverter.ToRecord(section.FaceParameters), section.Kind));
    }
}
