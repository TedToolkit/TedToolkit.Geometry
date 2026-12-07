using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Proposes a new seam for a portable cylindrical face from its selected circular rim sections.</summary>
    /// <param name="body">The source B-rep.</param>
    /// <param name="face">The cylindrical face in the record.</param>
    /// <param name="edges">The incident rim edges, in the order in which their angular windows are combined.</param>
    /// <param name="surface">The same cylindrical support with its proposed angular origin, on success.</param>
    /// <param name="seam">The proposed angle and uncovered range in the original chart, in radians.</param>
    /// <param name="tolerance">The finite nonnegative model-space tolerance, or null to use the recorded body tolerance.</param>
    /// <param name="cancellationToken">Cancels validation and angular window measurement.</param>
    /// <returns>True when all selected rim edges have exact circular sections and leave an angular gap.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="body"/> is null.</exception>
    /// <exception cref="ArgumentException">The body record is invalid.</exception>
    /// <exception cref="NotSupportedException">The body record contains an unsupported geometry representation.</exception>
    /// <inheritdoc cref="Brep.TryPlanCylindricalSeamInGap" path="/exception"/>
    public static bool TryPlanCylindricalSeamInGap(BrepRecord body, BrepFaceId face, ReadOnlySpan<BrepEdgeId> edges,
        [NotNullWhen(true)] out CylinderSurfaceRecord? surface, out ClosedSurfaceSeam seam, double? tolerance = null,
        CancellationToken cancellationToken = default)
    {
        surface = null;
        seam = default;
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        var source = BrepConverter.ToKernel(body, validateTopology: true);
        if (!source.TryPlanCylindricalSeamInGap(face, edges, out var placement, tolerance, cancellationToken) ||
            placement.Surface is not CylinderSurface3d cylinder)
            return false;
        surface = new(FrameConverter.ToRecord(cylinder.Frame), cylinder.Radius);
        seam = placement.Sweep;
        return true;
    }
}
