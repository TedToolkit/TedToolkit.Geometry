using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class PlanarProfileOperations
{
    /// <summary>Determines whether one portable cubic Bézier is a restriction of another.</summary>
    /// <param name="source">The original segment over its normalized parameter interval [0, 1].</param>
    /// <param name="piece">The proposed restriction, in either traversal direction.</param>
    /// <returns>True for a nonempty parameter interval whose four controls agree within the coordinate-scale rounding tolerance,
    /// capped at 1e-9 model-space units. False for other segment kinds or when such a restriction cannot be proved.</returns>
    /// <exception cref="ArgumentNullException">Either segment is null.</exception>
    public static bool CubicContains(ProfileSegmentRecord source, ProfileSegmentRecord piece)
    {
        ArgumentNullException.ThrowIfNull(source);
        ArgumentNullException.ThrowIfNull(piece);
        if (source is not ProfileBezierRecord cubic || cubic.Controls.IsDefaultOrEmpty || cubic.Controls.Length != 4 ||
            piece is not ProfileBezierRecord restriction || restriction.Controls.IsDefaultOrEmpty || restriction.Controls.Length != 4)
            return false;
        return PlanarProfileCubicRestriction.CubicContains(PlanarProfileConverter.ToKernel(cubic),
            PlanarProfileConverter.ToKernel(restriction));
    }
}
