// Adapts planes_meet and the planar branch of ball_centre in SolidCore's blend/blend_corner/ball.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Finds a rolling ball tangent to a ring of planar supports and builds the spherical corner between the contacts.</summary>
    /// <param name="supports">At least three planes in cyclic contact order, each with a signed offset of the same magnitude.</param>
    /// <param name="corner">The open shell of exact spherical patches, on success.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for checking the offset equations.</param>
    /// <param name="inwardNormals">Whether to orient the shell's natural face normals toward the ball center.</param>
    /// <returns>False if the first three offset planes do not meet in one point, the other planes miss it, or the contacts cannot bound a spherical corner.</returns>
    /// <exception cref="ArgumentException">A support is not a plane or the signed offsets do not describe one positive finite radius.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is nonpositive or nonfinite.</exception>
    public static bool TryCreatePlanarBallCorner(ReadOnlySpan<RollingBallSupport> supports, [NotNullWhen(true)] out Brep? corner,
        double tolerance = 1e-8, bool inwardNormals = false)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        corner = null;
        if (supports.Length < 3)
            return false;
        var radius = Math.Abs(supports[0].SignedOffset);
        RadialSurfaceEvaluation.RequirePositiveRadius(radius, nameof(supports));

        var planes = new (Point3d Origin, Vector3d Normal)[supports.Length];
        for (var i = 0; i < supports.Length; i++)
        {
            if (supports[i].Surface is not PlanarSurface3d plane || Math.Abs(supports[i].SignedOffset) != radius)
                throw new ArgumentException("Each support must be a plane with the same positive finite offset magnitude.", nameof(supports));
            if (!TryReadPlaneNormal(plane, out var normal))
                return false;
            planes[i] = (plane.Origin, normal);
        }

        var origin = planes[0].Origin;
        var n0 = planes[0].Normal;
        var n1 = planes[1].Normal;
        var n2 = planes[2].Normal;
        var x0 = n1.Cross(n2);
        var x1 = n2.Cross(n0);
        var x2 = n0.Cross(n1);
        var determinant = n0.Dot(x0);
        if (Math.Abs(determinant) <= 1e-12)
            return false;
        var h0 = supports[0].SignedOffset;
        var h1 = n1.Dot(planes[1].Origin.OffsetFrom(origin)) + supports[1].SignedOffset;
        var h2 = n2.Dot(planes[2].Origin.OffsetFrom(origin)) + supports[2].SignedOffset;
        var displacement = x0.Scale(h0 / determinant).Add(x1.Scale(h1 / determinant)).Add(x2.Scale(h2 / determinant));
        var center = origin.Along(displacement, 1);
        if (!center.IsFinite)
            return false;

        var contacts = new Vector3d[supports.Length];
        for (var i = 0; i < supports.Length; i++)
        {
            var (point, normal) = planes[i];
            var distance = normal.Dot(center.OffsetFrom(point));
            if (!(Math.Abs(distance - supports[i].SignedOffset) <= tolerance))
                return false;
            contacts[i] = normal.Scale(-Math.Sign(supports[i].SignedOffset));
        }
        return BrepPrimitives.TryCreateBallCorner(center, radius, contacts, out corner, inwardNormals);
    }
}
