using System.Runtime.InteropServices;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Carries a portable section along an ordered planar path.</summary>
    /// <param name="profile">The bounded coplanar curves defining the section.</param>
    /// <param name="path">The bounded, connected path curves in traversal order.</param>
    /// <param name="centerProfile">Whether the section is centered at the start. False anchors its first point.</param>
    /// <param name="caps">The ends to cap on an open path with a closed profile.</param>
    /// <param name="tolerance">The positive modeling distance for connections and fitting.</param>
    /// <returns>The portable swept body.</returns>
    /// <seealso cref="BrepPrimitives.CreatePlanarPathSweep"/>
    public static BrepRecord SweepAlongPlanarPath(ReadOnlySpan<CurveRecord> profile, ReadOnlySpan<CurveRecord> path,
        bool centerProfile = true, SweepEndCaps caps = SweepEndCaps.Both, double tolerance = Brep.DefaultTolerance) =>
        BrepConverter.ToRecord(BrepPrimitives.CreatePlanarPathSweep(ReadSweepSection(profile), ReadSweepSection(path),
            centerProfile, caps, tolerance));

    /// <summary>Gets a shared plane normal for a directed path of portable curves.</summary>
    /// <param name="path">The support curves and their forward traversal intervals, in path order.</param>
    /// <param name="normal">The unit path normal on success.</param>
    /// <param name="angleTolerance">The allowed departure in radians, from zero through π/2.</param>
    /// <returns>False when the path does not establish a shared normal.</returns>
    /// <exception cref="ArgumentNullException">A curve record is null.</exception>
    /// <exception cref="ArgumentException">A curve record or traversal interval is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The angular tolerance is outside the finite supported range.</exception>
    /// <exception cref="ArithmeticException">A curve interval could not be represented in finite coordinates.</exception>
    /// <seealso cref="SweepPathQueries.TryGetPlaneNormal"/>
    public static bool TryGetSweepPathPlaneNormal(ReadOnlySpan<PlacedProfileCurveRecord> path, out Vector3d normal,
        double angleTolerance = 1e-6)
    {
        var curves = new List<ICurve3d>(path.Length);
        foreach (var piece in path)
        {
            ArgumentNullException.ThrowIfNull(piece);
            curves.AddRange(CurveOperations.CreateSweepCurves(piece.Curve, piece.Interval.Start, piece.Interval.End));
        }
        return SweepPathQueries.TryGetPlaneNormal(CollectionsMarshal.AsSpan(curves), out normal, angleTolerance);
    }
}
