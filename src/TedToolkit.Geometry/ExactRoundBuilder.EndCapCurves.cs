// Adapts SolidCore's blend/fillet_geom/p1.rs::join_verts_by_capping. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A directed cap segment on a round with synchronized model and parameter curves.</summary>
/// <param name="Curve">The spatial isoparametric spline.</param>
/// <param name="Parameters">The straight UV segment in the XY plane.</param>
public readonly record struct RoundEndCapSegment(BSplineCurve Curve, BSplineCurve Parameters);

public static partial class ExactRoundBuilder
{
    /// <summary>Joins two trim ends of a spline round through one of its U boundaries.</summary>
    /// <param name="surface">The round's spline surface, with U running along the round.</param>
    /// <param name="firstEnd">The outgoing endpoint in the round's UV coordinates.</param>
    /// <param name="secondEnd">The incoming endpoint in the round's UV coordinates.</param>
    /// <param name="atStart">True for the lower U boundary, or false for the upper U boundary.</param>
    /// <returns>Up to three directed isoparametric segments on unit intervals.</returns>
    /// <remarks>Each UV leg of length at most 1e-6 is omitted, as in SolidCore's cap construction.</remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A trim endpoint is outside the finite surface domain.</exception>
    public static RoundEndCapSegment[] CreateRoundEndCap(BSplineSurface surface, Point2d firstEnd, Point2d secondEnd, bool atStart)
    {
        ArgumentNullException.ThrowIfNull(surface);
        ValidateEnd(firstEnd, nameof(firstEnd));
        ValidateEnd(secondEnd, nameof(secondEnd));

        var boundary = atStart ? surface.DomainU.Start : surface.DomainU.End;
        Span<Point2d> vertices = [firstEnd, new(boundary, firstEnd.Y), new(boundary, secondEnd.Y), secondEnd];
        var segments = new List<RoundEndCapSegment>(3);
        for (var i = 0; i < 3; i++)
        {
            var from = vertices[i];
            var to = vertices[i + 1];
            var fixedU = i == 1;
            var start = fixedU ? from.Y : from.X;
            var end = fixedU ? to.Y : to.X;
            if (Math.Abs(start - end) <= 1e-6)
                continue;

            var interval = new ParameterInterval(start, end);
            var curve = fixedU ? surface.CreateIsoCurveAtU(boundary, interval) : surface.CreateIsoCurveAtV(from.Y, interval);
            if (end < start)
                curve = curve.Reverse();
            var parameters = new LineSegment3d(new(from.X, from.Y, 0), new(to.X, to.Y, 0)).ToBSplineCurve();
            segments.Add(new(curve.Reparameterize(new(0, 1)), parameters));
        }
        return segments.ToArray();

        void ValidateEnd(Point2d end, string name)
        {
            var (u, v) = (surface.DomainU, surface.DomainV);
            if (!(u.Start <= end.X && end.X <= u.End && v.Start <= end.Y && end.Y <= v.End))
                throw new ArgumentOutOfRangeException(name);
        }
    }
}
